import assert from 'node:assert/strict';
import { test } from 'node:test';

import {
  flownLegPath,
  flownPositionAt,
  type FlownSample,
  missingSampleDensity,
} from '../src/domain/flownPath.ts';

type Vec3 = [number, number, number];
type Motion = (t: number) => { position: Vec3; velocity: Vec3 };

// Chief of examples/validate.json, about 410 km up.
const CHIEF = {
  epoch: '2024-01-01T00:00:00 UTC',
  position_eci_km: [5876.261, 3392.661, 0.0] as Vec3,
  velocity_eci_km_s: [-2.380512, 4.123167, 6.006917] as Vec3,
};
const RATE_RAD_S = 7.668 / 6785.3;
const LEG_S = 4200;

/// Double rounding on kilometer-sized values.
const ROUNDING_KM = 1e-12;

/// Closed-form Hill-Clohessy-Wiltshire motion, 3 km in size. It has the exact
/// velocity and the orbit-rate terms of real relative motion.
const hcw: Motion = (t) => {
  const n = RATE_RAD_S;
  const [r0, i0, c0] = [0.5, 3, 0.5];
  const [vr, vi, vc] = [0.0002, -0.0012, 0.0003];
  const [s, c] = [Math.sin(n * t), Math.cos(n * t)];
  return {
    position: [
      (4 - 3 * c) * r0 + (s / n) * vr + (2 / n) * (1 - c) * vi,
      6 * (s - n * t) * r0 + i0 - (2 / n) * (1 - c) * vr + ((4 * s - 3 * n * t) / n) * vi,
      c * c0 + (s / n) * vc,
    ],
    velocity: [
      3 * n * s * r0 + c * vr + 2 * s * vi,
      6 * n * (c - 1) * r0 - 2 * s * vr + (4 * c - 3) * vi,
      -n * s * c0 + c * vc,
    ],
  };
};

const sampleLeg = (motion: Motion, spans: number, startS = 0): FlownSample[] =>
  Array.from({ length: spans + 1 }, (_, i) => {
    const t = (i * LEG_S) / spans;
    const { position, velocity } = motion(t);
    return {
      elapsed_s: startS + t,
      numerical_ric: { position_ric_km: position, velocity_ric_km_s: velocity },
    };
  });

const distance = (a: Vec3, b: Vec3): number => Math.hypot(...a.map((x, axis) => x - b[axis]));

function at(leg: readonly FlownSample[], t: number): Vec3 {
  const position = flownPositionAt(leg, t);
  assert.ok(position);
  return position;
}

const worstErrorKm = (spans: number): number => {
  const leg = sampleLeg(hcw, spans);
  return Math.max(
    ...Array.from({ length: 1001 }, (_, i) => (i * LEG_S) / 1000).map((t) =>
      distance(at(leg, t), hcw(t).position),
    ),
  );
};

test('passes through every sample', () => {
  const leg = sampleLeg(hcw, 50, 8400);
  for (const s of leg) {
    assert.ok(distance(at(leg, s.elapsed_s), s.numerical_ric.position_ric_km) < ROUNDING_KM);
  }
});

test('is exact for cubic motion', () => {
  const cubic: Motion = (t) => {
    const x = t / LEG_S;
    return {
      position: [1 + x ** 3, 2 * x - x ** 2, 0.5 - 4 * x ** 3],
      velocity: [(3 * x ** 2) / LEG_S, (2 - 2 * x) / LEG_S, (-12 * x ** 2) / LEG_S],
    };
  };
  const leg = sampleLeg(cubic, 1);
  for (const t of [1, 1234.5, 2100, 4199]) {
    assert.ok(distance(at(leg, t), cubic(t).position) < ROUNDING_KM);
  }
});

test('follows orbital motion between the default 50 samples to a millimeter', () => {
  // (n h)^4 / 384 = 2e-7 of a few kilometers.
  assert.ok(worstErrorKm(50) < 1e-6);
});

test('converges with the fourth power of the spacing', () => {
  // Halving the spacing divides the error by 16, give or take higher orders.
  const ratio = worstErrorKm(20) / worstErrorKm(40);
  assert.ok(ratio > 15 && ratio < 17, `ratio ${ratio}`);
});

test('stays on its own side of a burn', () => {
  // Same position at the joint, different velocity.
  const before = sampleLeg((t) => ({ position: [t, 0, 0], velocity: [1, 0, 0] }), 4);
  const after = sampleLeg(
    (t) => ({ position: [LEG_S - 2 * t, 0, 0], velocity: [-2, 0, 0] }),
    4,
    LEG_S,
  );
  assert.ok(distance(at(before, LEG_S), at(after, LEG_S)) < ROUNDING_KM);
  assert.ok(Math.abs(at(before, LEG_S - 10)[0] - (LEG_S - 10)) < 1e-9);
  assert.ok(Math.abs(at(after, LEG_S + 10)[0] - (LEG_S - 20)) < 1e-9);
});

test('holds the ends of the leg outside it', () => {
  const leg = sampleLeg(hcw, 10, 100);
  assert.deepEqual(flownPositionAt(leg, 0), leg[0].numerical_ric.position_ric_km);
  assert.deepEqual(flownPositionAt(leg, 1e6), leg[10].numerical_ric.position_ric_km);
});

test('has no position or path without samples', () => {
  assert.equal(flownPositionAt([], 0), null);
  assert.deepEqual(flownLegPath([], 200), []);
});

test('draws a leg with enough segments, on the flown motion and through every sample', () => {
  const path = flownLegPath(sampleLeg(hcw, 30), 200);
  assert.equal(path.length, 30 * 7 + 1);
  path.forEach((p, i) => {
    // (n h)^4 / 384 = 2e-6 of a few kilometers.
    assert.ok(distance(p, hcw((i * LEG_S) / 210).position) < 1e-5);
  });
});

test('asks for more samples only when the arc between them is too long', () => {
  // 4200 s is 4.75 rad of orbit, so half a radian per span takes 10.
  assert.equal(missingSampleDensity([sampleLeg(hcw, 10)], CHIEF), null);
  assert.equal(missingSampleDensity([sampleLeg(hcw, 10), sampleLeg(hcw, 9)], CHIEF), 10);
  assert.equal(missingSampleDensity([], CHIEF), null);
});
