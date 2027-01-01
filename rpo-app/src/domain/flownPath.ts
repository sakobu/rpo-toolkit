import type { RICState, StateVector, ValidationPoint } from 'rpo-wasm';

type RicKm = [number, number, number];

/// What the flown path needs from a validation sample.
export type FlownSample = Pick<ValidationPoint, 'elapsed_s' | 'numerical_ric'>;

/**
 * Cubic Hermite interpolation: the one cubic that has the flown position and
 * velocity at both samples. `fraction` runs from 0 at `from` to 1 at `to`.
 *
 * The position error is at most h^4 / 384 times the fourth derivative of the
 * motion, for samples h seconds apart (de Boor, "A Practical Guide to Splines",
 * Ch. IV). Straight lines between samples would be off by meters, as much as the
 * gap this is used to show. Valid while h is a small part of an orbit, see
 * `MAX_SAMPLE_ARC_RAD`.
 */
function hermite(from: RICState, to: RICState, spanS: number, fraction: number): RicKm {
  const u = fraction;
  const w = 1 - fraction;
  const along = (axis: 0 | 1 | 2): number =>
    w * w * (1 + 2 * u) * from.position_ric_km[axis] +
    u * u * (1 + 2 * w) * to.position_ric_km[axis] +
    u * w * spanS * (w * from.velocity_ric_km_s[axis] - u * to.velocity_ric_km_s[axis]);
  return [along(0), along(1), along(2)];
}

/// Flown position at a time within one leg, in seconds from mission start.
/// Times outside the leg give its nearest end. `null` without samples.
///
/// Legs must not be joined first: the burn between two legs changes the
/// velocity at once, and a single cubic cannot follow that.
export function flownPositionAt(leg: readonly FlownSample[], elapsedS: number): RicKm | null {
  if (leg.length === 0) return null;
  const before = leg.findLastIndex((s) => s.elapsed_s <= elapsedS);
  if (before === -1) return leg[0].numerical_ric.position_ric_km;
  const from = leg[before];
  if (before === leg.length - 1) return from.numerical_ric.position_ric_km;
  const to = leg[before + 1];
  const spanS = to.elapsed_s - from.elapsed_s;
  return hermite(from.numerical_ric, to.numerical_ric, spanS, (elapsedS - from.elapsed_s) / spanS);
}

/// One leg as a line of at least `minSegments` segments that passes through
/// every sample.
export function flownLegPath(leg: readonly FlownSample[], minSegments: number): RicKm[] {
  if (leg.length === 0) return [];
  const perSpan = Math.ceil(minSegments / Math.max(1, leg.length - 1));
  return [
    leg[0].numerical_ric.position_ric_km,
    ...leg
      .slice(1)
      .flatMap((to, i) =>
        Array.from({ length: perSpan }, (_, k) =>
          hermite(
            leg[i].numerical_ric,
            to.numerical_ric,
            to.elapsed_s - leg[i].elapsed_s,
            (k + 1) / perSpan,
          ),
        ),
      ),
  ];
}

/// Farthest the chief may travel between two samples for the path between them
/// to be trusted. Relative motion repeats at the orbit rate n, so the bound on
/// `hermite` is (n h)^4 / 384, or 2e-4 of the size of the motion at this limit.
/// Full-physics runs of examples/validate.json agree: 12 samples per leg
/// (0.4 rad) are off by 0.3 m from 500 samples, 6 samples (0.8 rad) by 2 m.
const MAX_SAMPLE_ARC_RAD = 0.5;

/// Angular rate of an orbit at one instant, |r x v| / r^2.
function orbitRateRadS({ position_eci_km: r, velocity_eci_km_s: v }: StateVector): number {
  const momentum = Math.hypot(
    r[1] * v[2] - r[2] * v[1],
    r[2] * v[0] - r[0] * v[2],
    r[0] * v[1] - r[1] * v[0],
  );
  return momentum / Math.hypot(...r) ** 2;
}

/// Samples per leg it takes to follow the flown path between samples, or `null`
/// when `legs` already has enough. Assumes even spacing and a near-circular
/// chief orbit.
export function missingSampleDensity(
  legs: readonly (readonly FlownSample[])[],
  chief: StateVector,
): number | null {
  const rateRadS = orbitRateRadS(chief);
  const needed = (leg: readonly FlownSample[]): number =>
    Math.ceil(((leg[leg.length - 1].elapsed_s - leg[0].elapsed_s) * rateRadS) / MAX_SAMPLE_ARC_RAD);
  const flown = legs.filter((leg) => leg.length > 0);
  return flown.some((leg) => leg.length - 1 < needed(leg)) ? Math.max(...flown.map(needed)) : null;
}
