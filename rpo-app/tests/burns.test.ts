import assert from 'node:assert/strict';
import { test } from 'node:test';

import { colaBurns, stopBurns } from '../src/domain/burns.ts';

type Vec = [number, number, number];

const leg = (from: Vec, to: Vec, departure: Vec, arrival: Vec, tof_s: number) => ({
  tof_s,
  from_position_ric_km: from,
  to_position_ric_km: to,
  departure_maneuver: { dv_ric_km_s: departure },
  arrival_maneuver: { dv_ric_km_s: arrival },
});

const START: Vec = [0, -2, 0];
const WP1: Vec = [0, -1, 0];
const WP2: Vec = [0, 1, 0];

// The burns at WP1 are 3 and 4 at a right angle, so their sum is 5 long.
const legs = [leg(START, WP1, [1, 0, 0], [3, 0, 0], 100), leg(WP1, WP2, [0, 4, 0], [0, 0, 2], 50)];

test('there is one stop for the start and one for each waypoint', () => {
  const burns = stopBurns({ legs });
  assert.deepEqual(
    burns.map((b) => [b.stop, b.atS, b.positionRicKm]),
    [
      [0, 0, START],
      [1, 100, WP1],
      [2, 150, WP2],
    ],
  );
});

test('arrival and departure burns add up as vectors', () => {
  const [start, middle, end] = stopBurns({ legs });
  assert.deepEqual(start.dvRicKmS, [1, 0, 0]);
  assert.deepEqual(middle.dvRicKmS, [3, 4, 0]);
  assert.equal(middle.dvKmS, 5);
  assert.deepEqual(end.dvRicKmS, [0, 0, 2]);
});

test('opposite burns cancel, and both parts stay known', () => {
  const [, middle] = stopBurns({
    legs: [leg(START, WP1, [1, 0, 0], [2, 0, 0], 1), leg(WP1, WP2, [-2, 0, 0], [1, 0, 0], 1)],
  });
  assert.equal(middle.dvKmS, 0);
  assert.deepEqual([middle.arrivalDvKmS, middle.departureDvKmS], [2, 2]);
});

test('a plan without legs has no stops', () => {
  assert.deepEqual(stopBurns({ legs: [] }), []);
});

test('a COLA is two burns at their times on the leg and in the mission', () => {
  const cola = {
    avoidance: { burn: { dv_ric_km_s: [3, 0, 4] as Vec }, start_s: 10 },
    rejoin: { burn: { dv_ric_km_s: [0, 2, 0] as Vec }, start_s: 30 },
    poca_km: 0.25,
    missed_rejoin_poca_km: 0.3,
  };
  assert.deepEqual(
    colaBurns(cola, 1, 100).map((b) => [b.kind, b.legIndex, b.legS, b.atS, b.dvKmS]),
    [
      ['cola', 1, 10, 110, 5],
      ['rejoin', 1, 30, 130, 2],
    ],
  );
});
