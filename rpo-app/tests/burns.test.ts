import assert from 'node:assert/strict';
import { test } from 'node:test';

import { stopBurns } from '../src/domain/burns.ts';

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
  assert.deepEqual(start.combinedDvRicKmS, [1, 0, 0]);
  assert.deepEqual(middle.combinedDvRicKmS, [3, 4, 0]);
  assert.equal(middle.combinedDvKmS, 5);
  assert.deepEqual(end.combinedDvRicKmS, [0, 0, 2]);
});

test('counted delta-v adds the magnitudes, as the total of the engine does', () => {
  const burns = stopBurns({ legs });
  assert.deepEqual(
    burns.map((b) => b.countedDvKmS),
    [1, 7, 2],
  );
});

test('opposite burns cancel in the combined burn but still count', () => {
  const [, middle] = stopBurns({
    legs: [leg(START, WP1, [1, 0, 0], [2, 0, 0], 1), leg(WP1, WP2, [-2, 0, 0], [1, 0, 0], 1)],
  });
  assert.equal(middle.combinedDvKmS, 0);
  assert.equal(middle.countedDvKmS, 4);
});

test('a plan without legs has no stops', () => {
  assert.deepEqual(stopBurns({ legs: [] }), []);
});
