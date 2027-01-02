import assert from 'node:assert/strict';
import { test } from 'node:test';

import { nextTofEdit, plannedTofsS, shiftedTofsS } from '../src/domain/tofEdit.ts';

const auto = (id: number) => ({ id, tof_s: null });
const legs = (...tofs: number[]) => tofs.map((tof_s) => ({ tof_s }));

test('an edit shows the auto TOFs it changed on other waypoints only', () => {
  const [one, two, three] = [auto(1), { id: 2, tof_s: 600 }, auto(3)];
  const before = [one, two, three];
  const after = [one, two, { ...three }];
  const edit = nextTofEdit(null, before, after, plannedTofsS(before, legs(7000, 600, 5000)));
  assert.equal(edit?.editedId, 3);
  const shifts = shiftedTofsS(edit, after, legs(9000, 600, 4000));
  assert.deepEqual([...shifts], [[1, 7000]]);
  assert.equal(shiftedTofsS(edit, after, legs(7030, 600, 4000)).size, 0);
});

test('the steps of a drag compare with the plan before the drag', () => {
  const [one, two] = [auto(1), auto(2)];
  const step = { ...two };
  const first = nextTofEdit(null, [one, two], [one, step], new Map([[1, 7000]]));
  const second = nextTofEdit(first, [one, step], [one, { ...two }], new Map([[1, 8000]]));
  assert.equal(second, first);
  const other = nextTofEdit(second, [one, step], [{ ...one }, step], new Map([[2, 50]]));
  assert.equal(other?.beforeS.get(2), 50);
});

test('opening a mission is not an edit', () => {
  const edit = nextTofEdit(null, [auto(1), auto(2)], [auto(1), auto(2)], new Map([[1, 7000]]));
  assert.equal(edit, null);
  assert.equal(shiftedTofsS(edit, [auto(1)], legs(1)).size, 0);
});

test('a removed waypoint is the edited one', () => {
  const [one, two] = [auto(1), auto(2)];
  const edit = nextTofEdit(
    null,
    [one, two],
    [one],
    new Map([
      [1, 7000],
      [2, 1],
    ]),
  );
  assert.equal(edit?.editedId, 2);
  assert.deepEqual([...shiftedTofsS(edit, [one], legs(100))], [[1, 7000]]);
});
