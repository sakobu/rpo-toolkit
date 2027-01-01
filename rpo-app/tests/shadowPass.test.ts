import assert from 'node:assert/strict';
import { test } from 'node:test';

import { passBands } from '../src/domain/shadowPass.ts';

// Epochs are plain seconds here.
const toS = Number;

test('a pass through the umbra has penumbra on both sides', () => {
  const pass = { start: '100', end: '200', umbra: [{ start: '110', end: '190' }] };
  assert.deepEqual(passBands(pass, toS), [
    { kind: 'penumbra', startS: 100, endS: 110 },
    { kind: 'umbra', startS: 110, endS: 190 },
    { kind: 'penumbra', startS: 190, endS: 200 },
  ]);
});

test('a pass through penumbra alone is one band', () => {
  assert.deepEqual(passBands({ start: '100', end: '103', umbra: [] }, toS), [
    { kind: 'penumbra', startS: 100, endS: 103 },
  ]);
});

test('a pass cut off inside the umbra has no empty band', () => {
  const pass = { start: '0', end: '200', umbra: [{ start: '0', end: '190' }] };
  assert.deepEqual(passBands(pass, toS), [
    { kind: 'umbra', startS: 0, endS: 190 },
    { kind: 'penumbra', startS: 190, endS: 200 },
  ]);
});

test('two umbra parts have penumbra between them', () => {
  const pass = {
    start: '0',
    end: '50',
    umbra: [
      { start: '10', end: '20' },
      { start: '30', end: '40' },
    ],
  };
  assert.deepEqual(
    passBands(pass, toS).map((b) => [b.kind, b.startS, b.endS]),
    [
      ['penumbra', 0, 10],
      ['umbra', 10, 20],
      ['penumbra', 20, 30],
      ['umbra', 30, 40],
      ['penumbra', 40, 50],
    ],
  );
});
