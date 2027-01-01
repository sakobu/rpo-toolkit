import assert from 'node:assert/strict';
import { test } from 'node:test';

import { missingCheckMessage } from '../src/domain/safetyChecks.ts';

const failures = [
  { check: 'free_drift' as const, leg_index: 1, error_message: 'no closed orbit' },
  { check: 'closest_approach' as const, leg_index: 0, error_message: 'coast too long' },
];

test('the message names the check, the leg counted from one, and the cause', () => {
  assert.equal(
    missingCheckMessage({ failures }, 'free_drift'),
    'The missed-burn path of leg 2 could not be checked: no closed orbit.',
  );
  assert.equal(
    missingCheckMessage({ failures }, 'closest_approach'),
    'The closest approach of leg 1 could not be found: coast too long.',
  );
});

test('a check without a failure was never asked for', () => {
  assert.equal(
    missingCheckMessage({ failures }, 'free_drift_closest_approach'),
    'Not checked, because the plan has no safety limits.',
  );
});
