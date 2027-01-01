import assert from 'node:assert/strict';
import { readdirSync, readFileSync } from 'node:fs';
import { test } from 'node:test';

import { match } from '@railway-ts/pipelines/result';
import { validate } from '@railway-ts/pipelines/schema';

import {
  type MissionFile,
  missionFileSchema,
  toAvoidanceSettings,
  toSigmas,
  toSpacecraftConfig,
  toTransferForm,
  toWaypoints,
} from '../src/features/setup/missionFile.ts';

const MISSIONS = new URL('../public/missions/', import.meta.url);

const read = (file: string): unknown => JSON.parse(readFileSync(new URL(file, MISSIONS), 'utf8'));

const parse = (value: unknown): MissionFile =>
  match(validate(value, missionFileSchema), {
    ok: (mission) => mission,
    err: (errors) => assert.fail(JSON.stringify(errors)),
  });

const isRejected = (value: unknown): boolean =>
  match(validate(value, missionFileSchema), { ok: () => false, err: () => true });

const rendezvous = parse(read('rendezvous.json'));
const keepOut = parse(read('keep-out.json'));
const reconfiguration = parse(read('reconfiguration.json'));

for (const file of readdirSync(MISSIONS)) {
  test(`${file} is a mission the app can show in full`, () => {
    const mission = parse(read(file));
    assert.ok(mission.waypoints.length > 0);
    assert.deepEqual(
      toWaypoints(mission).map(({ position_ric_km, tof_s }) => ({ position_ric_km, tof_s })),
      mission.waypoints.map(({ position_ric_km, tof_s }) => ({ position_ric_km, tof_s })),
    );
  });
}

test('a field the app cannot show is an error, not ignored', () => {
  assert.ok(isRejected({ ...rendezvous, control: {} }));
});

test('sigmas that differ between axes are an error', () => {
  const { navigation_accuracy } = rendezvous;
  assert.ok(
    isRejected({
      ...rendezvous,
      navigation_accuracy: { ...navigation_accuracy, position_sigma_ric_km: [1e-3, 2e-3, 1e-3] },
    }),
  );
});

test('uncertainty arrives in the units of the forms', () => {
  assert.deepEqual(toSigmas(rendezvous), {
    position_sigma_m: 1,
    velocity_sigma_m_s: 0.001,
    dv_magnitude_sigma_pct: 1,
    dv_pointing_sigma_deg: 1,
  });
});

test('avoidance settings arrive in the units of the forms', () => {
  assert.deepEqual(toAvoidanceSettings(keepOut), {
    avoidance_target_km: 0.25,
    avoidance_budget_m_s: 1,
  });
  assert.deepEqual(toAvoidanceSettings(rendezvous), {});
});

test('only a far-field mission has a transfer', () => {
  assert.equal(toTransferForm(keepOut), null);
  const form = toTransferForm(rendezvous);
  assert.equal(form?.lambert_tof_s, rendezvous.lambert_tof_s);
  assert.equal(form?.perch_dlambda, rendezvous.perch?.custom.dlambda);
});

test('zero arrival velocity is a hold, any other is kept as given', () => {
  assert.ok(toWaypoints(keepOut).every(({ arrival }) => arrival === 'hold'));
  assert.deepEqual(
    toWaypoints(rendezvous).map(({ arrival }) => arrival),
    rendezvous.waypoints.map(({ velocity_ric_km_s }) => ({
      given_velocity_ric_km_s: velocity_ric_km_s,
    })),
  );
});

test('spacecraft keep every number of the file', () => {
  // D'Amico (2010), Table 3.5, PRISMA.
  const { custom } = reconfiguration.deputy_config as { custom: Record<string, number> };
  const config = toSpacecraftConfig(reconfiguration.deputy_config);
  assert.equal(config.preset, 'Custom');
  assert.deepEqual(
    [config.mass_kg, config.drag_area_m2, config.cd, config.srp_area_m2, config.cr],
    [
      custom.dry_mass_kg,
      custom.drag_area_m2,
      custom.coeff_drag,
      custom.srp_area_m2,
      custom.coeff_reflectivity,
    ],
  );
});
