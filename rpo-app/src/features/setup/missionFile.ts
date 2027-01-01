import * as S from '@railway-ts/pipelines/schema';

import { PRESETS, type SpacecraftConfig } from '../../domain/spacecraft.ts';
import { stateVectorSchema } from '../../domain/stateVector.ts';

/// The part of the command line's mission format (docs/schema/
/// pipeline-input.schema.json) that the app can show. The same file runs in
/// both. Any other field is an error, so nothing in a file is silently ignored.

const number = S.required(S.chain(S.number(), S.finite()));
const vec3 = S.tupleOf(S.chain(S.number(), S.finite()), 3);

/// The app has one sigma per quantity, not one per axis.
const sameOnEveryAxis = S.chain(
  vec3,
  S.refine<[number, number, number]>(
    ([r, i, c]) => r === i && i === c,
    'Must be the same on every axis',
  ),
);

const spacecraftChoice = S.union([
  S.stringEnum<'cubesat_6u' | 'servicer_500kg'>(['cubesat_6u', 'servicer_500kg']),
  S.object({
    custom: S.required(
      S.object({
        dry_mass_kg: number,
        drag_area_m2: number,
        coeff_drag: number,
        srp_area_m2: number,
        coeff_reflectivity: number,
      }),
    ),
  }),
]);

export const missionFileSchema = S.object({
  chief: S.required(stateVectorSchema),
  deputy: S.required(stateVectorSchema),
  chief_config: S.required(spacecraftChoice),
  deputy_config: S.required(spacecraftChoice),
  /// Where the far-field transfer ends. Absent when the mission starts in proximity.
  perch: S.optional(
    S.object({
      custom: S.required(
        S.object({
          da: number,
          dlambda: number,
          dex: number,
          dey: number,
          dix: number,
          diy: number,
        }),
      ),
    }),
  ),
  lambert_tof_s: S.optional(S.chain(S.number(), S.finite())),
  lambert_config: S.optional(
    S.object({
      direction: S.required(
        S.stringEnum<'auto' | 'short_way' | 'long_way'>(['auto', 'short_way', 'long_way']),
      ),
      revolutions: number,
    }),
  ),
  waypoints: S.required(
    S.array(
      S.object({
        label: S.required(S.string()),
        position_ric_km: S.required(vec3),
        velocity_ric_km_s: S.required(vec3),
        tof_s: number,
      }),
    ),
  ),
  config: S.required(
    S.object({
      safety: S.required(S.object({ min_distance_3d_km: number, min_ei_separation_km: number })),
    }),
  ),
  cola: S.optional(S.object({ target_distance_km: number, max_dv_km_s: number })),
  navigation_accuracy: S.required(
    S.object({
      position_sigma_ric_km: S.required(sameOnEveryAxis),
      velocity_sigma_ric_km_s: S.required(sameOnEveryAxis),
    }),
  ),
  maneuver_uncertainty: S.required(
    S.object({ magnitude_sigma: number, pointing_sigma_rad: number }),
  ),
});

export type MissionFile = S.InferSchemaType<typeof missionFileSchema>;

const PRESET_BY_CHOICE = {
  cubesat_6u: '6U CubeSat',
  servicer_500kg: 'Servicer 500kg',
} as const;

export function toSpacecraftConfig(choice: MissionFile['chief_config']): SpacecraftConfig {
  if (typeof choice === 'string') {
    const preset = PRESET_BY_CHOICE[choice];
    return { preset, ...PRESETS[preset] };
  }
  const { custom } = choice;
  return {
    preset: 'Custom',
    mass_kg: custom.dry_mass_kg,
    drag_area_m2: custom.drag_area_m2,
    cd: custom.coeff_drag,
    srp_area_m2: custom.srp_area_m2,
    cr: custom.coeff_reflectivity,
  };
}

/// Drops the last digits of a unit conversion, so that fields read 1 and not
/// 0.9999999.
const toShown = (value: number): number => Number(value.toPrecision(4));

/// Uncertainty in the units and field names of the analysis and Monte Carlo forms.
export const toSigmas = ({ navigation_accuracy, maneuver_uncertainty }: MissionFile) => ({
  position_sigma_m: toShown(navigation_accuracy.position_sigma_ric_km[0] * 1e3),
  velocity_sigma_m_s: toShown(navigation_accuracy.velocity_sigma_ric_km_s[0] * 1e3),
  dv_magnitude_sigma_pct: toShown(maneuver_uncertainty.magnitude_sigma * 100),
  dv_pointing_sigma_deg: toShown((maneuver_uncertainty.pointing_sigma_rad * 180) / Math.PI),
});

export const toAvoidanceSettings = ({ cola }: MissionFile) =>
  cola
    ? {
        avoidance_target_km: cola.target_distance_km,
        avoidance_budget_m_s: toShown(cola.max_dv_km_s * 1e3),
      }
    : {};

export const toWaypoints = ({ waypoints }: MissionFile) =>
  waypoints.map(({ label, position_ric_km, velocity_ric_km_s, tof_s }, index) => ({
    id: index + 1,
    label,
    position_ric_km,
    arrival: velocity_ric_km_s.every((v) => v === 0)
      ? ('hold' as const)
      : { given_velocity_ric_km_s: velocity_ric_km_s },
    tof_s,
    alternative_dismissed: false,
  }));

/// Transfer form values that differ from the defaults, `null` without a transfer.
export const toTransferForm = ({ perch, lambert_tof_s, lambert_config }: MissionFile) =>
  perch && lambert_tof_s !== undefined && lambert_config
    ? {
        perch_mode: 'custom' as const,
        perch_da: perch.custom.da,
        perch_dlambda: perch.custom.dlambda,
        perch_dex: perch.custom.dex,
        perch_dey: perch.custom.dey,
        perch_dix: perch.custom.dix,
        perch_diy: perch.custom.diy,
        lambert_tof_s,
        direction: lambert_config.direction,
        revolutions: lambert_config.revolutions,
      }
    : null;
