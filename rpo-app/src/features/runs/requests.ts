import { match } from '@railway-ts/pipelines/result';

import type {
  ManeuverUncertainty,
  MonteCarloConfig,
  NavigationAccuracy,
  SpacecraftConfig as WireSpacecraftConfig,
  SpacecraftDispersion,
  StateDispersion,
} from 'rpo-wasm';

import type { MissionSlot } from '@/domain/missionPlan';
import type { SpacecraftConfig } from '@/domain/spacecraft';
import type { MonteCarloFormValues } from '@/features/monte-carlo/monteCarloRequest';
import type { ValidationFormValues } from '@/features/validation/validationRequest';
import { computeMissionCovariance } from '@/wasm/covariance';
import type { RunMcMsg, ValidateMsg } from '@/ws/wsProtocol';

export type RunInputs = {
  slot: MissionSlot;
  chief: SpacecraftConfig;
  deputy: SpacecraftConfig;
};

export function toWireSpacecraft(config: SpacecraftConfig): WireSpacecraftConfig {
  return {
    dry_mass_kg: config.mass_kg,
    drag_area_m2: config.drag_area_m2,
    coeff_drag: config.cd,
    srp_area_m2: config.srp_area_m2,
    coeff_reflectivity: config.cr,
  };
}

const missionFields = ({ slot, chief, deputy }: RunInputs) => ({
  mission: slot.mission,
  chief_eci: slot.chief,
  deputy_eci: slot.deputy,
  chief_config: toWireSpacecraft(chief),
  deputy_config: toWireSpacecraft(deputy),
});

export function buildValidateMsg(
  requestId: number,
  inputs: RunInputs,
  form: ValidationFormValues,
): ValidateMsg {
  return {
    type: 'validate',
    request_id: requestId,
    ...missionFields(inputs),
    propagator: inputs.slot.propagator,
    ...(inputs.slot.transfer ? { transfer: inputs.slot.transfer } : {}),
    samples_per_leg: form.samples_per_leg,
  };
}

const toNavigationAccuracy = (form: MonteCarloFormValues): NavigationAccuracy => {
  const position = form.position_sigma_m / 1e3;
  const velocity = form.velocity_sigma_m_s / 1e3;
  return {
    position_sigma_ric_km: [position, position, position],
    velocity_sigma_ric_km_s: [velocity, velocity, velocity],
  };
};

const toManeuverUncertainty = (form: MonteCarloFormValues): ManeuverUncertainty => ({
  magnitude_sigma: form.dv_magnitude_sigma_pct / 100,
  pointing_sigma_rad: (form.dv_pointing_sigma_deg * Math.PI) / 180,
});

/// Form sigmas are a percentage of the deputy's own values; the wire wants
/// absolute ones.
function toSpacecraftDispersion(
  form: MonteCarloFormValues,
  deputy: SpacecraftConfig,
): SpacecraftDispersion {
  const gaussian = (nominal: number, percent: number) => ({
    gaussian: { sigma: (nominal * percent) / 100 },
  });
  return {
    coeff_drag: gaussian(deputy.cd, form.drag_coeff_sigma_pct),
    drag_area_m2: gaussian(deputy.drag_area_m2, form.drag_area_sigma_pct),
    dry_mass_kg: gaussian(deputy.mass_kg, form.mass_sigma_pct),
  };
}

function toStateDispersion(navigation: NavigationAccuracy): StateDispersion {
  const [radial, inTrack, crossTrack] = navigation.position_sigma_ric_km;
  const [radialRate, inTrackRate, crossTrackRate] = navigation.velocity_sigma_ric_km_s;
  return {
    position_radial_km: { gaussian: { sigma: radial } },
    position_intrack_km: { gaussian: { sigma: inTrack } },
    position_crosstrack_km: { gaussian: { sigma: crossTrack } },
    velocity_radial_km_s: { gaussian: { sigma: radialRate } },
    velocity_intrack_km_s: { gaussian: { sigma: inTrackRate } },
    velocity_crosstrack_km_s: { gaussian: { sigma: crossTrackRate } },
  };
}

function toMonteCarloConfig(
  form: MonteCarloFormValues,
  deputy: SpacecraftConfig,
  navigation: NavigationAccuracy,
  maneuver: ManeuverUncertainty,
): MonteCarloConfig {
  const navigationError = toStateDispersion(navigation);
  return {
    num_samples: form.num_samples,
    mode: form.mode,
    seed: form.seed,
    trajectory_steps: form.trajectory_steps,
    dispersions: {
      // The plan was made from a state known this well, and each fix in flight
      // is as good.
      state: navigationError,
      navigation: navigationError,
      maneuver,
      spacecraft: toSpacecraftDispersion(form, deputy),
    },
  };
}

/// The server's cross-check compares the ensemble with a linear prediction, and
/// only for open-loop runs. Predict from this form's sigmas so both sides start
/// from the same uncertainty. Without a prediction the run still works and the
/// report omits the cross-check.
const covarianceFields = (
  { mission, chief, propagator, config: { safety } }: MissionSlot,
  navigation: NavigationAccuracy,
  maneuver: ManeuverUncertainty,
): Pick<RunMcMsg, 'covariance_report'> =>
  match(computeMissionCovariance({ mission, chief, navigation, maneuver, propagator, safety }), {
    ok: (report) => ({ covariance_report: report }),
    err: () => ({}),
  });

export function buildRunMcMsg(
  requestId: number,
  inputs: RunInputs,
  form: MonteCarloFormValues,
): RunMcMsg {
  const { slot } = inputs;
  const navigation = toNavigationAccuracy(form);
  const maneuver = toManeuverUncertainty(form);
  return {
    type: 'run_mc',
    request_id: requestId,
    ...missionFields(inputs),
    mission_config: slot.config,
    propagator: slot.propagator,
    monte_carlo: toMonteCarloConfig(form, inputs.deputy, navigation, maneuver),
    ...(form.mode === 'open_loop' ? covarianceFields(slot, navigation, maneuver) : {}),
  };
}
