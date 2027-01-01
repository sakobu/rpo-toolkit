import type { PerchGeometry, ProximityConfig, StateVector } from 'rpo-wasm';

import type { ComputeTransferInput } from '@/wasm/transfer';

import type { LambertFormValues } from './lambertRequest';

export function buildPerch(values: LambertFormValues): PerchGeometry {
  switch (values.perch_mode) {
    case 'v_bar':
      return { v_bar: { along_track_km: values.perch_offset_km } };
    case 'r_bar':
      return { r_bar: { radial_km: values.perch_offset_km } };
    case 'custom':
      return {
        custom: {
          da: values.perch_da,
          dlambda: values.perch_dlambda,
          dex: values.perch_dex,
          dey: values.perch_dey,
          dix: values.perch_dix,
          diy: values.perch_diy,
        },
      };
  }
}

/** What the engine needs to solve the transfer in the form. */
export const toTransferInput = (
  values: LambertFormValues,
  chief: StateVector,
  deputy: StateVector,
  proximity: ProximityConfig,
): ComputeTransferInput => ({
  chief_eci: chief,
  deputy_eci: deputy,
  perch: buildPerch(values),
  proximity,
  lambert_tof_s: values.lambert_tof_s,
  lambert_config: { direction: values.direction, revolutions: values.revolutions },
});
