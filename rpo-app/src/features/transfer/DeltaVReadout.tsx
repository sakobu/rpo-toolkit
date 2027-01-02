import {
  selectPassiveSafety,
  selectTransfer,
  selectTransferSubSurface,
  usePlanner,
} from '@/stores/planner';
import { Callout } from '@/ui/Callout';
import { KV } from '@/ui/KV';
import { vectorMag } from '@/utils/math';

import { PerchRoeDetails } from './PerchRoeDetails';

export function DeltaVReadout() {
  const transfer = usePlanner(selectTransfer);
  const passiveSafety = usePlanner(selectPassiveSafety);
  const subSurface = usePlanner(selectTransferSubSurface);

  if (transfer === null) {
    return (
      <div className="flex flex-col gap-1 rounded-xs border border-border bg-surface-2 px-2 py-1.5">
        <KV k="Total Δv" v="—" />
      </div>
    );
  }

  const lambert = transfer.plan.transfer ?? null;
  const depDv = lambert ? vectorMag(lambert.departure_dv_eci_km_s) * 1000 : null;
  const arrDv = lambert ? vectorMag(lambert.arrival_dv_eci_km_s) * 1000 : null;

  return (
    <div className="flex flex-col gap-1.5">
      <div className="flex flex-col gap-1 rounded-xs border border-border bg-surface-2 px-2 py-1.5">
        <KV k="Total Δv" v={`${(transfer.lambert_dv_km_s * 1000).toFixed(2)} m/s`} />
        {depDv !== null && arrDv !== null ? (
          <>
            <KV k="Departure Δv" v={`${depDv.toFixed(2)} m/s`} />
            <KV k="Arrival Δv" v={`${arrDv.toFixed(2)} m/s`} />
          </>
        ) : null}
      </div>
      <PerchRoeDetails roe={transfer.plan.perch_roe} passiveSafety={passiveSafety} />
      {subSurface ? (
        <Callout tone="abort">
          <div className="flex flex-col gap-1">
            <span className="font-semibold">Periapsis below the 200 km floor</span>
            <span className="text-xs">
              The transfer periapsis is at {subSurface.periapsis_altitude_km.toFixed(0)} km. Change
              the TOF, revolutions or direction to raise it above 200 km.
            </span>
          </div>
        </Callout>
      ) : null}
    </div>
  );
}
