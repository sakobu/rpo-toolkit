import { usePlanner } from '@/stores/planner';
import { NumberField } from '@/ui/NumberField';

import { safetyThresholdSchema } from './waypoint';

export function SafetyThresholds() {
  const { min_distance_3d_km: keepOut, min_ei_separation_km: minEi } = usePlanner(
    (s) => s.safetyConfig,
  );
  const setSafetyConfig = usePlanner((s) => s.setSafetyConfig);

  return (
    <div className="grid grid-cols-2 gap-1.5">
      <NumberField
        id="safety-keep-out"
        label="keep-out (km)"
        aria-label="keep-out distance in km"
        value={keepOut}
        schema={safetyThresholdSchema}
        onCommit={(min_distance_3d_km) => setSafetyConfig({ min_distance_3d_km })}
      />
      <NumberField
        id="safety-min-ei"
        label="min e/i (km)"
        aria-label="minimum e/i separation in km, advisory"
        value={minEi}
        schema={safetyThresholdSchema}
        onCommit={(min_ei_separation_km) => setSafetyConfig({ min_ei_separation_km })}
      />
    </div>
  );
}
