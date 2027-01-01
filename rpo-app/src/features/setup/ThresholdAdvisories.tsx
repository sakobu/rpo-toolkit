import { phaseDetails } from '@/domain/missionPhase';
import { selectProximityConfig, usePlanner } from '@/stores/planner';
import { Callout } from '@/ui/Callout';
import { getEngineConstants } from '@/wasm/constants';

const BORDERLINE_FRACTION = 0.1;

export function ThresholdAdvisories() {
  const threshold = usePlanner((s) => selectProximityConfig(s.proximityConfig).roe_threshold);
  const classification = usePlanner((s) => s.classification);

  const softMax = getEngineConstants().roe_threshold_default;
  const softZone = threshold > softMax;
  const deltaROverR =
    classification.status === 'ok' ? phaseDetails(classification.phase).delta_r_over_r : null;
  const borderline =
    deltaROverR !== null && Math.abs(deltaROverR - threshold) / threshold < BORDERLINE_FRACTION;

  if (!softZone && !borderline) return null;

  return (
    <div className="flex flex-col gap-2">
      {softZone ? (
        <Callout tone="hold">
          threshold above the tested default ({softMax}). Formation design and covariance are linear
          in the separation and lose accuracy there.
        </Callout>
      ) : null}
      {borderline && deltaROverR !== null ? (
        <Callout tone="hold">
          scenario δr/r ({deltaROverR.toExponential(2)}) is within{' '}
          {Math.round(BORDERLINE_FRACTION * 100)}% of threshold ({threshold}) — small parameter
          changes will flip classification.
        </Callout>
      ) : null}
    </div>
  );
}
