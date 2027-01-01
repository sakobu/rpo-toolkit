import type { AvoidanceManeuver, ColaAssessment, CorrectionType } from 'rpo-wasm';

import type { AvoidanceBurns, LegApproach } from '@/domain/missionAnalysis';
import { type MissionAnalysis, useAnalysis } from '@/stores/analysis';
import { KV } from '@/ui/KV';
import { NumberField } from '@/ui/NumberField';
import { formatDistanceKm, formatDvKmS } from '@/utils/format';

import { AnalysisSection, Note } from './AnalysisSection';
import { avoidanceBudgetSchema, avoidanceTargetSchema } from './analysisSettings';

type Props = Pick<MissionAnalysis, 'avoidance' | 'approaches' | 'keepOutKm'>;

const CORRECTION_LABELS: Record<CorrectionType, string> = {
  in_plane: 'in-plane',
  cross_track: 'cross-track',
  combined: 'combined',
};

const legList = (indexes: readonly number[]): string =>
  `${indexes.length === 1 ? 'leg' : 'legs'} ${indexes.map((i) => i + 1).join(', ')}`;

// The engine refines minima that fall inside a leg. A violation at a waypoint or
// at the start is not one of those, so no burn is ever offered for it.
const legsViolatedAtEnd = (
  approaches: readonly (LegApproach | null)[],
  keepOutKm: number,
): number[] => approaches.flatMap((a, i) => (a?.atLegEnd && a.distanceKm < keepOutKm ? [i] : []));

type Headline = { text: string; color: string };

function toHeadline(avoidance: Props['avoidance'], uncovered: readonly number[]): Headline {
  if (avoidance.status === 'err') return { text: 'unavailable', color: 'text-signal-hold' };
  const { assessment } = avoidance.value;
  if (assessment.status === 'nominal') {
    return uncovered.length > 0
      ? { text: 'move waypoint', color: 'text-signal-abort' }
      : { text: 'not needed', color: 'text-signal-go' };
  }
  const { usable } = avoidance.value.burns;
  return usable.length === 0
    ? { text: 'no usable burn', color: 'text-signal-abort' }
    : {
        text: formatDvKmS(usable.reduce((sum, m) => sum + m.fuel_cost_km_s, 0)),
        color: 'text-signal-hold',
      };
}

export function AvoidanceSection({ avoidance, approaches, keepOutKm }: Props) {
  const uncovered = legsViolatedAtEnd(approaches, keepOutKm);
  const { text, color } = toHeadline(avoidance, uncovered);
  return (
    <AnalysisSection title="avoidance" headline={text} headlineColor={color}>
      {avoidance.status === 'ok' ? (
        <>
          <AvoidanceInputs
            targetKm={avoidance.value.config.target_distance_km}
            budgetKmS={avoidance.value.config.max_dv_km_s}
          />
          <Assessment
            assessment={avoidance.value.assessment}
            burns={avoidance.value.burns}
            targetKm={avoidance.value.config.target_distance_km}
          />
        </>
      ) : (
        <Note>{avoidance.message}</Note>
      )}
      {uncovered.length > 0 ? (
        <Note>
          {`${legList(uncovered)}: closest at an end of the leg, where the engine does not design a burn. move the waypoint or the start.`}
        </Note>
      ) : null}
    </AnalysisSection>
  );
}

function AvoidanceInputs({ targetKm, budgetKmS }: { targetKm: number; budgetKmS: number }) {
  const setSettings = useAnalysis((s) => s.setSettings);
  return (
    <div className="grid grid-cols-2 gap-1.5">
      <NumberField
        id="avoidance-target"
        label="clear to (km)"
        aria-label="distance to reach after avoidance in km, at least the keep-out"
        value={targetKm}
        schema={avoidanceTargetSchema}
        onCommit={(avoidance_target_km) => setSettings({ avoidance_target_km })}
      />
      <NumberField
        id="avoidance-budget"
        label="max Δv (m/s)"
        aria-label="avoidance delta-v budget in m/s"
        value={Number((budgetKmS * 1e3).toPrecision(6))}
        schema={avoidanceBudgetSchema}
        onCommit={(avoidance_budget_m_s) => setSettings({ avoidance_budget_m_s })}
      />
    </div>
  );
}

function Assessment({
  assessment,
  burns: { usable, late },
  targetKm,
}: {
  assessment: ColaAssessment;
  burns: AvoidanceBurns;
  targetKm: number;
}) {
  if (assessment.status === 'nominal') {
    return <Note>no mid-leg pass comes closer than {formatDistanceKm(targetKm)}.</Note>;
  }
  const secondary =
    assessment.status === 'secondary_conjunction'
      ? assessment.secondary_violations.filter((v) =>
          usable.some((m) => m.leg_index === v.original_leg_index),
        )
      : [];
  return (
    <>
      {usable.map((m) => (
        <Burn key={m.leg_index} burn={m} targetKm={targetKm} />
      ))}
      {late.map((m) => (
        <Problem key={m.leg_index}>
          {`leg ${m.leg_index + 1}: the engine's burn comes after a pass that is too close, so it cannot prevent it.`}
        </Problem>
      ))}
      {secondary.map((v) => (
        <Problem key={`${v.original_leg_index}-${v.violated_leg_index}`}>
          {`the leg ${v.original_leg_index + 1} burn then brings leg ${v.violated_leg_index + 1} to ${formatDistanceKm(v.poca.distance_km)}.`}
        </Problem>
      ))}
      {assessment.skipped.map((s) => (
        <Problem key={s.leg_index}>
          {`no burn for leg ${s.leg_index + 1}: ${s.error_message}`}
        </Problem>
      ))}
      {usable.length > 0 ? (
        <Note>suggestion only, not added to the plan. flying it also shifts later waypoints.</Note>
      ) : null}
    </>
  );
}

function Problem({ children }: { children: string }) {
  return <p className="font-mono text-[10px] text-signal-abort">{children}</p>;
}

function Burn({ burn, targetKm }: { burn: AvoidanceManeuver; targetKm: number }) {
  const short = burn.post_avoidance_poca_km < targetKm;
  return (
    <div className="flex flex-col gap-1">
      <KV
        k={`leg ${burn.leg_index + 1} ${CORRECTION_LABELS[burn.correction_type]}`}
        v={formatDvKmS(burn.fuel_cost_km_s)}
      />
      <KV k="R/I/C m/s" v={burn.dv_ric_km_s.map((v) => (v * 1e3).toFixed(2)).join(' / ')} />
      <KV
        k={short ? 'clears to (short)' : 'clears to'}
        v={formatDistanceKm(burn.post_avoidance_poca_km)}
        color={short ? 'text-signal-hold' : 'text-signal-go'}
      />
    </div>
  );
}
