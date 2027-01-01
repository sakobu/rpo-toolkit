import type { AvoidanceManeuver, ColaAssessment, CorrectionType } from 'rpo-wasm';

import { avoidanceManeuvers, type LegApproach } from '@/domain/missionAnalysis';
import type { Level } from '@/domain/verdict';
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
  `${indexes.length === 1 ? 'Leg' : 'Legs'} ${indexes.map((i) => i + 1).join(', ')}`;

// Moving the waypoint is then an alternative to a burn.
const legsClosestAtEnd = (
  approaches: readonly (LegApproach | null)[],
  keepOutKm: number,
): number[] => approaches.flatMap((a, i) => (a?.atLegEnd && a.distanceKm < keepOutKm ? [i] : []));

type Headline = { text: string; level?: Level };

function toHeadline(avoidance: Props['avoidance']): Headline {
  if (avoidance.status === 'err') return { text: 'Unavailable', level: 'warn' };
  const { assessment } = avoidance.value;
  if (assessment.status === 'nominal') return { text: 'Not needed' };
  const burns = avoidanceManeuvers(assessment);
  return burns.length === 0
    ? { text: 'No usable burn', level: 'fail' }
    : {
        text: formatDvKmS(burns.reduce((sum, m) => sum + m.fuel_cost_km_s, 0)),
        level: 'warn',
      };
}

export function AvoidanceSection({ avoidance, approaches, keepOutKm }: Props) {
  const atEnd = legsClosestAtEnd(approaches.status === 'ok' ? approaches.value : [], keepOutKm);
  const { text, level } = toHeadline(avoidance);
  return (
    <AnalysisSection title="Avoidance burn" headline={text} level={level}>
      {avoidance.status === 'ok' ? (
        <>
          <AvoidanceInputs
            targetKm={avoidance.value.config.target_distance_km}
            budgetKmS={avoidance.value.config.max_dv_km_s}
          />
          <Assessment
            assessment={avoidance.value.assessment}
            targetKm={avoidance.value.config.target_distance_km}
          />
        </>
      ) : (
        <Note>{avoidance.message}</Note>
      )}
      {atEnd.length > 0 ? (
        <Note>
          {`${legList(atEnd)}: closest at the start or end of the leg. Moving that waypoint or the start also fixes it, without a burn.`}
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
        label="Clear to (km)"
        aria-label="Distance to reach after avoidance in km, at least the keep-out"
        value={targetKm}
        schema={avoidanceTargetSchema}
        onCommit={(avoidance_target_km) => setSettings({ avoidance_target_km })}
      />
      <NumberField
        id="avoidance-budget"
        label="Max Δv (m/s)"
        aria-label="Avoidance delta-v budget in m/s"
        value={Number((budgetKmS * 1e3).toPrecision(6))}
        schema={avoidanceBudgetSchema}
        onCommit={(avoidance_budget_m_s) => setSettings({ avoidance_budget_m_s })}
      />
    </div>
  );
}

function Assessment({ assessment, targetKm }: { assessment: ColaAssessment; targetKm: number }) {
  if (assessment.status === 'nominal') {
    return <Note>No leg comes closer than {formatDistanceKm(targetKm)}.</Note>;
  }
  const secondary =
    assessment.status === 'secondary_conjunction' ? assessment.secondary_violations : [];
  return (
    <>
      {assessment.maneuvers.map((m) => (
        <Burn key={m.leg_index} burn={m} targetKm={targetKm} />
      ))}
      {secondary.map((v) => (
        <Problem key={`${v.original_leg_index}-${v.violated_leg_index}`}>
          {`The leg ${v.original_leg_index + 1} burn then brings leg ${v.violated_leg_index + 1} to ${formatDistanceKm(v.poca.distance_km)}.`}
        </Problem>
      ))}
      {assessment.skipped.map((s) => (
        <Problem key={`${s.leg_index}-${s.error_message}`}>
          {`No burn for leg ${s.leg_index + 1}: ${s.error_message}`}
        </Problem>
      ))}
      {assessment.unverified.map((u) => (
        <Problem key={`unverified-${u.original_leg_index}`}>
          {`The leg ${u.original_leg_index + 1} burn is not checked from leg ${u.first_unchecked_leg_index + 1} on: ${u.error_message}`}
        </Problem>
      ))}
      {assessment.maneuvers.length > 0 ? (
        <Note>Suggestion only, not added to the plan. Flying it also shifts later waypoints.</Note>
      ) : null}
    </>
  );
}

function Problem({ children }: { children: string }) {
  return <p className="font-mono text-xs text-signal-abort">{children}</p>;
}

function Burn({ burn, targetKm }: { burn: AvoidanceManeuver; targetKm: number }) {
  const short = burn.post_avoidance_poca_km < targetKm;
  return (
    <div className="flex flex-col gap-1">
      <KV
        k={`Leg ${burn.leg_index + 1} ${CORRECTION_LABELS[burn.correction_type]}`}
        v={formatDvKmS(burn.fuel_cost_km_s)}
      />
      <KV k="R/I/C m/s" v={burn.dv_ric_km_s.map((v) => (v * 1e3).toFixed(2)).join(' / ')} />
      <KV
        k={short ? 'Clears to (short)' : 'Clears to'}
        v={formatDistanceKm(burn.post_avoidance_poca_km)}
        color={short ? 'text-signal-hold' : 'text-signal-go'}
      />
    </div>
  );
}
