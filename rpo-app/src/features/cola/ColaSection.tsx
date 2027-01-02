import type { CorrectionType, LegCola, ManeuverLeg } from 'rpo-wasm';

import type { LegApproach } from '@/domain/missionAnalysis';
import type { Level } from '@/domain/verdict';
import { AnalysisSection, Note, UnavailableSection } from '@/features/analysis/AnalysisSection';
import type { MissionAnalysis } from '@/stores/analysis';
import { usePlanner } from '@/stores/planner';
import { KV } from '@/ui/KV';
import { formatDistanceKm, formatDurationShort, formatDvKmS } from '@/utils/format';

import { ColaInputs } from './ColaInputs';
import { ColaToggle } from './ColaToggle';

type Props = Pick<MissionAnalysis, 'cola' | 'approaches' | 'keepOutKm' | 'mission'>;
type Assessed = Extract<Props['cola'], { status: 'ok' }>['value'];

const TITLE = 'COLA';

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

function toHeadline(
  { assessment: { suggestions, skipped } }: Assessed,
  legs: readonly ManeuverLeg[],
): Headline {
  if (suggestions.length > 0) {
    const extraKmS = suggestions.reduce((sum, { cola }) => sum + cola.extra_dv_km_s, 0);
    return { text: `Δv ${formatDvKmS(extraKmS)} suggested`, level: 'warn' };
  }
  if (skipped.length > 0) return { text: 'No solution', level: 'fail' };
  return legs.some((leg) => leg.cola)
    ? { text: 'In the plan', level: 'pass' }
    : { text: 'Not needed' };
}

/** Burns that clear the legs which pass too close, in the plan or suggested for it. */
export function ColaSection({ cola, approaches, keepOutKm, mission }: Props) {
  const waypoints = usePlanner((s) => s.waypoints);
  if (cola.status === 'err') return <UnavailableSection title={TITLE} reason={cola.message} />;

  const { assessment, config } = cola.value;
  const targetKm = config.target_distance_km;
  const atEnd = legsClosestAtEnd(approaches.status === 'ok' ? approaches.value : [], keepOutKm);
  const flown = mission.legs.flatMap((leg, i) => (leg.cola ? [{ leg: i, cola: leg.cola }] : []));
  const standby = mission.legs.flatMap((leg, i) => (waypoints[i]?.cola && !leg.cola ? [i] : []));
  const isClear =
    flown.length === 0 && assessment.suggestions.length === 0 && assessment.skipped.length === 0;

  const { text, level } = toHeadline(cola.value, mission.legs);
  return (
    <AnalysisSection title={TITLE} headline={text} level={level}>
      <ColaInputs />
      {isClear ? <Note>POCA is {formatDistanceKm(targetKm)} or more on every leg.</Note> : null}
      {flown.map(({ leg, cola: planned }) => (
        <LegColaDetails key={leg} legIndex={leg} cola={planned} inPlan />
      ))}
      {assessment.suggestions.map(({ leg_index, cola: suggested }) => (
        <LegColaDetails key={leg_index} legIndex={leg_index} cola={suggested} inPlan={false} />
      ))}
      {assessment.skipped.map(({ leg_index, error_message }) => (
        <p key={leg_index} className="font-mono text-xs text-signal-abort">
          {`No COLA for leg ${leg_index + 1}: ${error_message}`}
        </p>
      ))}
      {standby.length > 0 ? (
        <Note>
          {`${legList(standby)}: COLA applied, but the leg is clear without it. No burns are planned.`}
        </Note>
      ) : null}
      {atEnd.length > 0 ? (
        <Note>
          {`${legList(atEnd)}: POCA is at the start or end of the leg. Move that waypoint or the start to raise it.`}
        </Note>
      ) : null}
    </AnalysisSection>
  );
}

const burnText = ({ burn, start_s }: LegCola['avoidance']): string =>
  `Δv ${formatDvKmS(Math.hypot(...burn.dv_ric_km_s))} at ${formatDurationShort(start_s)}`;

// To two decimals, without a negative zero.
const toMS = (kmS: number): number => Math.round(kmS * 1e5) / 1e2 + 0;

const componentsMS = ({ burn }: LegCola['avoidance']): string =>
  burn.dv_ric_km_s.map((v) => toMS(v).toFixed(2)).join(' / ');

type DetailsProps = { legIndex: number; cola: LegCola; inPlan: boolean };

function LegColaDetails({ legIndex, cola, inPlan }: DetailsProps) {
  return (
    <div className="flex flex-col gap-1">
      <div className="flex items-center justify-between gap-2">
        <span className="text-xs text-text">
          {`Leg ${legIndex + 1}, ${CORRECTION_LABELS[cola.correction_type]}${inPlan ? '' : ', suggested'}`}
        </span>
        <ColaToggle legIndex={legIndex} applied={inPlan} />
      </div>
      <KV k="COLA burn" v={burnText(cola.avoidance)} />
      <KV k="Δv R/I/C (m/s)" v={componentsMS(cola.avoidance)} />
      <KV k="Rejoin burn" v={burnText(cola.rejoin)} />
      <KV k="Δv R/I/C (m/s)" v={componentsMS(cola.rejoin)} />
      <KV
        k={inPlan ? 'Adds to total Δv' : 'Would add to total Δv'}
        v={formatDvKmS(cola.extra_dv_km_s)}
      />
      <KV k="POCA with COLA" v={formatDistanceKm(cola.poca_km)} color="text-signal-go" />
      <KV k="POCA if the rejoin burn is missed" v={formatDistanceKm(cola.missed_rejoin_poca_km)} />
      {inPlan ? null : (
        <Note>
          {`WP${legIndex + 1} is still reached on time, and the later legs do not change.`}
        </Note>
      )}
    </div>
  );
}
