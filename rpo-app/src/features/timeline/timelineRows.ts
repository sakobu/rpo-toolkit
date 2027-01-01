import type { ManeuverLeg } from 'rpo-wasm';

import { COLA_BURN_NAMES, type ColaBurn, colaBurns, stopBurns, stopName } from '@/domain/burns';
import { legStartsS } from '@/domain/missionAnalysis';
import type { ShadowBand, ShadowKind } from '@/domain/shadowPass';
import type { MissionAnalysis } from '@/stores/analysis';
import { formatDistanceKm, formatDurationShort, formatDvKmS } from '@/utils/format';
import { vectorMag } from '@/utils/math';

// Every time is in seconds from mission start.
export type TimelineBar = {
  key: string;
  startS: number;
  endS: number;
  color: string;
  title: string;
  text?: string;
};
export type TimelineTick = {
  key: string;
  atS: number;
  /// Fraction of the row height.
  height: number;
  /// Ticks on opposite edges can sit close in time without their labels touching.
  edge: 'top' | 'bottom';
  color: string;
  title: string;
  text: string;
};
export type TimelineMarker = { key: string; atS: number; value: number; title: string };
export type ProfilePoint = readonly [atS: number, value: number];

type RowBase = { id: string; label: string };

/// One row per kind of thing. A new row is a new entry in `timelineRows`; the
/// layout only knows these three shapes.
export type TimelineRow =
  | (RowBase & { kind: 'bars'; bars: readonly TimelineBar[] })
  | (RowBase & { kind: 'ticks'; ticks: readonly TimelineTick[] })
  | (RowBase & {
      kind: 'profile';
      /// One unbroken curve per entry. A leg with no data leaves a gap.
      segments: readonly (readonly ProfilePoint[])[];
      threshold: { value: number; label: string };
      markers: readonly TimelineMarker[];
      format: (value: number) => string;
    });

export const SHADOW_COLORS: Record<ShadowKind, string> = {
  umbra: 'bg-viz-shadow',
  penumbra: 'bg-viz-shadow/50',
};

const MIN_TICK_HEIGHT = 0.15;

const at = (seconds: number): string => `T+ ${formatDurationShort(seconds)}`;

const isHold = (leg: ManeuverLeg): boolean => vectorMag(leg.target_velocity_ric_km_s) === 0;

type Burn = Omit<TimelineTick, 'height'> & { dvKmS: number };

/// One tick per stop. The ticks add up to the total delta-v.
const plannedBurns = ({ mission }: MissionAnalysis): Burn[] =>
  stopBurns(mission)
    .filter((burn) => burn.dvKmS > 0)
    .map(({ stop, atS, dvKmS }) => ({
      key: stopName(stop),
      atS,
      dvKmS,
      text: stopName(stop),
      edge: 'bottom',
      color: 'bg-viz-numerical',
      title: `${stopName(stop)}, Δv ${formatDvKmS(dvKmS)}, ${at(atS)}`,
    }));

const COLA_TICK_TEXT: Record<ColaBurn['kind'], string> = { cola: 'COLA', rejoin: 'Rejoin' };

const toColaTick = ({ kind, legIndex, atS, dvKmS }: ColaBurn, suggested: boolean): Burn => ({
  key: `${kind}-${legIndex}`,
  atS,
  dvKmS,
  text: COLA_TICK_TEXT[kind],
  edge: 'top',
  color: suggested ? 'bg-signal-go/40' : 'bg-signal-go',
  title: `${suggested ? 'Suggested: ' : ''}${COLA_BURN_NAMES[kind]} on leg ${legIndex + 1}, Δv ${formatDvKmS(dvKmS)}, ${at(atS)}`,
});

/// The COLA burns of the plan, and fainter the ones suggested for it.
const colaTicks = ({ cola, mission }: MissionAnalysis, starts: readonly number[]): Burn[] => [
  ...mission.legs.flatMap((leg, i) =>
    leg.cola ? colaBurns(leg.cola, i, starts[i]).map((burn) => toColaTick(burn, false)) : [],
  ),
  ...(cola.status === 'ok' ? cola.value.assessment.suggestions : []).flatMap((s) =>
    colaBurns(s.cola, s.leg_index, starts[s.leg_index]).map((burn) => toColaTick(burn, true)),
  ),
];

function burnRow(analysis: MissionAnalysis, starts: readonly number[]): TimelineRow {
  const burns = [...plannedBurns(analysis), ...colaTicks(analysis, starts)];
  const largest = Math.max(...burns.map((b) => b.dvKmS));
  return {
    id: 'burns',
    label: 'Burns (Δv)',
    kind: 'ticks',
    ticks: burns.map(({ dvKmS, ...tick }) => ({
      ...tick,
      height: Math.max(MIN_TICK_HEIGHT, dvKmS / largest),
    })),
  };
}

const legRow = ({ mission }: MissionAnalysis, starts: readonly number[]): TimelineRow => ({
  id: 'legs',
  label: 'Legs',
  kind: 'bars',
  bars: mission.legs.map((leg, i) => ({
    key: `leg-${i}`,
    startS: starts[i],
    endS: starts[i] + leg.tof_s,
    color: 'bg-viz-analytical/25',
    title: `Leg ${i + 1}, ${formatDurationShort(leg.tof_s)}, ${isHold(leg) ? 'hold' : 'transit'} at WP${i + 1}`,
    text: `${formatDurationShort(leg.tof_s)}, ${isHold(leg) ? 'hold' : 'transit'}`,
  })),
});

const shadowRow = (id: string, label: string, bands: readonly ShadowBand[]): TimelineRow => ({
  id,
  label,
  kind: 'bars',
  bars: bands.map((b) => ({
    key: `${b.kind}-${b.startS}`,
    startS: b.startS,
    endS: b.endS,
    color: SHADOW_COLORS[b.kind],
    title: `${b.kind}, ${at(b.startS)} to ${at(b.endS)}`,
  })),
});

const rangeRow = (
  { mission, approaches, keepOutKm }: MissionAnalysis,
  starts: readonly number[],
): TimelineRow => ({
  id: 'range',
  label: 'Range',
  kind: 'profile',
  segments: mission.legs.map((leg, i) =>
    leg.trajectory.map((s) => [starts[i] + s.elapsed_s, vectorMag(s.ric.position_ric_km)] as const),
  ),
  threshold: { value: keepOutKm, label: 'KOS' },
  markers: (approaches.status === 'ok' ? approaches.value : []).flatMap((a, i) => {
    if (a === null) return [];
    const atS = starts[i] + a.elapsedS;
    return [
      {
        key: `closest-${i}`,
        atS,
        value: a.distanceKm,
        title: `POCA leg ${i + 1}, ${formatDistanceKm(a.distanceKm)}, ${at(atS)}`,
      },
    ];
  }),
  format: formatDistanceKm,
});

function passiveRows({ transit }: MissionAnalysis, starts: readonly number[]): TimelineRow[] {
  if (transit === null || transit.status === 'err') return [];
  const { legs, minSeparationKm } = transit.value;
  return [
    {
      id: 'passive-separation',
      label: 'Passive separation',
      kind: 'profile',
      segments: legs.flatMap((leg, i) =>
        leg ? [leg.profile.map((p) => [starts[i] + p.elapsed_s, p.ei_separation_km] as const)] : [],
      ),
      threshold: { value: minSeparationKm, label: 'Limit' },
      markers: [],
      format: formatDistanceKm,
    },
  ];
}

export function timelineRows(analysis: MissionAnalysis): TimelineRow[] {
  const starts = legStartsS(analysis.mission);
  const { eclipse } = analysis;
  return [
    burnRow(analysis, starts),
    legRow(analysis, starts),
    ...(eclipse.status === 'ok'
      ? [
          shadowRow('chief-eclipse', 'Chief eclipse', eclipse.value.bands.chief),
          shadowRow('deputy-eclipse', 'Deputy eclipse', eclipse.value.bands.deputy),
        ]
      : []),
    rangeRow(analysis, starts),
    ...passiveRows(analysis, starts),
  ];
}
