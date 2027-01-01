import type { ManeuverLeg } from 'rpo-wasm';

import { avoidanceManeuvers, legStartsS } from '@/domain/missionAnalysis';
import { legBurnsKmS } from '@/domain/missionPlan';
import type { ShadowBand, ShadowKind } from '@/domain/shadowPass';
import type { MissionAnalysis } from '@/stores/analysis';
import { secondsBetween } from '@/utils/epoch';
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

/// An arrival and the next departure happen at the same moment, so each stop is
/// one tick with both burns.
function plannedBurns({ mission }: MissionAnalysis, starts: readonly number[]): Burn[] {
  const burns = mission.legs.map(legBurnsKmS);
  return [...starts, mission.total_duration_s].flatMap((atS, i) => {
    const arrival = burns[i - 1]?.arrival ?? 0;
    const departure = burns[i]?.departure ?? 0;
    const dvKmS = arrival + departure;
    if (dvKmS === 0) return [];
    const text = i === 0 ? 'Start' : `WP${i}`;
    const parts = [
      ...(arrival > 0 ? [`Arrive ${formatDvKmS(arrival)}`] : []),
      ...(departure > 0 ? [`Depart ${formatDvKmS(departure)}`] : []),
    ];
    return [
      {
        key: text,
        atS,
        dvKmS,
        text,
        edge: 'bottom',
        color: 'bg-viz-numerical',
        title: `${text}, ${parts.join(', ')}, ${at(atS)}`,
      },
    ];
  });
}

function avoidanceBurns({ avoidance, mission }: MissionAnalysis): Burn[] {
  if (avoidance.status === 'err') return [];
  const missionStart = mission.legs[0].departure_maneuver.epoch;
  return avoidanceManeuvers(avoidance.value.assessment).map((m) => {
    const atS = secondsBetween(missionStart, m.epoch);
    return {
      key: `avoid-${m.leg_index}`,
      atS,
      dvKmS: m.fuel_cost_km_s,
      text: 'Suggested avoid',
      edge: 'top',
      color: 'bg-signal-go',
      title: `Suggested avoidance on leg ${m.leg_index + 1}, ${formatDvKmS(m.fuel_cost_km_s)}, ${at(atS)}`,
    };
  });
}

function maneuverRow(analysis: MissionAnalysis, starts: readonly number[]): TimelineRow {
  const burns = [...plannedBurns(analysis, starts), ...avoidanceBurns(analysis)];
  const largest = Math.max(...burns.map((b) => b.dvKmS));
  return {
    id: 'maneuvers',
    label: 'Maneuvers',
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
    title: `Leg ${i + 1}, ${formatDurationShort(leg.tof_s)}, ${isHold(leg) ? 'hold' : 'transit'} at WP${i + 1}, ${formatDvKmS(leg.total_dv_km_s)}`,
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

const separationRow = (
  { mission, approaches, keepOutKm }: MissionAnalysis,
  starts: readonly number[],
): TimelineRow => ({
  id: 'separation',
  label: 'Separation',
  kind: 'profile',
  segments: mission.legs.map((leg, i) =>
    leg.trajectory.map((s) => [starts[i] + s.elapsed_s, vectorMag(s.ric.position_ric_km)] as const),
  ),
  threshold: { value: keepOutKm, label: 'Keep-out' },
  markers: (approaches.status === 'ok' ? approaches.value : []).flatMap((a, i) => {
    if (a === null) return [];
    const atS = starts[i] + a.elapsedS;
    return [
      {
        key: `closest-${i}`,
        atS,
        value: a.distanceKm,
        title: `Leg ${i + 1} closest, ${formatDistanceKm(a.distanceKm)}, ${at(atS)}`,
      },
    ];
  }),
  format: formatDistanceKm,
});

function eiRows({ transit }: MissionAnalysis, starts: readonly number[]): TimelineRow[] {
  if (transit === null || transit.status === 'err') return [];
  const { legs, minSeparationKm } = transit.value;
  return [
    {
      id: 'ei-separation',
      label: 'e/i separation',
      kind: 'profile',
      segments: legs.flatMap((leg, i) =>
        leg ? [leg.profile.map((p) => [starts[i] + p.elapsed_s, p.ei_separation_km] as const)] : [],
      ),
      threshold: { value: minSeparationKm, label: 'Minimum' },
      markers: [],
      format: formatDistanceKm,
    },
  ];
}

export function timelineRows(analysis: MissionAnalysis): TimelineRow[] {
  const starts = legStartsS(analysis.mission);
  const { eclipse } = analysis;
  return [
    maneuverRow(analysis, starts),
    legRow(analysis, starts),
    ...(eclipse.status === 'ok'
      ? [
          shadowRow('chief-eclipse', 'Chief eclipse', eclipse.value.bands.chief),
          shadowRow('deputy-eclipse', 'Deputy eclipse', eclipse.value.bands.deputy),
        ]
      : []),
    separationRow(analysis, starts),
    ...eiRows(analysis, starts),
  ];
}
