import {
  COLA_BURN_NAMES,
  type ColaBurn,
  colaBurns,
  type StopBurn,
  stopBurns,
  stopName,
} from '@/domain/burns';
import { legStartsS, positionAt } from '@/domain/missionAnalysis';
import type { MissionAnalysis } from '@/stores/analysis';
import { formatDistanceKm, formatDurationShort, formatDvKmS } from '@/utils/format';
import { vectorMag } from '@/utils/math';
import type { Vec3 } from '@/viewport3d/types';

import { BURN_MIN_SHOWN_RATIO } from './constants';
import { ricKmToM } from './scene';

/// What a marker stands for, shown while the pointer is on it.
export type MarkerInfo = { title: string; lines: readonly string[] };

export type BurnArrow = {
  key: string;
  /// `suggested` is a COLA burn that is not part of the plan.
  kind: 'planned' | 'cola' | 'suggested';
  positionRicM: Vec3;
  directionRic: Vec3;
  dvKmS: number;
  info: MarkerInfo;
};

export type PocaMarker = {
  key: string;
  positionRicM: Vec3;
  isMissionMinimum: boolean;
  info: MarkerInfo;
};

export type StopMarker = { stop: number; positionRicM: Vec3; info: MarkerInfo };

export type MissionMarkers = {
  /// Index 0 is the mission start, index `n` is waypoint `n`.
  stops: StopMarker[];
  pocas: PocaMarker[];
  burns: BurnArrow[];
  /// The burn drawn at full length. The others are in proportion to it.
  longestDvKmS: number;
};

export const NO_MARKERS: MissionMarkers = { stops: [], pocas: [], burns: [], longestDvKmS: 0 };

const at = (elapsedS: number): string => `T+ ${formatDurationShort(elapsedS)}`;

function burnLines({ arrivalDvKmS, departureDvKmS, dvKmS }: StopBurn): string[] {
  const parts = `Arrival Δv ${formatDvKmS(arrivalDvKmS)}, departure Δv ${formatDvKmS(departureDvKmS)}`;
  return [`Δv ${formatDvKmS(dvKmS)}`, ...(arrivalDvKmS > 0 && departureDvKmS > 0 ? [parts] : [])];
}

const toDirection = ([r, i, c]: Vec3, magnitude: number): Vec3 => [
  r / magnitude,
  i / magnitude,
  c / magnitude,
];

const toStopMarker = (burn: StopBurn): StopMarker => ({
  stop: burn.stop,
  positionRicM: ricKmToM(burn.positionRicKm),
  info: {
    title: stopName(burn.stop),
    lines: [
      `Range ${formatDistanceKm(vectorMag(burn.positionRicKm))}, ${at(burn.atS)}`,
      ...burnLines(burn),
    ],
  },
});

const toPlannedArrow = (burn: StopBurn): BurnArrow => ({
  key: stopName(burn.stop),
  kind: 'planned',
  positionRicM: ricKmToM(burn.positionRicKm),
  directionRic: toDirection(burn.dvRicKmS, burn.dvKmS),
  dvKmS: burn.dvKmS,
  info: {
    title: `${stopName(burn.stop)} burn`,
    lines: [...burnLines(burn), at(burn.atS)],
  },
});

const COLA_BURN_RESULT: Record<ColaBurn['kind'], (cola: ColaBurn['cola']) => string> = {
  cola: (cola) => `POCA with COLA ${formatDistanceKm(cola.poca_km)}`,
  rejoin: (cola) => `POCA if this burn is missed ${formatDistanceKm(cola.missed_rejoin_poca_km)}`,
};

const toColaArrow =
  ({ mission }: MissionAnalysis, kind: 'cola' | 'suggested') =>
  (burn: ColaBurn): BurnArrow[] => {
    const position = positionAt(mission.legs[burn.legIndex].trajectory, burn.legS);
    if (position === null || burn.dvKmS === 0) return [];
    return [
      {
        key: `${burn.kind}-${burn.legIndex}`,
        kind,
        positionRicM: ricKmToM(position),
        directionRic: toDirection(burn.dvRicKmS, burn.dvKmS),
        dvKmS: burn.dvKmS,
        info: {
          title: `${COLA_BURN_NAMES[burn.kind]}, leg ${burn.legIndex + 1}`,
          lines: [
            `Δv ${formatDvKmS(burn.dvKmS)}, ${at(burn.atS)}`,
            COLA_BURN_RESULT[burn.kind](burn.cola),
            ...(kind === 'suggested' ? ['Suggested, not part of the plan'] : []),
          ],
        },
      },
    ];
  };

function colaArrows(analysis: MissionAnalysis): BurnArrow[] {
  const { cola, mission } = analysis;
  const starts = legStartsS(mission);
  const planned = mission.legs.flatMap((leg, i) =>
    leg.cola ? colaBurns(leg.cola, i, starts[i]) : [],
  );
  // The rejoin burn of a suggestion is on a path that is not drawn yet.
  const suggested = (cola.status === 'ok' ? cola.value.assessment.suggestions : [])
    .flatMap((s) => colaBurns(s.cola, s.leg_index, starts[s.leg_index]))
    .filter((burn) => burn.kind === 'cola');
  return [
    ...planned.flatMap(toColaArrow(analysis, 'cola')),
    ...suggested.flatMap(toColaArrow(analysis, 'suggested')),
  ];
}

function pocaMarkers({ approaches, mission }: MissionAnalysis): PocaMarker[] {
  if (approaches.status === 'err') return [];
  const starts = legStartsS(mission);
  return approaches.value.flatMap((a, i) =>
    a === null
      ? []
      : [
          {
            key: `poca-${i}`,
            positionRicM: ricKmToM(a.positionRicKm),
            isMissionMinimum: a.isMissionMinimum,
            info: {
              title: `POCA, leg ${i + 1}`,
              lines: [
                `Range ${formatDistanceKm(a.distanceKm)}`,
                `TCA ${at(starts[i] + a.elapsedS)}`,
                ...(a.isMissionMinimum ? ['Smallest of the whole plan'] : []),
              ],
            },
          },
        ],
  );
}

export function missionMarkers(analysis: MissionAnalysis): MissionMarkers {
  const stops = stopBurns(analysis.mission);
  const planned = stops.filter((b) => b.dvKmS > 0).map(toPlannedArrow);
  const burns = [...planned, ...colaArrows(analysis)];
  const longestDvKmS = Math.max(0, ...burns.map((b) => b.dvKmS));
  return {
    stops: stops.map(toStopMarker),
    pocas: pocaMarkers(analysis),
    burns: burns.filter((b) => b.dvKmS >= longestDvKmS * BURN_MIN_SHOWN_RATIO),
    longestDvKmS,
  };
}
