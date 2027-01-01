import type { AvoidanceManeuver } from 'rpo-wasm';

import { type StopBurn, stopBurns, stopName } from '@/domain/burns';
import { avoidanceManeuvers, legStartsS, positionAt } from '@/domain/missionAnalysis';
import type { MissionAnalysis } from '@/stores/analysis';
import { secondsBetween } from '@/utils/epoch';
import { formatDistanceKm, formatDurationShort, formatDvKmS } from '@/utils/format';
import { vectorMag } from '@/utils/math';
import type { Vec3 } from '@/viewport3d/types';

import { BURN_MIN_SHOWN_RATIO } from './constants';
import { ricKmToM } from './scene';

/// What a marker stands for, shown while the pointer is on it.
export type MarkerInfo = { title: string; lines: readonly string[] };

export type BurnArrow = {
  key: string;
  kind: 'planned' | 'cola';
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

/// The total delta-v counts the arrival and the departure burn on their own, so
/// it is named here wherever it differs from the burn that is drawn.
function burnLines(burn: StopBurn): string[] {
  const { arrivalDvKmS, departureDvKmS, combinedDvKmS, countedDvKmS } = burn;
  if (arrivalDvKmS === 0 || departureDvKmS === 0) return [`Burn ${formatDvKmS(combinedDvKmS)}`];
  return [
    `Combined burn ${formatDvKmS(combinedDvKmS)}`,
    `Arrival ${formatDvKmS(arrivalDvKmS)}, departure ${formatDvKmS(departureDvKmS)}`,
    `Counts as ${formatDvKmS(countedDvKmS)} in the total Δv`,
  ];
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
  directionRic: toDirection(burn.combinedDvRicKmS, burn.combinedDvKmS),
  dvKmS: burn.combinedDvKmS,
  info: {
    title: `${stopName(burn.stop)} burn`,
    lines: [...burnLines(burn), at(burn.atS)],
  },
});

function colaArrows({ avoidance, mission }: MissionAnalysis): BurnArrow[] {
  if (avoidance.status === 'err') return [];
  const starts = legStartsS(mission);
  const missionStart = mission.legs[0].departure_maneuver.epoch;
  const toArrow = (m: AvoidanceManeuver): BurnArrow[] => {
    const atS = secondsBetween(missionStart, m.epoch);
    const position = positionAt(mission.legs[m.leg_index].trajectory, atS - starts[m.leg_index]);
    const dvKmS = vectorMag(m.dv_ric_km_s);
    if (position === null || dvKmS === 0) return [];
    return [
      {
        key: `cola-${m.leg_index}`,
        kind: 'cola',
        positionRicM: ricKmToM(position),
        directionRic: toDirection(m.dv_ric_km_s, dvKmS),
        dvKmS,
        info: {
          title: `COLA burn, leg ${m.leg_index + 1}`,
          lines: [
            `Δv ${formatDvKmS(dvKmS)}, ${at(atS)}`,
            `Post-COLA POCA ${formatDistanceKm(m.post_avoidance_poca_km)}`,
            'Advisory, not part of the plan',
          ],
        },
      },
    ];
  };
  return avoidanceManeuvers(avoidance.value.assessment).flatMap(toArrow);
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
  const planned = stops.filter((b) => b.combinedDvKmS > 0).map(toPlannedArrow);
  const burns = [...planned, ...colaArrows(analysis)];
  const longestDvKmS = Math.max(0, ...burns.map((b) => b.dvKmS));
  return {
    stops: stops.map(toStopMarker),
    pocas: pocaMarkers(analysis),
    burns: burns.filter((b) => b.dvKmS >= longestDvKmS * BURN_MIN_SHOWN_RATIO),
    longestDvKmS,
  };
}
