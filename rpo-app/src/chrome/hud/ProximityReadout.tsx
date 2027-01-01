import { useMemo } from 'react';

import type { WaypointMission } from 'rpo-wasm';

import { QNS_COMPONENTS, QNS_LABELS } from '@/features/transfer/lambertRequest';
import { RIC_AXIS_LABELS } from '@/features/waypoints/waypoint';
import { useAnalysis } from '@/stores/analysis';
import { planVerdict, selectTransfer, usePlanner } from '@/stores/planner';
import type { HudReadoutFrame } from '@/stores/ui';
import { useMissionStart } from '@/stores/useMissionStart';
import { Caps } from '@/ui/Caps';
import { Chip } from '@/ui/Chip';
import { KV } from '@/ui/KV';
import { SegControl } from '@/ui/SegControl';
import {
  formatDistanceKm,
  formatDurationShort,
  formatDvKmS,
  formatNumber,
  formatPercent,
  formatRoeComponent,
} from '@/utils/format';
import { vectorMag } from '@/utils/math';
import { relativePositionRicKm } from '@/wasm/ric';

type ProximityReadoutProps = {
  frame: HudReadoutFrame;
  onFrameChange: (f: HudReadoutFrame) => void;
};

const orDash = (value: number | null | undefined, format: (n: number) => string): string =>
  value === null || value === undefined ? '—' : format(value);

export function ProximityReadout({ frame, onFrameChange }: ProximityReadoutProps) {
  const plan = usePlanner((s) => s.missionPlan);
  const transfer = usePlanner(selectTransfer);
  const uncertainty = useAnalysis((s) => s.analysis?.uncertainty);
  const eclipse = useAnalysis((s) => s.analysis?.eclipse);
  const start = useMissionStart();

  const startRangeKm = useMemo(() => {
    const position = start ? relativePositionRicKm(start.chief, start.deputy) : null;
    return position ? vectorMag(position) : null;
  }, [start]);
  const verdict = useMemo(() => planVerdict(plan), [plan]);

  const mission = plan.status === 'ok' ? plan.slot.mission : null;
  const lambertDvKmS = transfer?.lambert_dv_km_s ?? 0;
  const operational = mission?.safety?.operational;

  return (
    <div className="flex flex-col gap-2 font-mono text-[11px] text-text-dim">
      <KV k="start range" v={orDash(startRangeKm, formatDistanceKm)} />
      <KV k="duration" v={orDash(mission?.total_duration_s, formatDurationShort)} />
      <KV k="Δv waypoints" v={orDash(mission?.total_dv_km_s, formatDvKmS)} />
      {lambertDvKmS > 0 ? (
        <KV
          k="Δv with transfer"
          v={mission ? formatDvKmS(mission.total_dv_km_s + lambertDvKmS) : '—'}
        />
      ) : null}

      <div className="flex items-center justify-between border-t border-border pt-2">
        <Caps>safety</Caps>
        {verdict ? (
          <Chip tone={verdict.keepOutViolated ? 'abort' : 'go'}>
            {verdict.keepOutViolated ? 'keep-out violated' : 'clear'}
          </Chip>
        ) : null}
      </div>
      <KV
        k="min distance"
        v={orDash(verdict?.closest?.distance_km, formatDistanceKm)}
        color={verdict?.keepOutViolated ? 'text-signal-abort' : 'text-text'}
      />
      <KV k="min r/c" v={orDash(operational?.min_rc_separation_km, formatDistanceKm)} />
      <KV
        k="min e/i (advisory)"
        v={orDash(verdict?.minEiKm, formatDistanceKm)}
        color={verdict?.passiveBelowThreshold ? 'text-signal-hold' : 'text-text'}
      />
      <KV k="min if burn missed" v={orDash(verdict?.abortDistanceKm, formatDistanceKm)} />
      <KV
        k="min sigma distance"
        v={orDash(
          uncertainty?.status === 'ok' ? uncertainty.value.summary.minSigmaDistance : null,
          (d) => `${formatNumber(d, 1)} σ`,
        )}
      />
      <KV
        k="in shadow"
        v={orDash(
          eclipse?.status === 'ok' ? eclipse.value.summary.time_in_shadow_fraction : null,
          formatPercent,
        )}
      />

      <div className="flex items-center justify-between border-t border-border pt-2">
        <Caps>end state</Caps>
        <div className="flex gap-0.5 text-[9px]">
          <SegControl active={frame === 'ric'} onClick={() => onFrameChange('ric')}>
            RIC
          </SegControl>
          <SegControl active={frame === 'roe'} onClick={() => onFrameChange('roe')}>
            ROE
          </SegControl>
        </div>
      </div>
      <EndState mission={mission} frame={frame} />
    </div>
  );
}

function EndState({ mission, frame }: { mission: WaypointMission | null; frame: HudReadoutFrame }) {
  const last = mission?.legs.at(-1);
  switch (frame) {
    case 'ric':
      return RIC_AXIS_LABELS.map((label, axis) => (
        <KV key={label} k={label} v={orDash(last?.to_position_ric_km[axis], formatDistanceKm)} />
      ));
    case 'roe':
      return QNS_COMPONENTS.map((component) => (
        <KV
          key={component}
          k={QNS_LABELS[component]}
          v={orDash(last?.post_arrival_roe[component], formatRoeComponent)}
        />
      ));
  }
}
