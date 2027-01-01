import { useState } from 'react';

import type { WaypointMission } from 'rpo-wasm';

import { AnalysisSection } from '@/features/analysis/AnalysisSection';
import { QNS_COMPONENTS, QNS_LABELS } from '@/features/transfer/lambertRequest';
import { KV } from '@/ui/KV';
import { SegControl } from '@/ui/SegControl';
import { formatDistanceKm, formatRoeComponent } from '@/utils/format';
import { vectorMag } from '@/utils/math';

import { RIC_AXIS_LABELS } from './waypoint';

const FRAMES = ['ric', 'roe'] as const;
type Frame = (typeof FRAMES)[number];

/** Where the last leg leaves the deputy. */
export function EndStateSection({ mission }: { mission: WaypointMission }) {
  const [frame, setFrame] = useState<Frame>('ric');
  const last = mission.legs.at(-1);
  if (last === undefined) return null;
  return (
    <AnalysisSection
      title="End state"
      headline={`${formatDistanceKm(vectorMag(last.to_position_ric_km))} range`}
    >
      <div className="flex gap-0.5 text-xs">
        {FRAMES.map((f) => (
          <SegControl key={f} active={f === frame} onClick={() => setFrame(f)}>
            {f.toUpperCase()}
          </SegControl>
        ))}
      </div>
      {frame === 'ric'
        ? RIC_AXIS_LABELS.map((label, axis) => (
            <KV key={label} k={label} v={formatDistanceKm(last.to_position_ric_km[axis])} />
          ))
        : QNS_COMPONENTS.map((c) => (
            <KV key={c} k={QNS_LABELS[c]} v={formatRoeComponent(last.post_arrival_roe[c])} />
          ))}
    </AnalysisSection>
  );
}
