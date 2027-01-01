import { useMemo } from 'react';
import { useShallow } from 'zustand/react/shallow';

import { usePlanner } from '@/stores/planner';
import { Caps } from '@/ui/Caps';
import { NumberField } from '@/ui/NumberField';
import { SegControl } from '@/ui/SegControl';
import { Select } from '@/ui/Select';

import {
  ALIGNMENT_LABELS,
  ALIGNMENT_VALUES,
  DEFAULT_ALIGNMENT,
  keepOutSchema,
  passiveSeparationSchema,
  SAFETY_LIMIT_MAX_KM,
} from './missionSafety';
import { useAchievableCap } from './useAchievableCap';

/**
 * The mission's two safety limits, and whether the formation is designed to
 * meet the passive one or only checked against it.
 */
export function MissionSafetyCard() {
  const { limits, requirements, setSafetyConfig, setFormationAlignment } = usePlanner(
    useShallow((s) => ({
      limits: s.safetyConfig,
      requirements: s.safetyRequirements,
      setSafetyConfig: s.setSafetyConfig,
      setFormationAlignment: s.setFormationAlignment,
    })),
  );
  const capKm = Math.min(useAchievableCap() ?? SAFETY_LIMIT_MAX_KM, SAFETY_LIMIT_MAX_KM);
  const separationSchema = useMemo(() => passiveSeparationSchema(capKm), [capKm]);
  const designing = requirements !== null;

  return (
    <section
      aria-label="mission safety"
      className="mt-1.5 flex flex-col gap-1 rounded-xs border border-border bg-surface-2 px-2 py-1.5"
    >
      <div className="flex items-center justify-between">
        <Caps>mission safety</Caps>
        <Caps className="w-16 px-2">km</Caps>
      </div>
      <NumberField
        id="safety-keep-out"
        label="keep-out"
        layout="inline"
        aria-label="keep-out distance in km"
        value={limits.min_distance_3d_km}
        schema={keepOutSchema}
        onCommit={(min_distance_3d_km) => setSafetyConfig({ min_distance_3d_km })}
      />
      <NumberField
        id="safety-passive-separation"
        label="passive separation"
        layout="inline"
        aria-label="passive separation in km"
        value={limits.min_ei_separation_km}
        schema={separationSchema}
        onCommit={(min_ei_separation_km) => setSafetyConfig({ min_ei_separation_km })}
      />
      {limits.min_ei_separation_km > capKm ? (
        <span className="font-mono text-[10px] text-signal-hold">
          {`passive separation is above the ${capKm.toFixed(1)} km this orbit supports.`}
        </span>
      ) : null}
      <div className="flex items-center justify-between">
        <Caps>formation design</Caps>
        <div className="flex gap-0.5 text-[9px]">
          <SegControl active={!designing} onClick={() => setFormationAlignment(null)}>
            Off
          </SegControl>
          <SegControl
            active={designing}
            onClick={() => {
              if (!designing) setFormationAlignment(DEFAULT_ALIGNMENT);
            }}
          >
            On
          </SegControl>
        </div>
      </div>
      {requirements !== null ? (
        <div className="flex items-center justify-between">
          <label htmlFor="safety-alignment">
            <Caps>alignment</Caps>
          </label>
          <Select
            id="safety-alignment"
            value={requirements.alignment}
            onChange={(e) => {
              const alignment = ALIGNMENT_VALUES.find((v) => v === e.target.value);
              if (alignment) setFormationAlignment(alignment);
            }}
          >
            {ALIGNMENT_VALUES.map((alignment) => (
              <option key={alignment} value={alignment}>
                {ALIGNMENT_LABELS[alignment]}
              </option>
            ))}
          </Select>
        </div>
      ) : null}
      <span className="font-mono text-[10px] leading-relaxed text-text-dim">
        {designing
          ? 'keep-out blocks the plan. passive separation warns, and shapes the enriched perch and safe arrivals.'
          : 'keep-out blocks the plan. passive separation only warns.'}
      </span>
    </section>
  );
}
