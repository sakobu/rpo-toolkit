import { useMemo } from 'react';
import { useShallow } from 'zustand/react/shallow';

import { useDragEstimate } from '@/stores/dragEstimate';
import { usePlanner } from '@/stores/planner';
import { Label } from '@/ui/Label';
import { NumberField } from '@/ui/NumberField';
import { SegControl } from '@/ui/SegControl';
import { Select } from '@/ui/Select';

import {
  ALIGNMENT_LABELS,
  ALIGNMENT_VALUES,
  DEFAULT_ALIGNMENT,
  holdHoursSchema,
  keepOutSchema,
  passiveSeparationSchema,
  SAFETY_LIMIT_MAX_KM,
} from './missionSafety';
import { useAchievableCap } from './useAchievableCap';

const SECONDS_PER_HOUR = 3600;

/**
 * The mission's two safety limits, and whether the formation is designed to
 * meet the passive one or only checked against it.
 */
export function MissionSafetyCard() {
  const {
    limits,
    requirements,
    holdS,
    propagatorModel,
    setSafetyConfig,
    setFormationAlignment,
    setFormationHold,
  } = usePlanner(
    useShallow((s) => ({
      limits: s.safetyConfig,
      requirements: s.safetyRequirements,
      holdS: s.formationHoldS,
      propagatorModel: s.propagatorModel,
      setSafetyConfig: s.setSafetyConfig,
      setFormationAlignment: s.setFormationAlignment,
      setFormationHold: s.setFormationHold,
    })),
  );
  const capKm = Math.min(useAchievableCap() ?? SAFETY_LIMIT_MAX_KM, SAFETY_LIMIT_MAX_KM);
  const separationSchema = useMemo(() => passiveSeparationSchema(capKm), [capKm]);
  const designing = requirements !== null;
  const hasDragEstimate = useDragEstimate((s) => s.estimate.status === 'ready');

  return (
    <section
      aria-label="Mission safety"
      className="flex flex-col gap-1 rounded-xs border border-border bg-surface-2 px-2 py-1.5"
    >
      <div className="flex items-center justify-between">
        <Label>Mission safety</Label>
        <Label className="w-16 px-2">km</Label>
      </div>
      <NumberField
        id="safety-keep-out"
        label="Keep-out sphere"
        layout="inline"
        aria-label="Keep-out sphere radius in km"
        value={limits.min_distance_3d_km}
        schema={keepOutSchema}
        onCommit={(min_distance_3d_km) => setSafetyConfig({ min_distance_3d_km })}
      />
      <NumberField
        id="safety-passive-separation"
        label="Passive separation"
        layout="inline"
        aria-label="Passive separation in km"
        value={limits.min_ei_separation_km}
        schema={separationSchema}
        onCommit={(min_ei_separation_km) => setSafetyConfig({ min_ei_separation_km })}
      />
      {limits.min_ei_separation_km > capKm ? (
        <span className="text-xs text-signal-hold">
          {`Passive separation is above the ${capKm.toFixed(1)} km this orbit supports.`}
        </span>
      ) : null}
      <div className="flex items-center justify-between">
        <Label>Formation design</Label>
        <div className="flex gap-0.5 text-xs">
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
        <NumberField
          id="safety-hold"
          label="Hold without burns (h)"
          layout="inline"
          aria-label="Time to hold the separation without burns in hours"
          value={holdS / SECONDS_PER_HOUR}
          schema={holdHoursSchema}
          onCommit={(hours) => setFormationHold(hours * SECONDS_PER_HOUR)}
        />
      ) : null}
      {requirements !== null ? (
        <div className="flex items-center justify-between">
          <label htmlFor="safety-alignment">
            <Label>Alignment</Label>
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
      {designing && hasDragEstimate && propagatorModel === 'j2' ? (
        <span className="text-xs leading-relaxed text-signal-hold">
          Designed without drag. Switch the dynamics to J2 + drag to include it.
        </span>
      ) : null}
      <span className="text-xs leading-relaxed text-text-dim">
        {designing
          ? 'The keep-out sphere blocks the plan. Passive separation warns, and shapes the enriched perch and safe arrivals.'
          : 'The keep-out sphere blocks the plan. Passive separation only warns.'}
      </span>
    </section>
  );
}
