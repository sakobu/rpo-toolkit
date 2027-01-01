import { useShallow } from 'zustand/react/shallow';

import { selectColaConfig, usePlanner } from '@/stores/planner';
import { NumberField } from '@/ui/NumberField';

import { colaBudgetSchema, colaTargetSchema } from './colaSettings';

/** What every COLA of the plan has to achieve. Locked with the plan. */
export function ColaInputs() {
  const config = usePlanner(useShallow(selectColaConfig));
  const setColaSettings = usePlanner((s) => s.setColaSettings);
  const accepted = usePlanner((s) => s.phases.px.state === 'done');
  return (
    <fieldset disabled={accepted} className="grid min-w-0 grid-cols-2 gap-1.5">
      <NumberField
        id="cola-target"
        label="Target POCA (km)"
        aria-label="POCA that a COLA has to reach in km, at least the keep-out sphere"
        value={config.target_distance_km}
        schema={colaTargetSchema}
        onCommit={(target_km) => setColaSettings({ target_km })}
      />
      <NumberField
        id="cola-budget"
        label="Δv budget (m/s)"
        aria-label="Δv that a COLA may add to a leg in m/s"
        value={Number((config.max_dv_km_s * 1e3).toPrecision(6))}
        schema={colaBudgetSchema}
        onCommit={(budget_m_s) => setColaSettings({ budget_m_s })}
      />
    </fieldset>
  );
}
