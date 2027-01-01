import { useEffect, useMemo } from 'react';
import { useNavigate } from 'react-router';
import { useShallow } from 'zustand/react/shallow';

import { match } from '@railway-ts/pipelines/result';
import { useForm } from '@railway-ts/use-form';

import type { LambertConfig, PerchGeometry, TransferResult } from 'rpo-wasm';

import { SidePanel } from '@/chrome/SidePanel';
import { PlanViewSwitch } from '@/features/safety/PlanViewSwitch';
import {
  DIRECTION_LABELS,
  DIRECTION_VALUES,
  LAMBERT_REQUEST_DEFAULTS,
  LAMBERT_TOF_MAX_S,
  LAMBERT_TOF_MIN_S,
  type LambertFormValues,
  lambertRequestSchema,
  PERCH_MODE_LABELS,
  PERCH_MODE_VALUES,
  PERCH_OFFSET_MAX_KM,
  PERCH_OFFSET_MIN_KM,
  QNS_COMPONENTS,
  QNS_LABELS,
  REVOLUTIONS_MAX,
  REVOLUTIONS_MIN,
} from '@/features/transfer/lambertRequest';
import { useConfig } from '@/stores/configuration';
import { readFormDraft, useSaveFormDraft } from '@/stores/formDrafts';
import { selectProximityConfig, selectTransferSubSurface, usePlanner } from '@/stores/planner';
import { STEP_PATHS } from '@/stores/steps';
import { ActionButton } from '@/ui/ActionButton';
import { Callout } from '@/ui/Callout';
import { FieldErrorContext } from '@/ui/FieldErrorContext';
import { FormField } from '@/ui/FormField';
import { Input } from '@/ui/Input';
import { Label } from '@/ui/Label';
import { SegControl } from '@/ui/SegControl';
import { Slider } from '@/ui/Slider';
import { formatDurationShort } from '@/utils/format';
import { computeTransfer } from '@/wasm/transfer';

import { CostCurve } from './CostCurve';
import { useCostSweep } from './useCostSweep';

function buildPerch(values: LambertFormValues): PerchGeometry {
  switch (values.perch_mode) {
    case 'v_bar':
      return { v_bar: { along_track_km: values.perch_offset_km } };
    case 'r_bar':
      return { r_bar: { radial_km: values.perch_offset_km } };
    case 'custom':
      return {
        custom: {
          da: values.perch_da,
          dlambda: values.perch_dlambda,
          dex: values.perch_dex,
          dey: values.perch_dey,
          dix: values.perch_dix,
          diy: values.perch_diy,
        },
      };
  }
}

type ComputedTransfer =
  | { kind: 'idle' }
  | { kind: 'error'; message: string }
  | { kind: 'ok'; transfer: TransferResult; perch: PerchGeometry };

export function TransferPanel() {
  const navigate = useNavigate();
  const { transferSlot, proximityConfigRaw } = usePlanner(
    useShallow((s) => ({
      transferSlot: s.transferSlot,
      proximityConfigRaw: s.proximityConfig,
    })),
  );
  const chiefState = useConfig((s) => s.chiefState);
  const deputyState = useConfig((s) => s.deputyState);

  const schema = useMemo(() => lambertRequestSchema(), []);

  const form = useForm<LambertFormValues>(schema, {
    initialValues: readFormDraft('xfr', LAMBERT_REQUEST_DEFAULTS),
    validationMode: 'live',
  });

  useSaveFormDraft('xfr', form.values);

  const formIsValid = form.isValid;

  const computed = useMemo<ComputedTransfer>(() => {
    if (!formIsValid) return { kind: 'idle' };

    if (chiefState.status !== 'loaded' || deputyState.status !== 'loaded') {
      return { kind: 'error', message: 'Chief and deputy must be loaded' };
    }

    const lambertConfig: LambertConfig = {
      direction: form.values.direction,
      revolutions: form.values.revolutions,
    };

    const perch = buildPerch(form.values);
    const result = computeTransfer({
      chief_eci: chiefState.vector,
      deputy_eci: deputyState.vector,
      perch,
      proximity: selectProximityConfig(proximityConfigRaw),
      lambert_tof_s: form.values.lambert_tof_s,
      lambert_config: lambertConfig,
    });

    return match(result, {
      ok: (transfer): ComputedTransfer => ({ kind: 'ok', transfer, perch }),
      err: (e): ComputedTransfer => ({ kind: 'error', message: e.message }),
    });
  }, [formIsValid, chiefState, deputyState, proximityConfigRaw, form.values]);

  // Built from single fields, so moving the flight time does not redo the sweep.
  const perchKey = formIsValid ? JSON.stringify(buildPerch(form.values)) : null;
  const perch = useMemo(
    () => (perchKey === null ? null : (JSON.parse(perchKey) as PerchGeometry)),
    [perchKey],
  );
  useCostSweep(perch, form.values.direction);

  const lambertError = computed.kind === 'error' ? computed.message : null;

  useEffect(() => {
    if (computed.kind === 'ok') {
      usePlanner.getState().setTransfer(computed.transfer, computed.perch);
    } else {
      usePlanner.getState().clearTransfer();
    }
  }, [computed]);

  const handleAccept = () => {
    if (transferSlot === null) return;
    usePlanner.getState().acceptTransfer();
    void navigate(STEP_PATHS.px);
  };

  const subSurface = usePlanner(selectTransferSubSurface);
  const canAccept = transferSlot !== null && lambertError === null && subSurface === null;
  const acceptDisabledReason =
    subSurface !== null
      ? 'The transfer dips below 200 km. Change the flight time, revolutions or direction.'
      : null;

  return (
    <SidePanel
      title="Design the transfer"
      intro="Fly the deputy from its own orbit to a perch next to the chief."
      footer={
        <ActionButton
          onClick={handleAccept}
          disabled={!canAccept}
          blockedReason={acceptDisabledReason}
        >
          Accept transfer, go to Waypoints
        </ActionButton>
      }
    >
      <FormField label="Perch reference" name="perch_mode" form={form} idPrefix="lambert">
        <div className="flex gap-0.5 text-xs">
          {PERCH_MODE_VALUES.map((v) => (
            <SegControl
              key={v}
              active={form.values.perch_mode === v}
              onClick={() => {
                form.setFieldValue('perch_mode', v);
                form.setFieldTouched('perch_mode');
              }}
            >
              {PERCH_MODE_LABELS[v]}
            </SegControl>
          ))}
        </div>
      </FormField>

      {form.values.perch_mode === 'custom' ? (
        <div className="flex flex-col gap-1.5">
          <div className="flex items-center justify-between">
            <Label>custom roe (δα · dimensionless)</Label>
          </div>
          <div className="grid grid-cols-3 gap-1.5">
            {QNS_COMPONENTS.map((c) => (
              <FormField
                key={c}
                label={QNS_LABELS[c]}
                name={`perch_${c}` as const}
                form={form}
                idPrefix="lambert"
              >
                <Input
                  type="number"
                  step="any"
                  {...form.getFieldProps(`perch_${c}` as const)}
                  id={`lambert-perch_${c}`}
                />
              </FormField>
            ))}
          </div>
        </div>
      ) : (
        <FieldErrorContext value={form.getFieldError('perch_offset_km')}>
          <Slider
            label={`Offset (${form.values.perch_mode === 'v_bar' ? 'along-track' : 'radial'})`}
            readout={`${form.values.perch_offset_km.toFixed(1)} km`}
            min={PERCH_OFFSET_MIN_KM}
            max={PERCH_OFFSET_MAX_KM}
            step={0.1}
            {...form.getSliderProps('perch_offset_km')}
          />
        </FieldErrorContext>
      )}

      <FieldErrorContext value={form.getFieldError('lambert_tof_s')}>
        <Slider
          label="Flight time"
          readout={formatDurationShort(form.values.lambert_tof_s)}
          min={LAMBERT_TOF_MIN_S}
          max={LAMBERT_TOF_MAX_S}
          step={60}
          {...form.getSliderProps('lambert_tof_s')}
        />
      </FieldErrorContext>

      <FormField label="Direction" name="direction" form={form} idPrefix="lambert">
        <div className="flex gap-0.5 text-xs">
          {DIRECTION_VALUES.map((v) => (
            <SegControl
              key={v}
              active={form.values.direction === v}
              onClick={() => {
                form.setFieldValue('direction', v);
                form.setFieldTouched('direction');
              }}
            >
              {DIRECTION_LABELS[v]}
            </SegControl>
          ))}
        </div>
      </FormField>

      <FieldErrorContext value={form.getFieldError('revolutions')}>
        <Slider
          label="Revolutions"
          readout={`${form.values.revolutions} rev`}
          min={REVOLUTIONS_MIN}
          max={REVOLUTIONS_MAX}
          step={1}
          {...form.getSliderProps('revolutions')}
        />
      </FieldErrorContext>

      <CostCurve
        current={
          transferSlot && computed.kind === 'ok'
            ? { tofS: form.values.lambert_tof_s, dvKmS: transferSlot.transfer.lambert_dv_km_s }
            : null
        }
        onPick={({ tofS, revolutions }) => form.setValues({ lambert_tof_s: tofS, revolutions })}
      />

      <PlanViewSwitch />
      {lambertError !== null ? (
        <Callout tone="abort">
          <div className="flex flex-col gap-1">
            <span className="font-semibold">Transfer unavailable</span>
            <span className="text-xs">{lambertError}</span>
          </div>
        </Callout>
      ) : null}
    </SidePanel>
  );
}
