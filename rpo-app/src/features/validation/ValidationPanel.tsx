import { useNavigate } from 'react-router';

import { useForm } from '@railway-ts/use-form';

import { SidePanel } from '@/chrome/SidePanel';
import { buildValidateMsg } from '@/features/runs/requests';
import { RunStatus } from '@/features/runs/RunStatus';
import { StartOffsetWarning } from '@/features/runs/StartOffsetWarning';
import { useRunReadiness } from '@/features/runs/useRunReadiness';
import { readFormDraft, useSaveFormDraft } from '@/stores/formDrafts';
import { trackRun, useRuns } from '@/stores/runs';
import { STEP_PATHS } from '@/stores/steps';
import { ActionButton } from '@/ui/ActionButton';
import { FormField } from '@/ui/FormField';
import { Input } from '@/ui/Input';
import { send } from '@/ws/client';
import { nextRequestId } from '@/ws/wsProtocol';

import {
  SAMPLES_PER_LEG_MAX,
  SAMPLES_PER_LEG_MIN,
  VALIDATION_REQUEST_DEFAULTS,
  type ValidationFormValues,
  validationRequestSchema,
} from './validationRequest';

const FORM_ID = 'validation-form';

export function ValidationPanel() {
  const navigate = useNavigate();
  const run = useRuns((s) => s.val);
  const readiness = useRunReadiness('val');
  const running = run.status === 'running';

  const form = useForm<ValidationFormValues>(validationRequestSchema, {
    initialValues: readFormDraft('val', VALIDATION_REQUEST_DEFAULTS),
    validationMode: 'live',
    onSubmit: (values) => {
      if (readiness.status !== 'ready') return;
      const requestId = nextRequestId();
      const msg = buildValidateMsg(requestId, readiness.inputs, values);
      void trackRun('val', requestId, (onProgress) => send(msg, { onProgress }));
    },
  });

  useSaveFormDraft('val', form.values);

  return (
    <SidePanel
      title="Validate the plan"
      intro="Propagate the plan in full physics on the server and compare."
      footer={
        <>
          <ActionButton
            form={FORM_ID}
            tone={run.status === 'done' ? 'secondary' : 'primary'}
            disabled={running || !form.isValid}
            blockedReason={!running && readiness.status === 'blocked' ? readiness.reason : null}
          >
            {run.status === 'done' ? 'Validate again' : 'Run validation'}
          </ActionButton>
          {run.status === 'done' ? (
            <ActionButton onClick={() => void navigate(STEP_PATHS.mc)}>
              Go to Monte Carlo
            </ActionButton>
          ) : null}
        </>
      }
    >
      <StartOffsetWarning />
      <form
        id={FORM_ID}
        onSubmit={(e) => void form.handleSubmit(e)}
        className="flex flex-col gap-2"
      >
        <FormField label="Samples / leg" name="samples_per_leg" form={form} idPrefix="val">
          <Input
            type="number"
            min={SAMPLES_PER_LEG_MIN}
            max={SAMPLES_PER_LEG_MAX}
            step={1}
            disabled={running}
            {...form.getFieldProps('samples_per_leg')}
            id="val-samples_per_leg"
          />
        </FormField>
      </form>
      <RunStatus runKey="val" run={run} />
    </SidePanel>
  );
}
