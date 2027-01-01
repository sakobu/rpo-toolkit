import { useEffect } from 'react';
import { create } from 'zustand';

import type { MonteCarloFormValues } from '@/features/monte-carlo/monteCarloRequest';
import type { LambertFormValues } from '@/features/transfer/lambertRequest';
import type { ValidationFormValues } from '@/features/validation/validationRequest';

type FormDrafts = {
  xfr: LambertFormValues | null;
  val: ValidationFormValues | null;
  mc: MonteCarloFormValues | null;
};

/// Last values of each step's form, so that they survive leaving the step.
export const useFormDrafts = create<FormDrafts>()(() => ({ xfr: null, val: null, mc: null }));

/** Values to open a form with: the last ones entered, or the defaults. */
export function readFormDraft<K extends keyof FormDrafts>(
  key: K,
  defaults: NonNullable<FormDrafts[K]>,
): NonNullable<FormDrafts[K]> {
  return useFormDrafts.getState()[key] ?? defaults;
}

/** Remembers a form's values as they change. */
export function useSaveFormDraft<K extends keyof FormDrafts>(key: K, values: FormDrafts[K]): void {
  useEffect(() => {
    useFormDrafts.setState({ [key]: values });
  }, [key, values]);
}
