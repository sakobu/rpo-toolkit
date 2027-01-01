import { match } from '@railway-ts/pipelines/result';

import { useConfig, type VehicleStateSlot } from '@/stores/configuration';

import { parseStateVector } from './VehicleStatePanel/loadStateVector';

export const SAMPLES = [
  { label: 'Far-field sample', deputyFile: 'deputy-far-field.json' },
  { label: 'Proximity sample', deputyFile: 'deputy-proximity.json' },
] as const;

const CHIEF_FILE = 'chief.json';

async function loadSampleState(fileName: string): Promise<VehicleStateSlot> {
  try {
    const response = await fetch(`${import.meta.env.BASE_URL}samples/${fileName}`);
    return match(parseStateVector(await response.text()), {
      ok: (vector): VehicleStateSlot => ({ status: 'loaded', fileName, vector }),
      err: (message): VehicleStateSlot => ({ status: 'error', message }),
    });
  } catch {
    return { status: 'error', message: `Could not load ${fileName}.` };
  }
}

/** Fill both states, as if the two sample files had been dropped in. */
export async function loadSample(deputyFile: string): Promise<void> {
  const [chiefState, deputyState] = await Promise.all([
    loadSampleState(CHIEF_FILE),
    loadSampleState(deputyFile),
  ]);
  useConfig.setState({ chiefState, deputyState });
}
