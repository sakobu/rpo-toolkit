import type { Level } from '@/domain/verdict';

export const LEVEL_TEXT: Record<Level, string> = {
  pass: 'text-signal-go',
  warn: 'text-signal-hold',
  fail: 'text-signal-abort',
};
