import { Check, TriangleAlert, X } from 'lucide-react';

import type { Level } from '@/domain/verdict';

import { LEVEL_TEXT } from './levelText';

const ICONS = { pass: Check, warn: TriangleAlert, fail: X } as const;
const NAMES: Record<Level, string> = { pass: 'OK', warn: 'Warning', fail: 'Failed' };

export function LevelIcon({ level, size = 14 }: { level: Level; size?: number }) {
  const Icon = ICONS[level];
  return (
    <Icon
      size={size}
      strokeWidth={2.25}
      aria-label={NAMES[level]}
      className={`shrink-0 ${LEVEL_TEXT[level]}`}
    />
  );
}
