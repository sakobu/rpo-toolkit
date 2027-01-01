import { useEffect, useId, useState } from 'react';
import { create } from 'zustand';

import type { Vec3 } from '@/viewport3d/types';

import type { MarkerInfo } from './markers';

type Hovered = { id: string; positionRicM: Vec3; info: MarkerInfo };

/// Every marker under the pointer. Markers can sit on top of each other, such as
/// a POCA at a waypoint, and then all of them are named.
export const useHovered = create<{ items: readonly Hovered[] }>()(() => ({ items: [] }));

/// Hover handlers for a marker. It leaves the list when it is unmounted.
export function useMarkerHover(info: MarkerInfo | null, positionRicM: Vec3) {
  const id = useId();
  const [hovered, setHovered] = useState(false);
  const [r, i, c] = positionRicM;

  useEffect(() => {
    if (!hovered || info === null) return;
    useHovered.setState(({ items }) => ({
      items: [...items, { id, positionRicM: [r, i, c], info }],
    }));
    return () => useHovered.setState(({ items }) => ({ items: items.filter((m) => m.id !== id) }));
  }, [hovered, id, info, r, i, c]);

  return {
    onPointerOver: () => setHovered(true),
    onPointerOut: () => setHovered(false),
  };
}
