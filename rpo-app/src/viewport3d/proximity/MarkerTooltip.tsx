import { Html } from '@react-three/drei';

import { ricToPosition } from './coordinates';
import { useHovered } from './hover';

/** Names every marker under the pointer, next to the first of them. */
export default function MarkerTooltip() {
  const items = useHovered((s) => s.items);
  if (items.length === 0) return null;
  return (
    <Html
      position={ricToPosition(items[0].positionRicM)}
      zIndexRange={[40, 30]}
      style={{ pointerEvents: 'none' }}
    >
      <div
        role="tooltip"
        className="ml-4 flex w-max flex-col gap-1.5 rounded-md border border-border-strong bg-overlay px-2.5 py-1.5 text-xs shadow-raised"
      >
        {items.map(({ id, info }) => (
          <div key={id} className="flex flex-col">
            <span className="font-semibold text-text">{info.title}</span>
            {info.lines.map((line) => (
              <span key={line} className="font-mono text-text-muted">
                {line}
              </span>
            ))}
          </div>
        ))}
      </div>
    </Html>
  );
}
