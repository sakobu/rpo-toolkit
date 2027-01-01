import { Billboard, Text } from '@react-three/drei';

import type { SpacecraftLabelProps } from '../types';

const DEFAULT_FONT_SIZE = 5;

export function SpacecraftLabel({
  label,
  color = '#ffffff',
  offsetY,
  fontSize = DEFAULT_FONT_SIZE,
}: SpacecraftLabelProps) {
  return (
    // Offset inside the billboard, so the label stays below the spacecraft on
    // screen whichever way the scene is turned.
    <Billboard>
      <Text
        position={[0, offsetY, 0]}
        fontSize={fontSize}
        color={color}
        anchorX="center"
        anchorY="top"
        outlineWidth={fontSize * 0.03}
        outlineColor="#000000"
      >
        {label}
      </Text>
    </Billboard>
  );
}
