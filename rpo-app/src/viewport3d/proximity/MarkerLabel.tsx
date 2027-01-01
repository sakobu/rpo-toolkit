import { Billboard, Text } from '@react-three/drei';

type Props = {
  text: string;
  color: string;
  side: 'above' | 'right';
  /// Distance from the center of the marker.
  offsetM: number;
  fontSizeM: number;
};

/** A name next to a marker that faces the camera. */
export default function MarkerLabel({ text, color, side, offsetM, fontSizeM }: Props) {
  const above = side === 'above';
  return (
    <Billboard>
      <Text
        position={above ? [0, offsetM, 0] : [offsetM, 0, 0]}
        fontSize={fontSizeM}
        color={color}
        anchorX={above ? 'center' : 'left'}
        anchorY={above ? 'bottom' : 'middle'}
        outlineWidth={fontSizeM * 0.03}
        outlineColor="#000000"
      >
        {text}
      </Text>
    </Billboard>
  );
}
