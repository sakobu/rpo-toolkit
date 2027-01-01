import type { HTMLAttributes } from 'react';

type LabelProps = HTMLAttributes<HTMLSpanElement> & {
  color?: string;
};

export function Label({
  color = 'text-text-muted',
  className = '',
  children,
  ...rest
}: LabelProps) {
  return (
    <span className={`text-xs ${color} ${className}`} {...rest}>
      {children}
    </span>
  );
}
