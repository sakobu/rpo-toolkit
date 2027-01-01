/// Matches a symbol such as δa or δr/r. Split keeps captured matches, so symbols
/// land on the odd indexes.
const DELTA_SYMBOL = /(δ\S*)/;

/** Keep δ symbols in lowercase inside an uppercase label. δa and Δa differ. */
export function Notation({ children }: { children: string }) {
  return children.split(DELTA_SYMBOL).map((part, i) =>
    i % 2 === 1 ? (
      <span key={i} className="normal-case">
        {part}
      </span>
    ) : (
      part
    ),
  );
}
