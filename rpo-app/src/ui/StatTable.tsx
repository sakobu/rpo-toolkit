type Props = {
  caption: string;
  columns: readonly string[];
  rows: readonly { label: string; cells: readonly string[] }[];
};

export function StatTable({ caption, columns, rows }: Props) {
  return (
    <table className="w-full border-collapse font-mono text-[10px] tabular-nums">
      <caption className="pb-1 text-left tracking-wider text-text-dim uppercase">{caption}</caption>
      <thead>
        <tr className="border-b border-border text-text-dim">
          <th scope="col" className="py-0.5 text-left font-normal">
            <span className="sr-only">row</span>
          </th>
          {columns.map((column) => (
            <th key={column} scope="col" className="py-0.5 pl-2 text-right font-normal">
              {column}
            </th>
          ))}
        </tr>
      </thead>
      <tbody>
        {rows.map(({ label, cells }) => (
          <tr key={label} className="border-b border-border/50">
            <th
              scope="row"
              className="py-0.5 text-left font-normal whitespace-nowrap text-text-muted"
            >
              {label}
            </th>
            {cells.map((cell, i) => (
              <td key={columns[i]} className="py-0.5 pl-2 text-right whitespace-nowrap text-text">
                {cell}
              </td>
            ))}
          </tr>
        ))}
      </tbody>
    </table>
  );
}
