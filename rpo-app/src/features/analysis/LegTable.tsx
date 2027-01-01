type LegTableProps = {
  columns: readonly string[];
  rows: readonly { key: string; cells: readonly string[]; color?: string }[];
};

export function LegTable({ columns, rows }: LegTableProps) {
  return (
    <table className="w-full font-mono text-[10px]">
      <thead>
        <tr className="text-text-dim">
          {columns.map((column, i) => (
            <th
              key={column}
              className={`pb-1 font-normal whitespace-nowrap ${i === 0 ? 'text-left' : 'text-right'}`}
            >
              {column}
            </th>
          ))}
        </tr>
      </thead>
      <tbody>
        {rows.map(({ key, cells, color = 'text-text' }) => (
          <tr key={key} className={color}>
            {cells.map((cell, i) => (
              <td
                key={columns[i]}
                className={`whitespace-nowrap ${i === 0 ? 'text-left' : 'pl-2 text-right'}`}
              >
                {cell}
              </td>
            ))}
          </tr>
        ))}
      </tbody>
    </table>
  );
}
