import {SelectList, truncateToWidth, visibleWidth, wrapTextWithAnsi} from '@earendil-works/pi-tui';
import {muted, selectTheme} from './view.mjs';

export function selection(items, height, {selected, explicit = false, showDetail = false} = {}) {
  let compact = false;
  const rows = items.map((item, index) => ({...item, label: `${index + 1}. ${item.label}`,
    get description() { return compact ? '' : item.description; }}));
  const column = showDetail ? rows.reduce((n, row) => Math.max(n, visibleWidth(row.label) + 2), 0) : 0;
  const menu = new SelectList(rows, height, selectTheme, {
    ...(showDetail ? {maxPrimaryColumnWidth: column} : {}),
    truncatePrimary: ({text, maxWidth}) => truncateToWidth(text, maxWidth, '…'),
  });
  if (showDetail) {
    // Pi omits descriptions on small screens. Keep its selection and hit
    // testing, and show the focused description below the list instead.
    const render = menu.render.bind(menu);
    const longest = rows.reduce((n, row) => Math.max(n, visibleWidth(row.description || '')), 0);
    menu.render = width => {
      compact = width <= 40 || width < column + 4 + Math.max(11, longest);
      if (!compact) return render(width);
      const lines = render(width);
      compact = false;
      const active = menu.getSelectedItem();
      if (active) {
        const label = visibleWidth(active.label) > width - 4 ? active.label : '';
        const detail = [label, active.description].filter(Boolean).join(' · ');
        if (detail) lines.push(...wrapTextWithAnsi(muted(detail), width));
      }
      return lines;
    };
  }
  const at = items.findIndex(item => item.value === selected);
  if (at >= 0) menu.setSelectedIndex(at);
  const handle = menu.handleInput.bind(menu);
  let digits = '';
  menu.handleInput = data => {
    // In a long list, 1 could also be the beginning of 10. Confirm with Enter.
    if (rows.length > 9 && /^\d+$/.test(data)) {
      const row = Number(digits + data);
      digits = row > 0 && row <= rows.length ? String(row) : '';
      if (digits) menu.setSelectedIndex(row - 1);
      return;
    }
    digits = '';
    const index = /^[1-9]$/.test(data) ? Number(data) - 1 : -1;
    if (index >= 0 && index < rows.length) {
      menu.setSelectedIndex(index);
      if (!explicit) menu.onSelect?.(rows[index]);
    } else handle(data);
  };
  return menu;
}
