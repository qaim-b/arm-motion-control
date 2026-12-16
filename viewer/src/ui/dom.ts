// Tiny DOM helpers (no framework).

type Child = Node | string | null | undefined | false;

export function el<K extends keyof HTMLElementTagNameMap>(
  tag: K,
  attrs: Record<string, string | boolean | undefined> = {},
  children: Child[] = [],
): HTMLElementTagNameMap[K] {
  const e = document.createElement(tag);
  for (const [k, v] of Object.entries(attrs)) {
    if (v === undefined || v === false) continue;
    if (k === 'class') e.className = String(v);
    else if (v === true) e.setAttribute(k, '');
    else e.setAttribute(k, v);
  }
  for (const c of children) {
    if (c === null || c === undefined || c === false) continue;
    e.append(c);
  }
  return e;
}

const SVG_NS = 'http://www.w3.org/2000/svg';

/** Inline SVG icon from path data on a 20 x 20 grid. Decorative: hidden from assistive tech. */
export function icon(paths: string[], opts: { filled?: boolean } = {}): SVGSVGElement {
  const svg = document.createElementNS(SVG_NS, 'svg');
  svg.setAttribute('viewBox', '0 0 20 20');
  svg.setAttribute('width', '20');
  svg.setAttribute('height', '20');
  svg.setAttribute('aria-hidden', 'true');
  svg.setAttribute('focusable', 'false');
  svg.classList.add('icon');
  for (const d of paths) {
    const p = document.createElementNS(SVG_NS, 'path');
    p.setAttribute('d', d);
    if (opts.filled) p.setAttribute('fill', 'currentColor');
    else {
      p.setAttribute('fill', 'none');
      p.setAttribute('stroke', 'currentColor');
      p.setAttribute('stroke-width', '1.6');
      p.setAttribute('stroke-linecap', 'round');
      p.setAttribute('stroke-linejoin', 'round');
    }
    svg.append(p);
  }
  return svg;
}

export const ICONS = {
  play: ['M6.5 4.2v11.6a.6.6 0 0 0 .9.5l9-5.8a.6.6 0 0 0 0-1L7.4 3.7a.6.6 0 0 0-.9.5z'],
  pause: ['M5.5 4h3v12h-3z', 'M11.5 4h3v12h-3z'],
  stepBack: ['M5 4.5v11', 'M15.5 5 8 10l7.5 5z'],
  stepFwd: ['M15 4.5v11', 'M4.5 5 12 10l-7.5 5z'],
  loop: ['M4 9V8a3 3 0 0 1 3-3h8', 'M12.5 2.5 15 5l-2.5 2.5', 'M16 11v1a3 3 0 0 1-3 3H5', 'M7.5 17.5 5 15l2.5-2.5'],
  fit: ['M3.5 7.5v-4h4', 'M12.5 3.5h4v4', 'M16.5 12.5v4h-4', 'M7.5 16.5h-4v-4'],
  layers: ['M10 3 2.5 7 10 11l7.5-4z', 'M2.5 10.5 10 14.5l7.5-4', 'M2.5 14 10 18l7.5-4'],
  keyboard: ['M2.5 5.5h15v9h-15z', 'M5.5 8.5h1', 'M9.5 8.5h1', 'M13.5 8.5h1', 'M6.5 11.5h7'],
  info: ['M10 17.5a7.5 7.5 0 1 0 0-15 7.5 7.5 0 0 0 0 15z', 'M10 9v5', 'M10 6.2v.1'],
  live: ['M10 11.5a1.5 1.5 0 1 0 0-3 1.5 1.5 0 0 0 0 3z', 'M6.6 6.6a4.8 4.8 0 0 0 0 6.8', 'M13.4 6.6a4.8 4.8 0 0 1 0 6.8', 'M4 4a8.5 8.5 0 0 0 0 12', 'M16 4a8.5 8.5 0 0 1 0 12'],
  close: ['M5 5l10 10', 'M15 5 5 15'],
} as const;
