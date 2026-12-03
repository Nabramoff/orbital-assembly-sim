/**
 * The ALIGN scope: how the tool lines up with the pin it's going for, or the held panel with its
 * bay, drawn so both errors steer the same way. The dot is where the target is, across the line of
 * approach; the diamond is which way its axis points. Steer toward each until both sit in the middle.
 * A tick on the rim shows roll, when roll matters; the bar on the right shows how far there is to go.
 */

export interface AlignCheck {
  label: string;
  value: string;
  ok: boolean;
}

export interface AlignReading {
  /** What's being lined up: "PANEL 2 PIN", "BAY 2". */
  title: string;
  /** Where the target sits across the line of approach, in the scope's right and up (m). */
  lateral: readonly [number, number];
  /** Which way to turn to line up the axes, as a rotation's right and up parts (rad). */
  tilt: readonly [number, number];
  /**
   * Roll about the line of approach (rad, clockwise on screen): the tick on the rim is where the
   * part's up points, the mark at the top where it should. Null when roll doesn't matter.
   */
  roll: number | null;
  /** Distance still to go along the line of approach (m), and where the envelope starts. */
  range: number;
  rangeLimit: number;
  checks: readonly AlignCheck[];
  ready: boolean;
  /** The latch has it and is drawing it in. */
  latching: boolean;
}

const NS = 'http://www.w3.org/2000/svg';
const R = 0.86;
/** Display radius for an error, so a centimetre and half a metre both show: about linear near the middle. */
const squash = (x: number, scale: number) => R * (1 - Math.exp(-Math.abs(x) / scale));

function svg<K extends keyof SVGElementTagNameMap>(tag: K, attrs: Record<string, string | number>): SVGElementTagNameMap[K] {
  const node = document.createElementNS(NS, tag);
  for (const [k, v] of Object.entries(attrs)) node.setAttribute(k, String(v));
  return node;
}

export class AlignScope {
  private readonly title: HTMLElement;
  private readonly badge: HTMLElement;
  private readonly dot: SVGCircleElement;
  private readonly diamond: SVGRectElement;
  private readonly roll: SVGLineElement;
  private readonly rollMark: SVGPathElement;
  private readonly rangeFill: SVGRectElement;
  private readonly rangeText: SVGTextElement;
  private readonly checks: HTMLElement;
  private readonly checkNodes: HTMLElement[] = [];

  constructor(private readonly node: HTMLElement) {
    const head = document.createElement('div');
    head.className = 'panel-head';
    this.title = document.createElement('span');
    this.title.className = 'panel-title';
    this.badge = document.createElement('span');
    this.badge.className = 'badge';
    head.append(this.title, this.badge);

    const plot = svg('svg', { viewBox: '-1 -1 2.5 2', class: 'scope' });
    plot.append(
      svg('circle', { cx: 0, cy: 0, r: R, class: 'scope-ring' }),
      svg('circle', { cx: 0, cy: 0, r: squash(0.04, 0.1), class: 'scope-zone' }),
      svg('line', { x1: -R, y1: 0, x2: R, y2: 0, class: 'scope-cross' }),
      svg('line', { x1: 0, y1: -R, x2: 0, y2: R, class: 'scope-cross' }),
    );
    this.rollMark = svg('path', { d: `M -0.06 ${-R - 0.1} L 0.06 ${-R - 0.1} L 0 ${-R + 0.02} Z`, class: 'scope-rollmark' });
    this.roll = svg('line', { x1: 0, y1: -R + 0.02, x2: 0, y2: -R + 0.16, class: 'scope-roll' });
    this.diamond = svg('rect', { x: -0.07, y: -0.07, width: 0.14, height: 0.14, class: 'scope-diamond' });
    this.dot = svg('circle', { cx: 0, cy: 0, r: 0.075, class: 'scope-dot' });
    // The range bar, to the right of the plot: full height is 30 cm, the envelope marked.
    const bar = svg('g', { transform: 'translate(1.12 0)' });
    bar.append(svg('rect', { x: 0, y: -R, width: 0.16, height: 2 * R, class: 'scope-track' }));
    this.rangeFill = svg('rect', { x: 0, y: R, width: 0.16, height: 0, class: 'scope-fill' });
    this.rangeText = svg('text', { x: 0.08, y: R + 0.12, class: 'scope-text' });
    bar.append(this.rangeFill, this.rangeText);
    plot.append(this.rollMark, this.roll, this.diamond, this.dot, bar);

    const legend = document.createElement('div');
    legend.className = 'scope-legend';
    legend.innerHTML = '<span class="dot">●</span> position <span class="diamond">◆</span> angle · both to the middle';
    this.checks = document.createElement('div');
    this.checks.className = 'scope-checks';
    node.append(head, plot, legend, this.checks);
  }

  update(r: AlignReading | null): void {
    this.node.hidden = r === null;
    if (!r) return;
    if (this.title.textContent !== `ALIGN · ${r.title}`) this.title.textContent = `ALIGN · ${r.title}`;
    const [badge, tone] = r.latching ? ['LATCHING', 'good'] : r.ready ? ['READY', 'good'] : ['', 'normal'];
    if (this.badge.textContent !== badge) this.badge.textContent = badge;
    this.badge.dataset.tone = tone;

    const place = (v: readonly [number, number], scale: number): [number, number] => {
      const n = Math.hypot(v[0], v[1]);
      if (n < 1e-9) return [0, 0];
      const d = squash(n, scale) / n;
      return [v[0] * d, -v[1] * d]; // SVG y points down
    };
    const [dx, dy] = place(r.lateral, 0.1);
    this.dot.setAttribute('cx', dx.toFixed(3));
    this.dot.setAttribute('cy', dy.toFixed(3));
    const [tx, ty] = place(r.tilt, 0.25);
    this.diamond.setAttribute('transform', `translate(${tx.toFixed(3)} ${ty.toFixed(3)}) rotate(45)`);
    this.roll.style.display = this.rollMark.style.display = r.roll === null ? 'none' : '';
    if (r.roll !== null) this.roll.setAttribute('transform', `rotate(${((r.roll * 180) / Math.PI).toFixed(1)})`);
    const level = Math.min(1, Math.max(0, r.range / 0.3));
    this.rangeFill.setAttribute('y', (R - 2 * R * level).toFixed(3));
    this.rangeFill.setAttribute('height', (2 * R * level).toFixed(3));
    this.rangeFill.dataset.tone = r.range <= r.rangeLimit ? 'good' : 'normal';
    this.rangeText.textContent = `${Math.round(r.range * 100)} cm`;
    this.node.dataset.ready = String(r.ready || r.latching);

    r.checks.forEach((c, i) => {
      let item = this.checkNodes[i];
      if (!item) {
        item = document.createElement('span');
        this.checkNodes.push(item);
        this.checks.append(item);
      }
      const text = `${c.ok ? '✓' : '·'} ${c.label} ${c.value}`;
      if (item.textContent !== text) item.textContent = text;
      item.dataset.tone = c.ok ? 'good' : 'warn';
    });
  }
}
