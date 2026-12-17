import type { LimitKey, Scope } from '../sim/lineUp';
import type { SteerFrame } from '../control/steering';
import type { MatchState } from '../control/matchRotation';
import { CONTACT_ALONG, cm, type Cue } from '../tutor/guidance';
import { keyLine } from './coach';
import type { Tone } from './panels';

/**
 * The precision approach instrument, beside the tool camera: what's being lined up (a pin, or a
 * bay while carrying a panel) as a scope with a fixed crosshair, a diamond for where the target sits
 * off the line, and a dashed ring for the range limit at zero depth; a strip for how far ahead it is
 * and where the arm would stop if let go now; the limits with their values; the closing rate;
 * and the next step. It reads the frame's line-up reading, the same one the coach reads.
 */

/** The scope's rim is this far off the line (m). */
export const SCOPE_RANGE = 0.08;
/** The depth strip shows this much (m), on a square-root scale so the last few centimetres get room. */
export const DEPTH_RANGE = 0.3;
/** Opens within this of the target (m) and folds away beyond `close`, unless toggled by hand. */
export const FOLD = { open: 0.35, close: 0.45 };

export interface InstrumentRow {
  key: LimitKey;
  label: string;
  value: string;
  /** "≤ 2 cm". */
  limit: string;
  ok: boolean;
}

/** A point on the scope, −1..1 each way (right, up); past the rim it's put on the rim, and `edge` says so. */
export interface ScopePoint {
  x: number;
  y: number;
  edge: boolean;
}

export interface InstrumentView {
  title: string;
  /** For a phone's small inset: "Handle 1", "Bay 1". */
  short: string;
  range: string;
  frame: SteerFrame;
  /** The target. `behind`: it's behind the reference point (the tool went past it). */
  mark: ScopePoint & { behind: boolean };
  /** The range limit at zero depth, as a ring on the scope, and its label. */
  ring: number;
  ringLabel: string;
  /** The turn about the way in still needed (°): drawn as a bar through the diamond, as the bar (or the panel) lies, and labelled. */
  roll: number;
  rollLabel: string;
  /** If it keeps moving as it is, where the target will be when level with it: distinct from the stop. */
  aim: ScopePoint | null;
  rows: InstrumentRow[];
  ready: boolean;
  /** The grab or the latch has it (drawing in, or seating): the limits and the stop point no longer apply. */
  engaged: boolean;
  closing: { text: string; tone: Tone };
  /** The strip (m): how far ahead the target is, the zone a grab or latch takes in, how near a handle may come, and where it would stop. */
  depth: { along: number; zone: number; contact: number; stop: number | null };
  stop: { text: string; tone: Tone };
  next: { press: string; text: string; tone: Tone } | null;
  /** Match Rotation's state, where the mission has it: Manual, Acquiring, Tracking, At limit. */
  match: { text: string; tone: Tone } | null;
}

/** Match Rotation's states, as the instrument names them. Tracking is never permission to grab: only the checks are. */
export const MATCH_NAMES: Record<MatchState, { text: string; tone: Tone }> = {
  off: { text: 'Manual', tone: 'muted' },
  acquiring: { text: 'Acquiring', tone: 'warn' },
  tracking: { text: 'Tracking', tone: 'good' },
  limit: { text: 'At limit', tone: 'alarm' },
};

const LABELS: Record<LimitKey, string> = { range: 'Range', angle: 'Angle', roll: 'Roll', speed: 'Speed', spin: 'Spin' };

function onScope(right: number, up: number): ScopePoint {
  const x = right / SCOPE_RANGE;
  const y = up / SCOPE_RANGE;
  const r = Math.hypot(x, y);
  return r > 1 ? { x: x / r, y: y / r, edge: true } : { x, y, edge: false };
}

const cmps = (v: number) => `${(Math.abs(v) * 100).toFixed(1)} cm/s`;
/** A range: to a millimetre under 10 cm, where it's measured against a limit of a few. */
export const rangeText = (m: number) => {
  const x = Math.abs(m) * 100;
  return x < 10 ? `${x.toFixed(1)} cm` : `${Math.round(x)} cm`;
};
/** An angle against its limit: whole degrees, unless that would round onto or across the limit. */
const angleText = (deg: number, limit: number) => (Math.abs(deg - limit) < 1 ? `${deg.toFixed(1)}°` : `${Math.round(deg)}°`);

/**
 * What the instrument shows for a line-up reading. `next` is the coach's next step (worked out
 * whether or not the coach card is up). Pure, so it can be tested without a page.
 */
export function instrumentView(scope: Scope, title: string, frame: SteerFrame, next: Cue | null, short = title, match: MatchState | null = null): InstrumentView {
  const pin = scope.kind === 'pin';
  const rows: InstrumentRow[] = scope.checks.map((c) => {
    const degrees = c.key === 'angle' || c.key === 'roll';
    const value = c.key === 'range' ? rangeText(c.value) : degrees ? angleText(c.value, c.limit) : c.key === 'speed' ? cmps(c.value) : `${c.value.toFixed(1)}°/s`;
    const limit = c.key === 'range' ? `≤ ${c.limit * 100} cm` : degrees ? `≤ ${c.limit}°` : c.key === 'speed' ? `≤ ${c.limit * 100}` : `≤ ${c.limit}`;
    return { key: c.key, label: LABELS[c.key], value, limit, ok: c.ok };
  });
  const roll = scope.rollDeg;

  // Under a millimetre and a half a second either way (about what a drifting panel's pin does), the gap is holding.
  const c = scope.closing;
  const closing =
    Math.abs(c) < 0.0015
      ? { text: 'Holding the gap', tone: 'muted' as Tone }
      : c > 0
        ? { text: `Closing ${cmps(c)}`, tone: (c > scope.limits.speed && !scope.engaged ? 'warn' : 'normal') as Tone }
        : { text: `Opening ${cmps(c)}`, tone: 'normal' as Tone };

  // If every key is let go now. Advisory: off when the arm isn't keeping up with its reference.
  const st = scope.stop;
  const restLateral = Math.hypot(st.rel[0], st.rel[1]);
  const restDistance = Math.hypot(st.rel[0], st.rel[1], st.rel[2]);
  let stop: InstrumentView['stop'];
  if (scope.engaged) stop = { text: pin ? 'drawing the handle in' : 'the latch is seating it', tone: 'good' };
  else if (!st.available) stop = { text: 'no stop estimate', tone: 'muted' };
  else if (st.travel < 0.002) stop = { text: 'stopped', tone: 'muted' };
  else if (pin ? st.rel[2] < CONTACT_ALONG && restLateral < 0.09 : st.rel[2] < 0.01 && restLateral < 0.3) stop = { text: "can't stop in time", tone: 'alarm' };
  else if (restDistance <= scope.limits.distance) stop = { text: 'stops in reach', tone: 'good' };
  else stop = { text: `stops in ${cm(st.travel)}`, tone: 'normal' };

  return {
    title,
    short,
    range: rangeText(scope.distance),
    frame,
    mark: { ...onScope(scope.rel[0], scope.rel[1]), behind: scope.along < 0 },
    ring: scope.limits.distance / SCOPE_RANGE,
    ringLabel: `${Math.round(scope.limits.distance * 100)} cm`,
    roll,
    rollLabel: Math.abs(roll) < 0.5 ? 'Roll 0°' : `Roll ${roll > 0 ? '↻' : '↺'} ${Math.abs(Math.round(roll))}°`,
    aim: scope.aim ? onScope(scope.aim.right, scope.aim.up) : null,
    rows,
    ready: scope.ready && !scope.engaged,
    engaged: scope.engaged,
    closing,
    depth: { along: scope.along, zone: scope.limits.distance, contact: pin ? CONTACT_ALONG : 0, stop: st.available && !scope.engaged ? st.rel[2] : null },
    stop,
    next: next ? { press: next.press, text: next.text, tone: next.tone } : null,
    match: match ? MATCH_NAMES[match] : null,
  };
}

const HEADLINES: Record<LimitKey, string> = { range: 'Too far to grab', angle: 'Not lined up', roll: 'Not across the bar', speed: 'Moving too fast', spin: 'Turning too fast' };

/**
 * Why a grab didn't happen, from the same reading the instrument shows: a headline for the first
 * limit it's outside, and the numbers for each one it's outside.
 */
export function refusal(scope: Scope | null): [string, string] {
  if (!scope || scope.kind !== 'pin') return ['Nothing in reach', ''];
  const failed = scope.checks.filter((c) => !c.ok);
  if (!failed.length) return ['Not ready', ''];
  const why = failed.map((c) => {
    switch (c.key) {
      case 'range':
        return `The bar is ${rangeText(c.value)} from the grab point: get it within ${c.limit * 100} cm, between the fingers.`;
      case 'angle':
        return `${angleText(c.value, c.limit)} off its axis: get within ${c.limit}°.`;
      case 'roll':
        return `The bar is ${angleText(c.value, c.limit)} from lying across the fingers: roll to within ${c.limit}°.`;
      case 'speed':
        return `Moving ${cmps(c.value)}: slow to under ${c.limit * 100}.`;
      case 'spin':
        return `Turning ${c.value.toFixed(1)}°/s against it: under ${c.limit}°/s.`;
    }
  });
  return [HEADLINES[failed[0].key], why.join(' ')];
}

/**
 * Open or folded: open within `FOLD.open` of the target, folded beyond `FOLD.close` (the gap keeps
 * it from flickering at an edge). A toggle by hand holds until the next time it would change by
 * itself.
 */
export class ScopeFold {
  private auto = false;
  private manual: boolean | null = null;

  /** Each frame, with the distance to what's being lined up (null for nothing). Returns whether it's open. */
  update(distance: number | null): boolean {
    const was = this.auto;
    if (distance === null || distance > FOLD.close) this.auto = false;
    else if (distance <= FOLD.open) this.auto = true;
    if (this.auto !== was) this.manual = null;
    return this.open;
  }

  toggle(): void {
    this.manual = !this.open;
  }

  get open(): boolean {
    return this.manual ?? this.auto;
  }
}

/** Where a depth (m) goes on the strip: 0 at the top (far), 1 at the target. */
export const depthY = (d: number): number => 1 - Math.sqrt(Math.min(DEPTH_RANGE, Math.max(0, d)) / DEPTH_RANGE);

const SVG = 'http://www.w3.org/2000/svg';
function svg<K extends keyof SVGElementTagNameMap>(tag: K, attrs: Record<string, string | number> = {}, className = ''): SVGElementTagNameMap[K] {
  const node = document.createElementNS(SVG, tag);
  for (const [k, v] of Object.entries(attrs)) node.setAttribute(k, String(v));
  if (className) node.setAttribute('class', className);
  return node;
}
function el(tag: string, className = '', text = ''): HTMLElement {
  const node = document.createElement(tag);
  if (className) node.className = className;
  if (text) node.textContent = text;
  return node;
}
/** Sets an attribute or text only when it changes (this runs every frame). */
function attr(node: Element, name: string, value: string): void {
  if (node.getAttribute(name) !== value) node.setAttribute(name, value);
}
function text(node: Element, value: string): void {
  if (node.textContent !== value) node.textContent = value;
}

const FRAME_NAMES = { view: 'View', tool: 'Tool' } as const;
const DIAMOND = 'M 0 -0.11 L 0.11 0 L 0 0.11 L -0.11 0 Z';
const ARROW = 'M 0.13 0 L -0.06 -0.09 L -0.06 0.09 Z';

/** The instrument on the page. */
export class Instrument {
  readonly fold = new ScopeFold();
  readonly element: HTMLElement;
  private readonly title: HTMLElement;
  private readonly short: HTMLElement;
  private readonly range: HTMLElement;
  private readonly frame: HTMLElement;
  private readonly matchPill: HTMLElement;
  private readonly chevron: HTMLButtonElement;
  private readonly body: HTMLElement;
  private readonly mark: SVGPathElement;
  private readonly roll: SVGLineElement;
  private readonly ringNode: SVGCircleElement;
  private readonly ringLabel: SVGTextElement;
  private readonly rollLabel: SVGTextElement;
  private readonly aimNode: SVGPathElement;
  private readonly aimLine: SVGLineElement;
  private readonly tool: SVGPathElement;
  private readonly stopNode: SVGLineElement;
  private readonly zone: SVGRectElement;
  private readonly contact: SVGLineElement;
  private readonly rows = new Map<string, { row: HTMLElement; value: HTMLElement; limit: HTMLElement; check: HTMLElement }>();
  private readonly rowList: HTMLElement;
  private readonly closing: HTMLElement;
  private readonly stopText: HTMLElement;
  private readonly nextLine: HTMLElement;
  private nextKey = '';

  constructor(
    private readonly root: HTMLElement,
    onToggle: () => void = () => {},
  ) {
    this.element = root;
    root.classList.add('instrument');
    const head = el('div', 'ins-head');
    this.title = el('span', 'ins-title');
    this.short = el('span', 'ins-title ins-short');
    this.range = el('span', 'ins-range');
    this.frame = el('span', 'coach-frame ins-frame');
    this.matchPill = el('span', 'ins-match');
    this.matchPill.hidden = true;
    this.chevron = el('button', 'ins-fold') as HTMLButtonElement;
    this.chevron.type = 'button';
    this.chevron.addEventListener('click', (e) => {
      e.stopPropagation();
      this.chevron.blur();
      this.fold.toggle();
      onToggle();
    });
    head.append(this.title, this.short, this.range, this.matchPill, this.frame, this.chevron);

    // The scope: −1..1 each way is ±8 cm; the y axis flips, SVG's runs down.
    const scope = svg('svg', { viewBox: '-1.12 -1.12 2.24 2.24', 'aria-hidden': 'true' }, 'ins-scope');
    scope.append(
      svg('circle', { cx: 0, cy: 0, r: 1 }, 'ins-rim'),
      svg('line', { x1: -1, y1: 0, x2: 1, y2: 0 }, 'ins-cross'),
      svg('line', { x1: 0, y1: -1, x2: 0, y2: 1 }, 'ins-cross'),
    );
    // Ticks every 2 cm along the crosshair; the ring is labelled with its radius.
    for (let k = 1; k <= 4; k++) {
      const u = k / 4;
      for (const s of [-1, 1]) {
        scope.append(svg('line', { x1: s * u, y1: -0.04, x2: s * u, y2: 0.04 }, 'ins-tick'), svg('line', { x1: -0.04, y1: s * u, x2: 0.04, y2: s * u }, 'ins-tick'));
      }
    }
    this.ringNode = svg('circle', { cx: 0, cy: 0, r: 0.5 }, 'ins-ring');
    this.ringLabel = svg('text', {}, 'ins-scale');
    // In the corner outside the rim: the turn still needed about the way in.
    this.rollLabel = svg('text', { x: -1.1, y: 1.08 }, 'ins-scale ins-rolltext');
    this.aimLine = svg('line', {}, 'ins-aimline');
    this.aimNode = svg('path', { d: 'M -0.06 -0.06 L 0.06 0.06 M -0.06 0.06 L 0.06 -0.06' }, 'ins-aim');
    this.roll = svg('line', { x1: -0.2, y1: 0, x2: 0.2, y2: 0 }, 'ins-roll');
    this.mark = svg('path', { d: DIAMOND }, 'ins-mark');
    scope.append(this.ringNode, this.ringLabel, this.rollLabel, this.aimLine, this.aimNode, this.roll, this.mark);

    // The depth strip: far at the top, the target at the bottom.
    const depth = svg('svg', { viewBox: '0 -0.04 1 1.08', preserveAspectRatio: 'none', 'aria-hidden': 'true' }, 'ins-depth');
    this.zone = svg('rect', { x: 0.35, width: 0.5 }, 'ins-zone');
    this.contact = svg('line', { x1: 0, x2: 1 }, 'ins-contact');
    this.stopNode = svg('line', { x1: 0, x2: 1 }, 'ins-stop');
    this.tool = svg('path', {}, 'ins-tool');
    depth.append(svg('rect', { x: 0.35, y: 0, width: 0.5, height: 1 }, 'ins-strip'), this.zone, this.contact, this.stopNode, this.tool);

    this.rowList = el('dl', 'ins-rows');
    for (const key of ['range', 'angle', 'roll', 'speed', 'spin'] as const) {
      const row = el('div', 'ins-row');
      const value = el('dd', 'ins-value');
      const limit = el('dd', 'ins-limit');
      const check = el('dd', 'ins-check');
      row.append(el('dt', '', LABELS[key]), value, limit, check);
      this.rows.set(key, { row, value, limit, check });
      this.rowList.append(row);
    }
    // One line: how fast the gap is closing, then where it would stop if let go now.
    this.closing = el('span', 'ins-closing');
    this.stopText = el('span', 'ins-stoptext');
    const notes = el('div', 'ins-notes');
    notes.append(this.closing, el('span', 'ins-sep', ' · '), this.stopText);
    const pictures = el('div', 'ins-pictures');
    pictures.append(scope, depth);
    this.body = el('div', 'ins-body');
    this.body.append(pictures, this.rowList);
    this.nextLine = el('div', 'ins-next');
    root.replaceChildren(head, this.body, notes, this.nextLine);
    root.hidden = true;
  }

  /** Each frame: what to show (null hides it), and how far off the target is, for folding. */
  update(view: InstrumentView | null, distance: number | null): void {
    const open = this.fold.update(view ? distance : null);
    if (!view) {
      if (!this.root.hidden) this.root.hidden = true;
      return;
    }
    if (this.root.hidden) this.root.hidden = false;
    this.root.classList.toggle('open', open);
    this.root.classList.toggle('ready', view.ready);
    this.root.classList.toggle('engaged', view.engaged);
    text(this.title, view.title);
    text(this.short, view.short);
    text(this.range, view.range);
    text(this.frame, FRAME_NAMES[view.frame]);
    attr(this.frame, 'data-frame', view.frame);
    if (this.matchPill.hidden !== !view.match) this.matchPill.hidden = !view.match;
    if (view.match) {
      text(this.matchPill, view.match.text);
      attr(this.matchPill, 'data-tone', view.match.tone);
      attr(this.matchPill, 'title', `Match Rotation (Y): ${view.match.text.toLowerCase()}`);
    }
    attr(this.chevron, 'aria-label', open ? 'Fold the instrument away' : 'Open the instrument');
    text(this.chevron, open ? '−' : '+');
    attr(this.chevron, 'aria-expanded', String(open));
    this.showNext(view.next);
    if (!open) return;

    // The scope: the target where it sits, or on the rim pointing its way.
    const m = view.mark;
    const x = m.x.toFixed(3);
    const y = (-m.y).toFixed(3);
    attr(this.mark, 'd', m.edge ? ARROW : DIAMOND);
    attr(this.mark, 'transform', m.edge ? `translate(${x} ${y}) rotate(${((Math.atan2(-m.y, m.x) * 180) / Math.PI).toFixed(1)})` : `translate(${x} ${y})`);
    attr(this.mark, 'class', `ins-mark${m.behind ? ' behind' : ''}${view.ready ? ' ready' : ''}`);
    attr(this.ringNode, 'r', view.ring.toFixed(3));
    // The ring's label sits just outside it, up and to the right.
    attr(this.ringLabel, 'x', (view.ring * 0.71 + 0.04).toFixed(3));
    attr(this.ringLabel, 'y', (-view.ring * 0.71 - 0.04).toFixed(3));
    text(this.ringLabel, view.ringLabel);
    text(this.rollLabel, view.rollLabel);
    attr(this.roll, 'visibility', m.edge ? 'hidden' : 'visible');
    if (!m.edge) attr(this.roll, 'transform', `translate(${x} ${y}) rotate(${view.roll.toFixed(1)})`);
    const a = view.aim;
    attr(this.aimNode, 'visibility', a ? 'visible' : 'hidden');
    attr(this.aimLine, 'visibility', a && !m.edge ? 'visible' : 'hidden');
    if (a) {
      attr(this.aimNode, 'transform', `translate(${a.x.toFixed(3)} ${(-a.y).toFixed(3)})`);
      attr(this.aimLine, 'x1', x);
      attr(this.aimLine, 'y1', y);
      attr(this.aimLine, 'x2', a.x.toFixed(3));
      attr(this.aimLine, 'y2', (-a.y).toFixed(3));
    }

    // The depth strip.
    const d = view.depth;
    const zoneTop = depthY(d.zone);
    attr(this.zone, 'y', zoneTop.toFixed(3));
    attr(this.zone, 'height', (1 - zoneTop).toFixed(3));
    attr(this.contact, 'visibility', d.contact > 0 ? 'visible' : 'hidden');
    const cy = depthY(d.contact).toFixed(3);
    attr(this.contact, 'y1', cy);
    attr(this.contact, 'y2', cy);
    const ty = depthY(d.along);
    attr(this.tool, 'd', `M 0 ${(ty - 0.04).toFixed(3)} L 0.42 ${ty.toFixed(3)} L 0 ${(ty + 0.04).toFixed(3)} Z`);
    attr(this.tool, 'class', `ins-tool${d.along < 0 ? ' behind' : ''}`);
    attr(this.stopNode, 'visibility', d.stop !== null ? 'visible' : 'hidden');
    if (d.stop !== null) {
      const sy = depthY(d.stop).toFixed(3);
      attr(this.stopNode, 'y1', sy);
      attr(this.stopNode, 'y2', sy);
      attr(this.stopNode, 'data-tone', view.stop.tone);
    }

    // The readouts.
    for (const [key, r] of this.rows) {
      const row = view.rows.find((v) => v.key === key);
      // A bay has no bar to roll to: no roll row.
      if (r.row.hidden === !!row) r.row.hidden = !row;
      if (!row) continue;
      text(r.value, row.value);
      text(r.limit, row.limit);
      text(r.check, row.ok ? '✓' : '✗');
      attr(r.row, 'data-ok', String(row.ok));
      attr(r.check, 'aria-label', row.ok ? 'within the limit' : 'outside the limit');
    }
    text(this.closing, view.closing.text);
    attr(this.closing, 'data-tone', view.closing.tone);
    text(this.stopText, view.stop.text);
    attr(this.stopText, 'data-tone', view.stop.tone);
  }

  private showNext(next: InstrumentView['next']): void {
    const key = next ? `${next.press}|${next.text}|${next.tone}` : '';
    if (key === this.nextKey) return;
    this.nextKey = key;
    this.nextLine.hidden = !next;
    if (!next) return;
    attr(this.nextLine, 'data-tone', next.tone);
    const words = el('span', 'ins-next-text', next.press ? ` — ${next.text}` : next.text);
    this.nextLine.replaceChildren(...(next.press ? [keyLine(next.press, 'coach-press'), words] : [words]));
  }
}
