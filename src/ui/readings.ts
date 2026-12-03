import type { Session } from '../sim/session';
import type { Approach } from '../sim/grapple';
import { CAPTURE_ENVELOPE } from '../sim/grapple';
import { mat3ToQuat, qconj, qlog, qmul, qrotate, readV3, vsub, type Quat, type V3 } from '../math';
import type { AlignReading } from './align';
import { fixed } from './panels';

/** A vector in a frame given by its orientation (world → frame). */
const inFrame = (q: Quat, v: V3): V3 => qrotate(qconj(q), v);

/**
 * The ALIGN scope for a grab, as the boresight camera sees it: looking out along the tool, its up the
 * tool's x axis and its right the tool's y. The dot is the pin's knob; the diamond is the way the
 * tool should point (back down the pin's axis). Needs current kinematics; `approach` from the grapple.
 */
export function pinReading(session: Session, approach: Approach, label: string): AlignReading {
  const { data, grapple } = session;
  const toolSite = session.servicer.toolSite;
  const tool = readV3(data.site_xpos, 3 * toolSite);
  const toolQuat = mat3ToQuat(data.site_xmat, 9 * toolSite);
  const fixture = grapple.targets[approach.target].fixture;
  const pin = readV3(data.site_xpos, 3 * fixture);
  const pinQuat = mat3ToQuat(data.site_xmat, 9 * fixture);
  const p = inFrame(toolQuat, vsub(pin, tool));
  const want = inFrame(toolQuat, qrotate(pinQuat, [0, 0, -1])); // back down the pin, in tool axes
  const e = CAPTURE_ENVELOPE;
  return {
    title: `${label.toUpperCase()} PIN`,
    lateral: [p[1], p[0]],
    tilt: [want[1], want[0]],
    roll: null, // the latch turns the tool to a keyed pin's roll itself
    range: Math.max(0, p[2]),
    rangeLimit: e.distance,
    checks: [
      { label: 'distance', value: `${fixed(approach.distance * 100, 1)} cm`, ok: approach.distance <= e.distance },
      { label: 'angle', value: `${fixed(approach.angleDeg, 1)}°`, ok: approach.angleDeg <= e.angleDeg },
      { label: 'speed', value: `${fixed(approach.speed * 100, 1)} cm/s`, ok: approach.speed <= e.speed },
      { label: 'turn', value: `${fixed(approach.rateDeg, 1)}°/s`, ok: approach.rateDeg <= e.rateDeg },
    ],
    ready: approach.ready,
    latching: grapple.state === 'drawing',
  };
}

/**
 * The ALIGN scope for putting a held panel into its bay, seen from outside the bay looking in: up is
 * the bay's z, right its −x. The dot is the bay's centre relative to the panel's; the diamond is the
 * way the panel should face; the tick is the panel's roll about the way in. Null unless the arm holds
 * the panel the next bay wants. Needs current kinematics.
 */
export function bayReading(session: Session): AlignReading | null {
  const { assembly, data } = session;
  if (!assembly) return null;
  const frames = assembly.bayFrames(data);
  const a = assembly.alignment(data);
  if (!frames || !a) return null;
  const { mount, bay } = frames;
  const m = inFrame(bay.quat, vsub(mount.pos, bay.pos)); // the panel's centre, in the bay's axes
  const n = inFrame(bay.quat, qrotate(mount.quat, [0, 1, 0])); // the panel's face normal, likewise
  const twist = qlog(qmul(qconj(bay.quat), mount.quat)); // the panel's turn from the bay, in its axes
  const e = assembly.config.latch;
  const slot = assembly.order[assembly.next];
  return {
    title: slot.bay.toUpperCase(),
    lateral: [m[0], -m[2]],
    tilt: [-n[0], n[2]],
    roll: -twist[1],
    range: Math.max(0, m[1]),
    rangeLimit: e.distance,
    checks: [
      { label: 'distance', value: `${fixed(a.distance * 100, 1)} cm`, ok: a.distance <= e.distance },
      { label: 'angle', value: `${fixed(a.angleDeg, 1)}°`, ok: a.angleDeg <= e.angleDeg },
      { label: 'speed', value: `${fixed(a.speed * 100, 1)} cm/s`, ok: a.speed <= e.speed },
      { label: 'turn', value: `${fixed(a.rateDeg, 1)}°/s`, ok: a.rateDeg <= e.rateDeg },
    ],
    ready: a.ready,
    latching: assembly.phase === 'seating',
  };
}
