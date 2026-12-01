import type { Quat } from '../math';
import type { CaptureEnvelope } from './grapple';

/** How a solar wing is put together: the slots in order, how panels are held, and the deploy. */
export interface WingConfig {
  /**
   * Slots in assembly order: which panel goes there (and what to call it), its latch weld, and the
   * frames that must meet.
   */
  slots: { panel: string; label: string; latch: string; slotSite: string; bottomSite: string }[];
  /** Panels' grapple pins are keyed: the tool's orientation in the pin frame (see Grapple). */
  panelKey: Quat;
  /** A held panel's bottom edge inside this envelope of its slot gets drawn in and latched. */
  latch: CaptureEnvelope;
  /** Once all panels are on, the arm folds away to this pose, then the hinge swings the wing out. */
  stowPose: number[];
  stowSeconds: number;
  hingeActuator: string;
  deployAngle: number;
  deploySeconds: number;
}

const deg = (a: number[]) => a.map((x) => (x * Math.PI) / 180);

/**
 * Level 1 (models/level1.xml): four panels, folded up the bus's +y side, panel 1 on the root bracket
 * and each later panel on the one before.
 */
export const LEVEL1_WING: WingConfig = {
  slots: [1, 2, 3, 4].map((k) => ({
    panel: `seg${k}`,
    label: `panel ${k}`,
    latch: `latch_seg${k}`,
    slotSite: k === 1 ? 'slot1' : `seg${k - 1}_top`,
    bottomSite: `seg${k}_bottom`,
  })),
  // Tool pointing down the pin, its x axis square to the panel's face: the grip that reaches every
  // slot with room to spare (the half-turn about x that points the tool down, then a quarter turn
  // about z).
  panelKey: [0, Math.SQRT1_2, -Math.SQRT1_2, 0],
  // Forgiving for a first level: the latch draws the panel the last few centimetres and degrees in.
  // Coming in slowly is the part that counts.
  latch: { distance: 0.05, angleDeg: 10, speed: 0.03, rateDeg: 3 },
  // Arm folded over the -y side, clear of the wing's swing on +y.
  stowPose: deg([-90, 30, 0, 120, 0, 30, 0]),
  stowSeconds: 40,
  hingeActuator: 'wing_deploy',
  deployAngle: -Math.PI / 2,
  deploySeconds: 24,
};
