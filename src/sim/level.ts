import type { Quat } from '../math';
import { GRIPS, type CaptureEnvelope } from './grapple';

/** One bay: the panel that goes there (and what to call both), its latch weld, and the frames that must meet. */
export interface BaySpec {
  panel: string;
  label: string;
  bay: string;
  latch: string;
  /** Where the installed panel's centre sits, in the panel's own axes (a site on the bus). */
  baySite: string;
  /** The panel's centre (a site on the panel). */
  mountSite: string;
}

/** How a level's panels go in: the bays in order, how panels are held, and how close counts as lined up. */
export interface AssemblyConfig {
  bays: BaySpec[];
  /** The way the autopilot takes hold of a panel's handle: the tool's orientation in the pin frame (see `GRIPS`). */
  panelKey: Quat;
  /** A held panel inside this envelope of its bay gets drawn in and latched. */
  latch: CaptureEnvelope;
}

/**
 * Level 1 (models/level1.xml): two replacement solar panels for the servicer's empty side bays,
 * panel 1 into bay 1 on the +y side, then panel 2 into bay 2 on the -y side.
 */
export const LEVEL1: AssemblyConfig = {
  bays: [1, 2].map((k) => ({
    panel: `panel${k}`,
    label: `panel ${k}`,
    bay: `bay ${k}`,
    latch: `latch_panel${k}`,
    baySite: `bay${k}`,
    mountSite: `panel${k}_mount`,
  })),
  // Tool pointing down the handle, the bar across the fingers: the claw's single finger on the
  // panel's cell side.
  panelKey: GRIPS[0],
  // Forgiving for a first level: the latch draws the panel the last few centimetres and degrees in.
  // Coming in slowly is the part that counts.
  latch: { distance: 0.05, angleDeg: 10, speed: 0.03, rateDeg: 3 },
};
