import type { Waypoint } from './jointScript';

const deg = (angles: number[]): number[] => angles.map((a) => (a * Math.PI) / 180);

export interface Demo {
  id: string;
  label: string;
  summary: string;
  /** Waypoints starting from the arm's current targets (rad). */
  build(start: readonly number[]): Waypoint[];
}

/**
 * Scripted arm moves that show the arm–bus coupling. They're paced like a careful operator: slow
 * enough that the reaction wheels can hold the bus (within ~2° for the sweep), so the difference
 * between attitude hold on and off is the whole story. With hold off, how far the bus turns depends
 * only on the arm's path, not its speed.
 */
export const DEMOS: readonly Demo[] = [
  {
    id: 'sweep',
    label: 'Sweep',
    summary: 'The shoulder turns 90° and back. With attitude hold off the bus turns ~25° the other way; with it on, under 2°.',
    build(start) {
      const out = [...start];
      out[0] += Math.PI / 2;
      return [
        { q: out, seconds: 20 },
        { q: out, seconds: 2 },
        { q: start, seconds: 20 },
      ];
    },
  },
  {
    id: 'loop',
    label: 'Loop',
    summary: 'Tuck, swing out, reach, swing back, return. With hold off the arm ends where it started but the bus ends ~18° rotated.',
    build(start) {
      const tuck = deg([0, 20, 0, 130, 0, 30, 0]);
      const tuckOut = deg([70, 20, 0, 130, 0, 30, 0]);
      const reachOut = deg([70, 80, 0, 15, 0, 85, 0]);
      const reach = deg([0, 80, 0, 15, 0, 85, 0]);
      return [
        { q: tuck, seconds: 10 },
        { q: tuckOut, seconds: 12 },
        { q: reachOut, seconds: 10 },
        { q: reach, seconds: 12 },
        { q: start, seconds: 10 },
      ];
    },
  },
];
