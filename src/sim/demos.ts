import type { Waypoint } from './jointScript';

const deg = (angles: number[]): number[] => angles.map((a) => (a * Math.PI) / 180);

export interface Demo {
  id: string;
  label: string;
  summary: string;
  /** Waypoints starting from the arm's current targets (rad). */
  build(start: readonly number[]): Waypoint[];
}

/** Scripted arm moves that show the arm–bus coupling with no attitude control. */
export const DEMOS: readonly Demo[] = [
  {
    id: 'sweep',
    label: 'Sweep',
    summary: 'The shoulder turns 90° and back. The bus turns the other way, then returns.',
    build(start) {
      const out = [...start];
      out[0] += Math.PI / 2;
      return [
        { q: out, seconds: 10 },
        { q: out, seconds: 2 },
        { q: start, seconds: 10 },
      ];
    },
  },
  {
    id: 'loop',
    label: 'Loop',
    summary: 'Tuck, swing out, reach, swing back, return. The arm ends where it started; the bus does not.',
    build(start) {
      const tuck = deg([0, 20, 0, 130, 0, 30, 0]);
      const tuckOut = deg([70, 20, 0, 130, 0, 30, 0]);
      const reachOut = deg([70, 80, 0, 15, 0, 85, 0]);
      const reach = deg([0, 80, 0, 15, 0, 85, 0]);
      return [
        { q: tuck, seconds: 5 },
        { q: tuckOut, seconds: 6 },
        { q: reachOut, seconds: 5 },
        { q: reach, seconds: 6 },
        { q: start, seconds: 5 },
      ];
    },
  },
];
