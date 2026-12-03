/** The missions on the menu: the two you can fly, and the ones still to come. */

export type MissionId = 'training' | 'solar' | 'debris' | 'tumbler' | 'station' | 'docking';

export interface MissionSpec {
  id: MissionId;
  /** Where it sits in the list ("TRAINING", "MISSION 1"…). */
  tag: string;
  title: string;
  summary: string;
  /** The model it flies in; none yet for the ones still to come. */
  file?: string;
}

export const MISSIONS: readonly MissionSpec[] = [
  {
    id: 'training',
    tag: 'TRAINING',
    title: 'Flight school',
    summary: 'How the arm, the reaction wheels and the thrusters push a free-floating spacecraft around, then grab a drifting box. Seven short lessons.',
    file: 'scene.xml',
  },
  {
    id: 'solar',
    tag: 'MISSION 1',
    title: 'Solar panel repair',
    summary: 'The servicer’s side panels are gone. Watch the autopilot fit the first replacement, then fit the second yourself.',
    file: 'level1.xml',
  },
  { id: 'debris', tag: 'MISSION 2', title: 'Debris cleanup', summary: 'Catch loose bolts and a dead cubesat before they hit anything, and stow them.' },
  { id: 'tumbler', tag: 'MISSION 3', title: 'Tumbling satellite capture', summary: 'Match a dead satellite’s spin, grab its docking ring, and bring both spacecraft to rest.' },
  { id: 'station', tag: 'MISSION 4', title: 'Space station payload', summary: 'Mount an experiment on the outside of a space station, clear of its radiators and solar arrays.' },
  { id: 'docking', tag: 'MISSION 5', title: 'Docking', summary: 'Fly the whole servicer in on thrusters and dock with a client spacecraft.' },
];

export const playable = (m: MissionSpec): boolean => m.file !== undefined;

/**
 * The mission the page was opened with: `?mission=training` or `?mission=solar` (`?scene=training`
 * still works, from before there was a menu). Null when the URL doesn't say, which opens the menu.
 */
export function missionFromUrl(search = window.location.search): MissionSpec | null {
  const params = new URLSearchParams(search);
  const id = params.get('mission') ?? (params.get('scene') === 'training' ? 'training' : null);
  const spec = MISSIONS.find((m) => m.id === id);
  return spec && playable(spec) ? spec : null;
}

/** The URL for a mission, keeping anything else in the query. */
export function missionUrl(id: MissionId): string {
  const params = new URLSearchParams(window.location.search);
  params.delete('scene');
  params.set('mission', id);
  return `${window.location.pathname}?${params}`;
}
