/** What's on the landing page: the training, the mission you can play, and the missions still to come. */

export type MissionId = 'training' | 'solar' | 'debris' | 'tumbler' | 'station' | 'docking';

export interface MissionSpec {
  id: MissionId;
  /** What kind of thing it is: "Start here", "Mission 1"… */
  tag: string;
  title: string;
  /** One line on what you do. */
  summary: string;
  /** The model it flies in; none yet for the missions still to come. */
  file?: string;
}

export const MISSIONS: readonly MissionSpec[] = [
  { id: 'training', tag: 'Start here', title: 'Training', summary: 'The autopilot shows you every step, then you try.', file: 'level1.xml' },
  { id: 'solar', tag: 'Mission 1', title: 'Solar panel repair', summary: 'Fit both new panels yourself, against the clock.', file: 'level1.xml' },
  { id: 'debris', tag: 'Mission 2', title: 'Debris cleanup', summary: 'Catch loose bolts and a dead cubesat, and stow them.' },
  { id: 'tumbler', tag: 'Mission 3', title: 'Tumbling satellite', summary: 'Match a dead satellite’s spin, grab it, and bring both to rest.' },
  { id: 'station', tag: 'Mission 4', title: 'Station payload', summary: 'Mount an experiment on the outside of a space station.' },
  { id: 'docking', tag: 'Mission 5', title: 'Docking', summary: 'Fly the whole servicer in on thrusters and dock.' },
];

export const playable = (m: MissionSpec): boolean => m.file !== undefined;

/** Old names, in links and in what a browser remembers: the guided demo and flight school are both the training now. */
const ALIASES: Record<string, MissionId> = { demo: 'training' };

/** The mission with this id, or with an old name for it. */
export const missionById = (id: string | null): MissionSpec | null => {
  const wanted = id && (ALIASES[id] ?? id);
  return MISSIONS.find((m) => m.id === wanted) ?? null;
};

/**
 * What the page was opened with: `?mission=training` or `solar` (`?mission=demo` and
 * `?scene=training`, from before, open the training). Null when the URL doesn't say, which opens the
 * landing page.
 */
export function missionFromUrl(search = window.location.search): MissionSpec | null {
  const params = new URLSearchParams(search);
  const spec = missionById(params.get('mission') ?? (params.get('scene') === 'training' ? 'training' : null));
  return spec && playable(spec) ? spec : null;
}

/** The URL for a mission, keeping anything else in the query. */
export function missionUrl(id: MissionId): string {
  const params = new URLSearchParams(window.location.search);
  params.delete('scene');
  params.set('mission', id);
  return `${window.location.pathname}?${params}`;
}

const LAST_KEY = 'orbital-assembly:level';

/** The last thing played, selected on the landing page next time. Null if storage is blocked or empty. */
export function lastMission(): MissionSpec | null {
  try {
    return missionById(window.localStorage.getItem(LAST_KEY));
  } catch {
    return null;
  }
}

export function setLastMission(id: MissionId): void {
  try {
    window.localStorage.setItem(LAST_KEY, id);
  } catch {
    // Not remembered; nothing else depends on it.
  }
}
