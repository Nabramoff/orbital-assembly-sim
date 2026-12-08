/**
 * High scores: the best runs of each mission, kept in this browser (localStorage). Storage can be
 * missing or refuse writes (private windows, blocked site data); then the table lasts as long as the
 * page does.
 */

export interface ScoreEntry {
  /** Up to three letters, arcade style. */
  name: string;
  score: number;
  /** Mission time (s). */
  time: number;
  /** When it was flown (ms since 1970); also what tells two runs apart. */
  date: number;
  /** Flown in orbit rather than zero-g. */
  orbit: boolean;
}

export const TABLE_SIZE = 5;
const SCORES_KEY = 'orbital-assembly:scores:v1';
const NAME_KEY = 'orbital-assembly:name';
const LEVEL_KEY = 'orbital-assembly:level';

type Tables = Record<string, ScoreEntry[]>;

function load(key: string): string | null {
  try {
    return window.localStorage.getItem(key);
  } catch {
    return null;
  }
}

function save(key: string, value: string): void {
  try {
    window.localStorage.setItem(key, value);
  } catch {
    // Not saved: it still holds for this visit.
  }
}

const isEntry = (e: unknown): e is ScoreEntry => {
  const x = e as ScoreEntry;
  return !!x && typeof x.name === 'string' && Number.isFinite(x.score) && Number.isFinite(x.time) && Number.isFinite(x.date);
};

let tables: Tables | null = null;

function all(): Tables {
  if (tables) return tables;
  tables = {};
  try {
    const parsed: unknown = JSON.parse(load(SCORES_KEY) ?? '{}');
    if (parsed && typeof parsed === 'object') {
      for (const [mission, list] of Object.entries(parsed)) if (Array.isArray(list)) tables[mission] = list.filter(isEntry);
    }
  } catch {
    // A corrupt table starts again empty.
  }
  return tables;
}

const rank = (a: ScoreEntry, b: ScoreEntry) => b.score - a.score || a.time - b.time || a.date - b.date;

/** The table for a mission, best first. */
export function topScores(mission: string): ScoreEntry[] {
  return (all()[mission] ?? []).slice().sort(rank).slice(0, TABLE_SIZE);
}

/** Adds a run. Returns its place in the table (1 is the best), or 0 if it didn't make the table. */
export function addScore(mission: string, entry: ScoreEntry): number {
  const list = [...topScores(mission), entry].sort(rank).slice(0, TABLE_SIZE);
  all()[mission] = list;
  save(SCORES_KEY, JSON.stringify(all()));
  return list.indexOf(entry) + 1;
}

/** Changes the name on a run already in the table. */
export function renameScore(mission: string, date: number, name: string): void {
  const entry = (all()[mission] ?? []).find((e) => e.date === date);
  if (!entry) return;
  entry.name = name;
  save(SCORES_KEY, JSON.stringify(all()));
}

/** The initials last typed into the table, to offer again. */
export const pilotName = (): string => load(NAME_KEY) ?? '';
export const setPilotName = (name: string): void => save(NAME_KEY, name);

/** The last thing played, selected on the landing page next time. */
export const lastMission = (): string | null => load(LEVEL_KEY);
export const setLastMission = (id: string): void => save(LEVEL_KEY, id);

/** Initials as typed: letters and digits only, upper case, three at most. */
export const cleanName = (raw: string): string =>
  raw
    .toUpperCase()
    .replace(/[^A-Z0-9]/g, '')
    .slice(0, 3);

/** 1 → "1st", 2 → "2nd"… */
export const ordinal = (n: number): string => `${n}${n === 1 ? 'st' : n === 2 ? 'nd' : n === 3 ? 'rd' : 'th'}`;
