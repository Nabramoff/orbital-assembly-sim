import type { MissionId } from '../missions';

/** Line icons for the landing page: 48×48, drawn in currentColor so they take the row's colour. */

const icon = (body: string) =>
  `<svg viewBox="0 0 48 48" aria-hidden="true"><g fill="none" stroke="currentColor" stroke-width="2" stroke-linecap="round" stroke-linejoin="round">${body}</g></svg>`;

const FILL = 'fill="currentColor" fill-opacity=".16"';

export const MISSION_ICONS: Record<MissionId, string> = {
  // A spacecraft turning: every push pushes back.
  training: icon(`
    <rect x="17" y="17" width="14" height="14" rx="2.5" transform="rotate(-20 24 24)" ${FILL}/>
    <path d="M8.96 18.53A16 16 0 0 1 26.78 8.24"/><path d="M23.6 5.05 26.78 8.24 22.7 10.14"/>
    <path d="M39.04 29.47A16 16 0 0 1 21.22 39.76"/><path d="M24.4 42.95 21.22 39.76 25.3 37.86"/>`),
  // Play.
  demo: icon(`
    <circle cx="24" cy="24" r="16"/>
    <path d="M20.5 17.2 31.5 24 20.5 30.8Z" ${FILL}/>`),
  // The bus with one panel on and an empty place for the other.
  solar: icon(`
    <rect x="19" y="16" width="10" height="16" rx="2" ${FILL}/>
    <path d="M15 24h4"/>
    <rect x="4" y="18" width="11" height="12" rx="1.5"/><path d="M7.67 18v12M11.33 18v12M4 24h11"/>
    <path d="M29 24h4" stroke-dasharray="1.5 2.5"/>
    <rect x="33" y="18" width="11" height="12" rx="1.5" stroke-dasharray="3 2.6" stroke-opacity=".75"/>
    <path d="M38.5 21.5v5M36 24h5" stroke-opacity=".75"/>`),
  // A cubesat, a nut, a bolt and a shard, loose.
  debris: icon(`
    <rect x="8" y="9" width="11" height="11" rx="1.5" transform="rotate(15 13.5 14.5)" ${FILL}/>
    <path d="M39.76 11.25v5.5L35 19.5l-4.76-2.75v-5.5L35 8.5Z"/><circle cx="35" cy="14" r="2"/>
    <path d="M11 38l9-7M18.5 28.5l4 5"/>
    <path d="M31 38l6-5.5 1.5 6.5Z" ${FILL}/>`),
  // A satellite with panels, spinning.
  tumbler: icon(`
    <g transform="rotate(-30 24 24)">
      <rect x="20.5" y="20.5" width="7" height="7" rx="1.2" ${FILL}/>
      <path d="M17 24h3.5M27.5 24H31"/>
      <rect x="10" y="21" width="7" height="6" rx="1"/><rect x="31" y="21" width="7" height="6" rx="1"/>
    </g>
    <path d="M6.15 30.5A19 19 0 1 1 33.5 40.45"/><path d="M37.98 40.84 33.5 40.45 35.4 36.37"/>`),
  // A station: modules on a truss between two arrays.
  station: icon(`
    <rect x="4" y="12" width="6" height="24" rx="1"/><path d="M4 20h6M4 28h6"/>
    <rect x="38" y="12" width="6" height="24" rx="1"/><path d="M38 20h6M38 28h6"/>
    <path d="M10 24h7M31 24h7"/>
    <rect x="17" y="19" width="14" height="10" rx="2.5" ${FILL}/>
    <path d="M24 29v2.5"/><circle cx="24" cy="34" r="2.5"/>`),
  // Two spacecraft closing, port to port.
  docking: icon(`
    <rect x="4" y="17" width="14" height="14" rx="3" ${FILL}/><rect x="18" y="21" width="3" height="6" rx="1"/>
    <rect x="30" y="17" width="14" height="14" rx="3"/><rect x="27" y="21" width="3" height="6" rx="1"/>
    <path d="M14 10h8M19 7l3 3-3 3"/><path d="M34 38h-8M29 35l-3 3 3 3"/>`),
};

export const LOCK_ICON =
  '<svg viewBox="0 0 16 16" aria-hidden="true"><g fill="none" stroke="currentColor" stroke-width="1.5" stroke-linecap="round" stroke-linejoin="round"><rect x="3.25" y="7" width="9.5" height="6.75" rx="1.5"/><path d="M5.5 7V5.25a2.5 2.5 0 0 1 5 0V7"/></g></svg>';

/** GitHub's mark (Octicons, MIT). */
export const GITHUB_ICON =
  '<svg viewBox="0 0 16 16" aria-hidden="true"><path fill="currentColor" d="M8 0C3.58 0 0 3.58 0 8c0 3.54 2.29 6.53 5.47 7.59.4.07.55-.17.55-.38 0-.19-.01-.82-.01-1.49-2.01.37-2.53-.49-2.69-.94-.09-.23-.48-.94-.82-1.13-.28-.15-.68-.52-.01-.53.63-.01 1.08.58 1.23.82.72 1.21 1.87.87 2.33.66.07-.52.28-.87.51-1.07-1.78-.2-3.64-.89-3.64-3.95 0-.87.31-1.59.82-2.15-.08-.2-.36-1.02.08-2.12 0 0 .67-.21 2.2.82.64-.18 1.32-.27 2-.27.68 0 1.36.09 2 .27 1.53-1.04 2.2-.82 2.2-.82.44 1.1.16 1.92.08 2.12.51.56.82 1.27.82 2.15 0 3.07-1.87 3.75-3.65 3.95.29.25.54.73.54 1.48 0 1.07-.01 1.93-.01 2.2 0 .21.15.46.55.38A8.013 8.013 0 0 0 16 8c0-4.42-3.58-8-8-8z"/></svg>';

export const PLAY_ICON =
  '<svg viewBox="0 0 20 20" aria-hidden="true"><path d="M6 4.2v11.6a.8.8 0 0 0 1.2.7l9.4-5.8a.8.8 0 0 0 0-1.4L7.2 3.5A.8.8 0 0 0 6 4.2z" fill="currentColor"/></svg>';

/** The game's mark: a planet with a gold orbit, and a satellite on it. The ring passes behind the planet. */
export const LOGO_MARK = `<svg viewBox="0 0 64 64" aria-hidden="true">
  <defs>
    <radialGradient id="oa-planet" cx="36%" cy="30%" r="78%">
      <stop offset="0" stop-color="#9db8ff"/><stop offset=".5" stop-color="#3b5bb0"/><stop offset="1" stop-color="#121937"/>
    </radialGradient>
    <linearGradient id="oa-ring" x1="0" y1="0" x2="1" y2="0">
      <stop offset="0" stop-color="#ffe6ad"/><stop offset=".6" stop-color="#f3c46b"/><stop offset="1" stop-color="#e0922c"/>
    </linearGradient>
  </defs>
  <g transform="rotate(-22 32 32)" fill="none" stroke="url(#oa-ring)" stroke-width="2.6" stroke-linecap="round">
    <path d="M3 32a29 10.5 0 0 1 58 0" stroke-opacity=".5"/>
  </g>
  <circle cx="32" cy="32" r="15" fill="url(#oa-planet)"/>
  <path d="M22 25a12 12 0 0 1 12-6" fill="none" stroke="#dbe5ff" stroke-opacity=".55" stroke-width="1.6" stroke-linecap="round"/>
  <g transform="rotate(-22 32 32)">
    <path d="M61 32a29 10.5 0 0 1-58 0" fill="none" stroke="url(#oa-ring)" stroke-width="2.6" stroke-linecap="round"/>
    <g transform="translate(55.6 38.1)">
      <path d="M-5.6 0h11.2" stroke="#ffe6ad" stroke-width="1.6"/>
      <rect x="-2.2" y="-2.2" width="4.4" height="4.4" rx="1" fill="#fff3d6"/>
    </g>
  </g>
</svg>`;

/** Two beamed notes; crossed out when the music is off. */
const NOTES = '<path fill="currentColor" d="M14 1.2 6 2.9v7.5a2.3 2.3 0 1 0 1.5 2.1V6l5-1.1v3.5a2.3 2.3 0 1 0 1.5 2.1z"/>';
export const MUSIC_ICON = `<svg viewBox="0 0 16 16" aria-hidden="true">${NOTES}</svg>`;
export const MUSIC_OFF_ICON = `<svg viewBox="0 0 16 16" aria-hidden="true"><g opacity=".55">${NOTES}</g><path d="M2 2.5 14.5 15" stroke="currentColor" stroke-width="1.7" stroke-linecap="round"/></svg>`;
