import type { ModelFiles } from './mujoco';

// Every MJCF file under /models, bundled as text. Vite and Vitest both resolve this glob, so the
// browser and the tests load exactly the same files, and editing one reloads the page in dev.
const raw = import.meta.glob<string>('/models/**/*.xml', { query: '?raw', import: 'default', eager: true });

export const modelFiles: ModelFiles = Object.fromEntries(
  Object.entries(raw).map(([path, text]) => [path.replace(/^\/models\//, ''), text]),
);
