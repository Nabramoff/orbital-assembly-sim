import './style.css';
import { LOGO_MARK } from './ui/icons';

/**
 * The way in: a password before the game loads. It's a light lock that keeps out anyone who only
 * has the link. It isn't real security, since the code is public. Only the password's SHA-256 is
 * kept here, and once it's typed right the browser remembers. The game itself (main.ts) is a
 * separate download that only starts after that.
 */

/** SHA-256 of the password in lower case (`printf %s password | shasum -a 256`). A new one asks everyone again. */
const PASSWORD_SHA256 = 'd78c1ba75df0546d40b299d508505dd3c036dad2b03a0cdb25a0bbc0c77ba4b2';
const KEY = 'orbital-assembly:pass';

const status = document.getElementById('status')!;

async function sha256(text: string): Promise<string> {
  const digest = await crypto.subtle.digest('SHA-256', new TextEncoder().encode(text));
  return Array.from(new Uint8Array(digest), (byte) => byte.toString(16).padStart(2, '0')).join('');
}

function remembered(): boolean {
  try {
    return window.localStorage.getItem(KEY) === PASSWORD_SHA256;
  } catch {
    return false;
  }
}

function remember(): void {
  try {
    window.localStorage.setItem(KEY, PASSWORD_SHA256);
  } catch {
    // Not remembered; it asks again next time.
  }
}

/** Loads the game, which starts itself. */
function play(): void {
  status.hidden = false;
  import('./main').catch((error: unknown) => {
    console.error(error);
    status.textContent = `Couldn't start: ${error instanceof Error ? error.message : String(error)}`;
    status.classList.add('error');
  });
}

function ask(): void {
  status.hidden = true;
  const gate = document.createElement('form');
  gate.id = 'gate';
  gate.innerHTML = `
    <div class="gate-card">
      <header class="ld-brand">
        <div class="ld-mark">${LOGO_MARK}</div>
        <h1 class="ld-logo"><span class="ld-logo-a">Orbital</span><span class="ld-logo-b">Assembly</span></h1>
      </header>
      <label class="gate-label" for="gate-password">Type the password to play.</label>
      <div class="gate-row">
        <input id="gate-password" type="password" placeholder="Password" autocomplete="current-password" autocapitalize="none" spellcheck="false" />
        <button class="gate-go" type="submit">Enter</button>
      </div>
      <p class="gate-wrong" role="alert"></p>
    </div>`;
  document.body.append(gate);
  const input = gate.querySelector('input')!;
  const wrong = gate.querySelector<HTMLElement>('.gate-wrong')!;
  input.focus();

  input.addEventListener('input', () => {
    wrong.textContent = '';
    input.removeAttribute('aria-invalid');
  });
  gate.addEventListener('submit', async (event) => {
    event.preventDefault();
    if (gate.classList.contains('gate-open')) return;
    // Capitals and stray spaces don't count.
    const typed = input.value.trim().toLowerCase();
    if (!typed) {
      input.focus();
      return;
    }
    if ((await sha256(typed)) !== PASSWORD_SHA256) {
      wrong.textContent = 'Wrong password. Try again.';
      input.setAttribute('aria-invalid', 'true');
      input.select();
      gate.classList.remove('gate-shake');
      void gate.offsetWidth; // so the shake plays again
      gate.classList.add('gate-shake');
      return;
    }
    remember();
    input.blur();
    gate.classList.add('gate-open');
    window.setTimeout(() => gate.remove(), 500);
    play();
  });
}

if (remembered()) play();
else ask();
