/**
 * Ambient music, made as it plays: slow pads drifting through a loop of four chords over a low
 * drone, with now and then a far-off bell, all in a long reverb. Nothing to download, and nobody
 * else's recording.
 *
 * Browsers only let a page make sound after a click or key press, so call `start` from one. `stop`
 * fades out, then lets the audio thread rest.
 */

/** The chords, as MIDI notes: Am9, Fmaj9, Cmaj9, Em11, all over a low A. */
const CHORDS: readonly (readonly number[])[] = [
  [45, 52, 55, 59, 60],
  [41, 48, 55, 57, 64],
  [48, 55, 59, 62, 64],
  [40, 47, 55, 57, 62],
];
const CHORD_SECONDS = 16;
/** Each chord swells in over this long, and fades over the next one's first half. */
const SWELL = 6;
const FADE = 9;
const LOUDNESS = 0.7;

const hz = (midi: number) => 440 * 2 ** ((midi - 69) / 12);
const between = (a: number, b: number) => a + Math.random() * (b - a);

/** The sound itself, on any audio context (an offline one renders it without playing it). */
export class AmbientScore {
  readonly output: GainNode;
  private readonly dry: GainNode;
  private readonly hall: ConvolverNode;
  private readonly echo: DelayNode;
  private nextChord: number;
  private nextBell: number;
  private index = 0;
  private readonly played: { at: number; notes: readonly number[] }[] = [];

  constructor(private readonly ctx: BaseAudioContext) {
    this.output = ctx.createGain();
    this.output.gain.value = 0;
    const glue = ctx.createDynamicsCompressor();
    glue.threshold.value = -20;
    glue.ratio.value = 3;
    glue.knee.value = 12;
    this.output.connect(glue).connect(ctx.destination);

    this.dry = ctx.createGain();
    this.dry.gain.value = 0.45;
    this.dry.connect(this.output);
    this.hall = ctx.createConvolver();
    this.hall.buffer = this.impulse(6);
    const wet = ctx.createGain();
    wet.gain.value = 0.8;
    this.hall.connect(wet).connect(this.output);

    // Echoes for the bells, darker each time round, into the hall.
    this.echo = ctx.createDelay(2);
    this.echo.delayTime.value = 0.62;
    const feedback = ctx.createGain();
    feedback.gain.value = 0.4;
    const tone = ctx.createBiquadFilter();
    tone.type = 'lowpass';
    tone.frequency.value = 2400;
    this.echo.connect(tone).connect(feedback).connect(this.echo);
    tone.connect(this.hall);

    this.drone();
    this.nextChord = ctx.currentTime + 0.1;
    this.nextBell = ctx.currentTime + 5;
  }

  /** Fades the whole thing to `level` (0 to 1) over `seconds`. */
  fade(level: number, seconds: number): void {
    const g = this.output.gain;
    const now = this.ctx.currentTime;
    g.cancelScheduledValues(now);
    g.setValueAtTime(g.value, now);
    g.linearRampToValueAtTime(level * LOUDNESS, now + seconds);
  }

  /** Queues the chords and bells that start before `until` (context seconds). */
  scheduleUntil(until: number): void {
    // After a stall (a throttled timer), carry on from now rather than play the missed ones at once.
    const now = this.ctx.currentTime;
    if (this.nextChord < now) this.nextChord = now + 0.05;
    if (this.nextBell < now) this.nextBell = now + 0.5;
    while (this.nextChord < until) {
      const notes = CHORDS[this.index++ % CHORDS.length];
      this.chord(notes, this.nextChord);
      this.played.push({ at: this.nextChord, notes });
      if (this.played.length > 4) this.played.shift();
      this.nextChord += CHORD_SECONDS;
    }
    while (this.nextBell < until) {
      // One bell, or now and then a few rising.
      const count = Math.random() < 0.25 ? 3 : 1;
      for (let i = 0; i < count; i++) this.bell(this.nextBell + i * 0.38, i);
      this.nextBell += between(3.5, 9);
    }
  }

  /** A low A under everything, breathing slowly. */
  private drone(): void {
    const ctx = this.ctx;
    const level = ctx.createGain();
    level.gain.value = 0.06;
    const breath = ctx.createOscillator();
    breath.frequency.value = 0.06;
    const depth = ctx.createGain();
    depth.gain.value = 0.025;
    breath.connect(depth).connect(level.gain);
    breath.start();
    const soft = ctx.createBiquadFilter();
    soft.type = 'lowpass';
    soft.frequency.value = 320;
    level.connect(soft);
    soft.connect(this.dry);
    soft.connect(this.hall);
    for (const [freq, type, gain] of [
      [hz(33), 'sine', 1],
      [hz(45), 'triangle', 0.45],
      [hz(52), 'sine', 0.25],
    ] as const) {
      const osc = ctx.createOscillator();
      osc.type = type;
      osc.frequency.value = freq;
      const g = ctx.createGain();
      g.gain.value = gain;
      osc.connect(g).connect(level);
      osc.start();
    }
  }

  /** One chord: two slightly detuned voices a note, through a slowly opening filter. */
  private chord(notes: readonly number[], at: number): void {
    const ctx = this.ctx;
    const life = CHORD_SECONDS + FADE - 1;
    const filter = ctx.createBiquadFilter();
    filter.type = 'lowpass';
    filter.Q.value = 0.6;
    filter.frequency.setValueAtTime(380, at);
    filter.frequency.linearRampToValueAtTime(between(950, 1300), at + life * 0.45);
    filter.frequency.linearRampToValueAtTime(450, at + life);
    const swell = ctx.createGain();
    swell.gain.setValueAtTime(0, at);
    swell.gain.linearRampToValueAtTime(1, at + SWELL);
    swell.gain.setValueAtTime(1, at + life - FADE);
    swell.gain.linearRampToValueAtTime(0, at + life);
    filter.connect(swell);
    swell.connect(this.dry);
    swell.connect(this.hall);
    for (const note of notes) {
      for (const [type, cents, gain] of [
        ['sawtooth', -7, 0.018],
        ['triangle', 6, 0.034],
      ] as const) {
        const osc = ctx.createOscillator();
        osc.type = type;
        osc.frequency.value = hz(note);
        osc.detune.value = cents;
        const g = ctx.createGain();
        g.gain.value = gain;
        osc.connect(g).connect(filter);
        osc.start(at);
        osc.stop(at + life + 0.1);
      }
    }
  }

  /** A bell from the chord that's sounding, two or three octaves up, far off to one side. */
  private bell(at: number, step: number): void {
    const ctx = this.ctx;
    const sounding = [...this.played].reverse().find((p) => p.at <= at) ?? this.played[0];
    if (!sounding) return;
    let note = sounding.notes[Math.floor(Math.random() * sounding.notes.length)] + 24;
    while (note > 81) note -= 12;
    note += [0, 7, 12][step] ?? 0;
    const pan = ctx.createStereoPanner();
    pan.pan.value = between(-0.7, 0.7);
    const ring = ctx.createGain();
    ring.gain.setValueAtTime(0, at);
    ring.gain.linearRampToValueAtTime(0.045, at + 0.012);
    ring.gain.exponentialRampToValueAtTime(0.0001, at + between(3.5, 5.5));
    ring.connect(pan);
    pan.connect(this.echo);
    pan.connect(this.hall);
    const near = ctx.createGain();
    near.gain.value = 0.35;
    pan.connect(near).connect(this.dry);
    for (const [ratio, gain] of [
      [1, 1],
      [2.01, 0.25],
      [3.98, 0.08],
    ] as const) {
      const osc = ctx.createOscillator();
      osc.frequency.value = hz(note) * ratio;
      const g = ctx.createGain();
      g.gain.value = gain;
      osc.connect(g).connect(ring);
      osc.start(at);
      osc.stop(at + 6);
    }
  }

  /** A long, soft room: stereo noise dying away, duller as it goes. */
  private impulse(seconds: number): AudioBuffer {
    const rate = this.ctx.sampleRate;
    const length = Math.floor(seconds * rate);
    const buffer = this.ctx.createBuffer(2, length, rate);
    const predelay = Math.floor(0.03 * rate);
    for (let c = 0; c < 2; c++) {
      const data = buffer.getChannelData(c);
      let low = 0;
      for (let i = predelay; i < length; i++) {
        const t = (i - predelay) / (length - predelay);
        low += (Math.random() * 2 - 1 - low) * (0.55 - 0.45 * t);
        data[i] = low * (1 - t) ** 2.5;
      }
    }
    return buffer;
  }
}

/** The music on the page: starts and stops the score, and rests the audio thread while it's off. */
export class AmbientMusic {
  private ctx: AudioContext | null = null;
  private score: AmbientScore | null = null;
  private timer = 0;
  private rest = 0;
  private wanted = false;

  /** True while it's meant to be playing. */
  get playing(): boolean {
    return this.wanted;
  }

  /** True once the browser has actually let it make sound. */
  get audible(): boolean {
    return this.wanted && this.ctx?.state === 'running';
  }

  /** Starts it, or picks it up where it left off, fading in. Call from a click or key press. */
  start(): void {
    this.wanted = true;
    clearTimeout(this.rest);
    if (!this.ctx) {
      const Context = window.AudioContext ?? (window as unknown as { webkitAudioContext?: typeof AudioContext }).webkitAudioContext;
      if (!Context) return;
      this.ctx = new Context();
      this.score = new AmbientScore(this.ctx);
    }
    void this.ctx.resume();
    this.score!.fade(1, 4);
    const ahead = () => this.score!.scheduleUntil(this.ctx!.currentTime + 6);
    ahead();
    clearInterval(this.timer);
    this.timer = window.setInterval(ahead, 1000);
  }

  /** Fades it out, then suspends the audio context. */
  stop(): void {
    this.wanted = false;
    clearInterval(this.timer);
    if (!this.ctx || !this.score) return;
    this.score.fade(0, 1.2);
    const ctx = this.ctx;
    clearTimeout(this.rest);
    this.rest = window.setTimeout(() => {
      if (!this.wanted) void ctx.suspend();
    }, 1500);
  }

  /** Holds it while the page is out of sight (and the sim is stopped), without changing what's wanted. */
  hold(hidden: boolean): void {
    if (!this.ctx || !this.wanted) return;
    if (hidden) {
      clearInterval(this.timer);
      void this.ctx.suspend();
    } else this.start();
  }
}

const PREFERENCE_KEY = 'orbital-assembly:music';

/** Whether the player wants music: yes, unless they turned it off last time. */
export function musicPreference(): boolean {
  try {
    return window.localStorage.getItem(PREFERENCE_KEY) !== 'off';
  } catch {
    return true;
  }
}

export function saveMusicPreference(on: boolean): void {
  try {
    window.localStorage.setItem(PREFERENCE_KEY, on ? 'on' : 'off');
  } catch {
    // Not remembered; it's on again next time.
  }
}
