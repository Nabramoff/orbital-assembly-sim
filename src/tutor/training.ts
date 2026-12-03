import type { Session } from '../sim/session';
import type { Coach, CoachAction } from '../ui/coach';

/** What the lessons need from the app: the session, and the switches the app owns. */
export interface TrainingApp {
  session: Session;
  setHold(on: boolean): void;
  setRcs(on: boolean): void;
  /** The bus's attitude error (°). */
  attitudeDeg(): number;
  /** Tool to the box's pin (m), or null. */
  pinDistance(): number | null;
  /** Off to Mission 1. */
  startMission(): void;
}

interface Lesson {
  title: string;
  body: string | ((app: TrainingApp, stage: Stage) => string);
  keys?: string;
  /** Sets the stage when the lesson starts. */
  enter?(app: TrainingApp, stage: Stage): void;
  /** Runs every frame while the lesson is on. */
  tick?(app: TrainingApp, stage: Stage): void;
  /** Done once this is true; lessons without one wait for Next. */
  done?(app: TrainingApp, stage: Stage): boolean;
  /** Said once it's done, before moving on. */
  well?: string;
  actions?(app: TrainingApp, finish: () => void): CoachAction[];
}

/** Per-lesson scratch state. */
interface Stage {
  start: number;
  fired?: boolean;
}

const LESSONS: Lesson[] = [
  {
    title: 'A spacecraft with an arm',
    body:
      'This is the servicer: a 150 kg spacecraft with a seven-joint robot arm, floating free. There’s no ground to stand on, so whatever the arm pushes on, the spacecraft feels too. These lessons show what that means, then you’ll grab the floating box. Drag to look around, scroll to zoom.',
  },
  {
    title: 'Every push pushes back',
    enter: (app) => app.setHold(false),
    body: 'The reaction-wheel hold is off now. Press 1: the shoulder swings 90°, and the whole spacecraft turns the other way, with nothing to stop it. (Or fly the arm about yourself with W A S D.) The outline shows where the bus started.',
    keys: '1 · W A S D',
    done: (app) => app.attitudeDeg() > 4,
    well: 'The arm went one way, so the bus went the other. Nothing outside pushed, so their total angular momentum stays what it was: zero.',
  },
  {
    title: 'Reaction wheels',
    body: 'Press H to turn the hold back on. Three wheels inside the bus spin up and turn it back. They don’t make momentum, they store it: in the MOMENTUM panel the arm, the bus and the wheels trade it, and the total doesn’t drift.',
    keys: 'H',
    done: (app) => app.session.attitude.enabled && app.attitudeDeg() < 1,
    well: 'Back on target. The wheels now hold what the arm and bus had.',
  },
  {
    title: 'Flying the arm',
    enter: (app) => app.setHold(true),
    body: 'W A S D move the blue target ghost across your view, Q and E down and up; the arm follows it at its own pace. Hold Shift to go slow. Fly the tool to just above the box’s grapple pin (the stub on top of the box), within 15 cm.',
    keys: 'W A S D · Q E · Shift',
    done: (app) => (app.pinDistance() ?? 1) < 0.15,
    well: 'Close enough to line up.',
  },
  {
    title: 'Line up and grab',
    body: 'The BORESIGHT camera looks straight out of the tool, and the ALIGN scope says what’s left: the dot is where the pin is, the diamond which way it points. Turn with I K J L to bring the diamond to the middle, move to bring the dot there. Press F to steer by the tool: W then goes straight along its axis. Close in slowly, and when all four checks are green, press Space.',
    keys: 'I K J L · F · Shift + W · Space',
    done: (app) => app.session.grapple.state === 'latched',
    well: 'Got it. The latch drew the pin in and locked.',
  },
  {
    title: 'Thrusters',
    enter: (app) => {
      app.setRcs(false);
      app.setHold(true);
    },
    tick: (app, stage) => {
      const s = app.session;
      if (!stage.fired && s.data.time - stage.start > 4) {
        stage.fired = true;
        // A valve sticks open for 2.5 s: five times the torque the wheels can answer (0.2 N·m).
        s.rcs.misfire([0.2, -0.3, 1], 2.5, s.data.time);
      }
    },
    body: (app, stage) =>
      !stage.fired
        ? 'Wheels only move momentum around inside the spacecraft, and only so fast. Something bigger, like a thruster valve sticking open, outruns them. Watch: one is about to stick…'
        : app.session.rcs.enabled
          ? 'The thrusters have the bus: they fire in pairs that twist without pushing, and stop the spin. They burn propellant to do it, and that’s scored.'
          : 'The bus is tumbling and the wheels can’t catch it. Press R to switch on the RCS: sixteen small thrusters that push on the spacecraft from outside, and can stop the spin.',
    keys: 'R',
    done: (app, stage) => !!stage.fired && app.session.rcs.enabled && app.session.rcs.mode === 'standby' && app.attitudeDeg() < 1,
    well: 'Recovered. The wheels hand back once the thrusters have stopped the spin. A real tumble loses no mission now: switch the RCS on.',
  },
  {
    title: 'That’s the physics',
    body: 'Everything you push pushes back. Wheels store momentum; thrusters throw it away. And slow is smooth: the faster the arm moves, the harder the wheels work. Mission 1 puts it to work: two solar panels to fit.',
    actions: (app, finish) => [
      { label: 'Start Mission 1 ▸', primary: true, onClick: () => app.startMission() },
      { label: 'Keep flying here', onClick: finish },
    ],
  },
];

/** Runs the lessons one after another in the coach card. */
export class Training {
  index = 0;
  private stage: Stage = { start: 0 };
  private doneAt: number | null = null;
  private finished = false;

  constructor(
    private readonly app: TrainingApp,
    private readonly coach: Coach,
  ) {}

  get active(): boolean {
    return !this.finished;
  }

  start(): void {
    this.finished = false;
    this.go(0);
  }

  /** After the session restarts: the current lesson again from its beginning. */
  restartLesson(): void {
    if (!this.finished) this.go(this.index);
  }

  private go(index: number): void {
    this.index = Math.max(0, Math.min(LESSONS.length - 1, index));
    this.doneAt = null;
    this.stage = { start: this.app.session.data.time };
    LESSONS[this.index].enter?.(this.app, this.stage);
  }

  private finish = (): void => {
    this.finished = true;
    this.coach.hide();
  };

  /** Call every frame. `now` is wall-clock seconds. */
  update(now: number): void {
    if (this.finished) return;
    const lesson = LESSONS[this.index];
    lesson.tick?.(this.app, this.stage);
    if (this.doneAt === null && lesson.done?.(this.app, this.stage)) this.doneAt = now;
    if (this.doneAt !== null && now - this.doneAt > 4.5 && this.index < LESSONS.length - 1) {
      this.go(this.index + 1);
      return this.update(now);
    }
    const done = this.doneAt !== null;
    const body = typeof lesson.body === 'function' ? lesson.body(this.app, this.stage) : lesson.body;
    const last = this.index === LESSONS.length - 1;
    const actions: CoachAction[] = lesson.actions
      ? lesson.actions(this.app, this.finish)
      : [
          ...(this.index > 0 ? [{ label: '◂ Back', onClick: () => this.go(this.index - 1) }] : []),
          { label: done || !lesson.done ? 'Next ▸' : 'Skip ▸', primary: done || !lesson.done, onClick: () => (last ? this.finish() : this.go(this.index + 1)) },
          { label: 'End training', onClick: this.finish },
        ];
    this.coach.show({
      kicker: `TRAINING · LESSON ${this.index + 1} OF ${LESSONS.length}`,
      title: done ? `✓ ${lesson.title}` : lesson.title,
      body: done && lesson.well ? lesson.well : body,
      keys: done ? undefined : lesson.keys,
      tone: done ? 'good' : 'normal',
      actions,
      progress: (this.index + (done ? 1 : 0)) / LESSONS.length,
    });
  }
}
