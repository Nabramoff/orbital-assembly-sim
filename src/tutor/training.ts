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
  /** About putting the target on the pin: the target flashes to show where the pin goes. */
  pin?: boolean;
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
    title: 'Welcome to flight school',
    body: 'This is the servicer: a spacecraft with a robot arm, floating free. With nothing to push against, every move of the arm pushes the spacecraft too. Drag to look around, scroll to zoom.',
  },
  {
    title: 'Every push pushes back',
    enter: (app) => app.setHold(false),
    body: 'The wheel hold is off. Press 1 to swing the arm, and watch the spacecraft turn the other way.',
    keys: '1',
    done: (app) => app.attitudeDeg() > 4,
    well: 'The arm went one way, the spacecraft the other. Nothing outside pushed, so their total momentum stayed at zero.',
  },
  {
    title: 'Reaction wheels',
    body: 'Press H to turn the wheel hold back on. Three wheels inside spin up and turn the spacecraft back. In the Momentum panel, the arm, bus and wheels trade momentum, and the total never changes.',
    keys: 'H',
    done: (app) => app.session.attitude.enabled && app.attitudeDeg() < 1,
    well: 'Back on target. The wheels now hold the momentum.',
  },
  {
    title: 'Fly the arm',
    pin: true,
    enter: (app) => app.setHold(true),
    body: 'W A S D and Q E move the flashing target, and the arm follows it. Hold Shift to go slow. Bring the tool within 15 cm of the pin on top of the box.',
    keys: 'W A S D · Q E · Shift',
    done: (app) => (app.pinDistance() ?? 1) < 0.15,
    well: 'Close enough to line up.',
  },
  {
    title: 'Line up and grab',
    pin: true,
    body: 'In the tool camera, turn with I J K L until the pin sits on the crosshair. Press F so W moves along the tool, then creep in with Shift and W until the ball is in the flashing ring. When the crosshair turns green, press Space.',
    keys: 'I J K L · F · Shift + W · Space',
    done: (app) => app.session.grapple.state === 'latched',
    well: 'Got it. The jaws pulled the pin in and clamped shut.',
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
        ? 'Wheels can only soak up so much. Watch what happens when a thruster valve sticks open…'
        : app.session.rcs.enabled
          ? 'The thrusters fire in pairs that twist without pushing, and stop the spin. They burn fuel, which costs score.'
          : 'It’s tumbling faster than the wheels can stop. Press R to switch on the thrusters.',
    keys: 'R',
    done: (app, stage) => !!stage.fired && app.session.rcs.enabled && app.session.rcs.mode === 'standby' && app.attitudeDeg() < 1,
    well: 'Recovered. With the thrusters on, a tumble never has to end a mission.',
  },
  {
    title: 'That’s the physics',
    body: 'Everything pushes back. Wheels store momentum; thrusters throw it away. And slow is smooth. Ready to fix a satellite?',
    actions: (app, finish) => [
      { label: 'Start Mission 1', primary: true, onClick: () => app.startMission() },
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

  /** The lesson on now is about putting the target on the pin. */
  get pinLesson(): boolean {
    return !this.finished && !!LESSONS[this.index].pin;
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
          { label: done || !lesson.done ? 'Next' : 'Skip', primary: done || !lesson.done, onClick: () => (last ? this.finish() : this.go(this.index + 1)) },
          ...(this.index > 0 ? [{ label: 'Back', onClick: () => this.go(this.index - 1) }] : []),
          { label: 'End training', onClick: this.finish },
        ];
    this.coach.show({
      step: `${this.index + 1}/${LESSONS.length}`,
      title: done ? `✓ ${lesson.title}` : lesson.title,
      body: done && lesson.well ? lesson.well : body,
      keys: done ? undefined : lesson.keys,
      tone: done ? 'good' : 'normal',
      actions,
      progress: (this.index + (done ? 1 : 0)) / LESSONS.length,
    });
  }
}
