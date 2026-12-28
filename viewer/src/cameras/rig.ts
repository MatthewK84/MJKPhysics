/** All the cameras of a flight, and the one on the screen (#38). They read poses, nothing else. */
import { NO_OFFSET, fade, offsetBetween, shifted } from './blend.ts';
import type { Offset, Pair } from './blend.ts';
import { chase } from './chase.ts';
import { fpv } from './fpv.ts';
import type { Mounted } from './fpv.ts';
import { free } from './free.ts';
import type { CameraName } from './names.ts';
import { observer } from './observer.ts';
import { orbit } from './orbit.ts';
import { PathHolder, pathCamera } from './path.ts';
import { NO_STEERING } from './view.ts';
import type { CameraKind, Moment, Subject, View } from './view.ts';

/** A camera with its memory, whatever that is. */
interface Running {
  readonly restart: (subject: Subject, aspect: number) => void;
  /** Takes the place on the screen, where the view was `shown`, if it has none of its own. */
  readonly enter: (shown: View, moment: Moment) => void;
  readonly step: (moment: Moment) => void;
  readonly views: () => Pair;
}

/** Runs a camera of one `kind` from `moment` on. */
function running<State>(kind: CameraKind<State>, { subject, aspect }: Moment): Running {
  let state = kind.start(subject);
  let now = kind.view(state, subject, aspect);
  let before = now;
  return {
    restart: (from, ratio): void => {
      state = kind.start(from);
      now = kind.view(state, from, ratio);
      before = now;
    },
    enter: (shown, at): void => {
      if (kind.startFrom === undefined) {
        return;
      }
      state = kind.startFrom(shown);
      now = kind.view(state, at.subject, at.aspect);
      before = now;
    },
    step: (moment): void => {
      state = kind.step(state, moment);
      before = now;
      now = kind.view(state, moment.subject, moment.aspect);
    },
    views: () => ({ before, now }),
  };
}

/** Every camera, stepped together, so that a switch knows how each was moving. */
export class CameraRig {
  /** The path that the camera `path` follows. */
  readonly path = new PathHolder();
  readonly #cameras: Readonly<Record<CameraName, Running>>;
  #name: CameraName;
  #offset: Offset = NO_OFFSET;
  #shown: Pair;
  #moment: Moment;

  /** Starts with the camera called `name` at `moment`; `mounted` is the one on the vehicle. */
  constructor(name: CameraName, mounted: Mounted, moment: Moment) {
    this.#cameras = {
      chase: running(chase, moment),
      orbit: running(orbit, moment),
      fpv: running(fpv(mounted), moment),
      observer: running(observer, moment),
      free: running(free, moment),
      path: running(pathCamera(this.path), moment),
    };
    this.#name = name;
    this.#moment = moment;
    this.#shown = this.#cameras[name].views();
  }

  get name(): CameraName {
    return this.#name;
  }

  /** The view on the screen. */
  get view(): View {
    return this.#shown.now;
  }

  /** Puts every camera where it belongs at once: a flight starts, or something else flies. */
  restart({ subject, aspect }: Moment): void {
    for (const camera of Object.values(this.#cameras)) {
      camera.restart(subject, aspect);
    }
    this.#offset = NO_OFFSET;
    this.#shown = this.#cameras[this.#name].views();
  }

  /** Changes to the camera called `name`, smoothly, or in a `cut`. */
  choose(name: CameraName, cut: boolean): void {
    if (name === this.#name) {
      return;
    }
    this.#name = name;
    const camera = this.#cameras[name];
    camera.enter(this.#shown.now, this.#moment);
    this.#offset = cut ? NO_OFFSET : offsetBetween(this.#shown, camera.views(), this.#moment.dtS);
  }

  /** Moves on to `moment`. Only the camera on the screen is steered. */
  step(moment: Moment): void {
    for (const [name, camera] of Object.entries(this.#cameras)) {
      const steered = name === this.#name;
      camera.step(steered ? moment : { ...moment, steering: NO_STEERING });
    }
    this.#offset = fade(this.#offset, moment.dtS);
    this.#moment = moment;
    const { now } = this.#cameras[this.#name].views();
    this.#shown = { before: this.#shown.now, now: shifted(now, this.#offset) };
  }
}
