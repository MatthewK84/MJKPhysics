/** The camera that follows the path that was laid for it (#70). Until there is one, it stands as the orbit does. */
import { viewsOf } from '../replay/camera-path.ts';
import type { CameraPath } from '../replay/camera-path.ts';
import { orbit } from './orbit.ts';
import { aboveGround } from './view.ts';
import type { CameraKind, Subject, View } from './view.ts';

/** Reads the view of the path there is now. */
type Reader = (subject: Subject) => View | undefined;

/** Holds the path, which can be another one at any time. */
export class PathHolder {
  #read: Reader = () => undefined;

  lay(path: CameraPath): void {
    this.#read = viewsOf(path);
  }

  read(subject: Subject): View | undefined {
    return this.#read(subject);
  }
}

/** It remembers nothing: where it is follows from the flight's time. */
export function pathCamera(holder: PathHolder): CameraKind<undefined> {
  return {
    start: () => undefined,
    step: () => undefined,
    view: (_, subject, aspect): View => {
      const view = holder.read(subject);
      if (view === undefined) {
        return orbit.view(orbit.start(subject), subject, aspect);
      }
      return { ...view, position: aboveGround(view.position, subject.groundM) };
    },
  };
}
