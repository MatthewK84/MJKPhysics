/** The cameras' names, in the order of the menu and of the keys 1 to 6. */
export const CAMERA_NAMES = ['chase', 'orbit', 'fpv', 'observer', 'free', 'path'] as const;

export type CameraName = (typeof CAMERA_NAMES)[number];

/** The camera called `name`. Fails, with the names there are, if there is none. */
export function cameraCalled(name: string): CameraName {
  const found = CAMERA_NAMES.find((candidate) => candidate === name);
  if (found === undefined) {
    throw new Error(
      `There is no camera called "${name}". Choose one of: ${CAMERA_NAMES.join(', ')}.`,
    );
  }
  return found;
}

/** The camera that key `key` chooses, if it chooses one. */
export function cameraOfKey(key: string): CameraName | undefined {
  return CAMERA_NAMES.find((_, index) => key === String(index + 1));
}
