/** A photographer's camera settings, and how they turn luminance into a picture's brightness. */

/** The three settings that decide a picture's brightness. */
export interface CameraSettings {
  /** The lens opening, as an f-number. */
  readonly aperture: number;
  /** How long the shutter is open, in seconds. */
  readonly shutterS: number;
  /** The sensor's sensitivity. */
  readonly iso: number;
}

/** A camera that takes pictures: how bright, how smeared and how sharp they are all follows from it (#66). */
export interface PhysicalCamera extends CameraSettings {
  /** The distance that is sharp, in meters. */
  readonly focusM: number;
}

/** The height of the picture on the sensor of a full-frame camera, in millimeters. */
const SENSOR_MM = 24;

/** The focal length with which a lens sees `fovDeg` from the picture's bottom to its top, in millimeters. */
export function focalLengthMm(fovDeg: number): number {
  return SENSOR_MM / 2 / Math.tan((fovDeg * Math.PI) / 360);
}

/**
 * How wide a point infinitely far away becomes, as a share of the picture's height, if the lens is focused
 * on `focusM`: Eq. (PIC-2).
 */
export function farBlur({ aperture, focusM }: PhysicalCamera, fovDeg: number): number {
  const focal = focalLengthMm(fovDeg);
  // No lens is sharp nearer than its own focal length.
  const beyond = Math.max(1000 * focusM - focal, focal);
  return focal ** 2 / (aperture * beyond * SENSOR_MM);
}

/**
 * The luminance that fills the sensor at exposure value 0, in candela per square meter:
 * 78 / (100 q), with q = 0.65 for a usual lens. The book's Daylight page derives both.
 */
const FULL_AT_EV0 = 1.2;

/** The exposure value at ISO 100: one more is half the light: Eq. (LIGHT-4). */
export function exposureValue({ aperture, shutterS, iso }: CameraSettings): number {
  if (!(aperture > 0 && shutterS > 0 && iso > 0)) {
    throw new RangeError('camera settings must be greater than 0');
  }
  return Math.log2((aperture ** 2 / shutterS) * (100 / iso));
}

/** Picture brightness, 1 being full, per kilocandela per square meter: Eq. (LIGHT-5). */
export function exposure(settings: CameraSettings): number {
  return 1000 / (FULL_AT_EV0 * 2 ** exposureValue(settings));
}

/** What a camera does to things that move fast. */
export interface Shutter {
  /** How long each row of the picture sees light, in seconds. */
  readonly openS: number;
  /** How long after the top row the bottom row is read, in seconds; 0 if all are read at once. */
  readonly readoutS: number;
}

/** `settings` with the shutter open for `shutterS`, and the sensitivity that keeps the brightness. */
export function withShutter(settings: CameraSettings, shutterS: number): CameraSettings {
  return { ...settings, shutterS, iso: (settings.iso * settings.shutterS) / shutterS };
}

/** `settings` with the lens opened to `aperture`, and the sensitivity that keeps the brightness. */
export function withAperture(settings: CameraSettings, aperture: number): CameraSettings {
  return { ...settings, aperture, iso: settings.iso * (aperture / settings.aperture) ** 2 };
}
