/**
 * How the camera's picture is developed: AgX, then more contrast and color (#64).
 *
 * AgX fits bright light into what a screen can show and is flat by design: its authors expect a "look" on
 * top. This one turns the picture about mid-gray, which stays as bright as it was.
 */
import { agxToneMapping, clamp, float, luminance, max, mix, pow, vec3, vec4 } from 'three/tsl';
import type { Color, Node } from 'three/webgpu';

const CONTRAST = 1.2;
const COLORFULNESS = 1.1;
/** A gray card's share of the light: what the eye takes for halfway between black and white. */
const MID_GRAY = 0.18;

/** The picture's color for light of `color`: what three.js calls a tone mapping. */
export function developed(color: Node, exposure: Node): Node {
  const flat = vec4(agxToneMapping(color, exposure) as Node<'vec4'>).rgb;
  const gray = vec3(luminance(flat));
  const colorful = max(mix(gray, flat, COLORFULNESS), 0);
  return clamp(pow(colorful.div(MID_GRAY), vec3(float(CONTRAST))).mul(MID_GRAY), 0, 1);
}

/** What AgX alone would have shown for a developed `color`. */
export function undeveloped(color: Color): Color {
  const flat = color.clone();
  flat.setRGB(
    MID_GRAY * (color.r / MID_GRAY) ** (1 / CONTRAST),
    MID_GRAY * (color.g / MID_GRAY) ** (1 / CONTRAST),
    MID_GRAY * (color.b / MID_GRAY) ** (1 / CONTRAST),
  );
  const gray = 0.2126 * flat.r + 0.7152 * flat.g + 0.0722 * flat.b;
  const paler = (part: number): number => gray + (part - gray) / COLORFULNESS;
  return flat.setRGB(paler(flat.r), paler(flat.g), paler(flat.b));
}
