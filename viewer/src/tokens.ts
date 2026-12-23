/** The scene's colors, from the design tokens. */
import { Color } from 'three/webgpu';

/** The color in tokens.css called `--scene-<name>`. */
export function sceneColor(name: string): Color {
  const value = getComputedStyle(document.documentElement).getPropertyValue(`--scene-${name}`);
  return new Color(value.trim());
}
