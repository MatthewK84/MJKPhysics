/** A browser that has WebGPU, on computers without a graphics card too. */
import { chromium } from '@playwright/test';
import type { Page } from '@playwright/test';

/**
 * WebGPU without a graphics card: Chromium draws with its own software Vulkan. The last switch puts the
 * canvas there too. With `vulkan` in its place Chromium looks for a window system, and on a machine
 * without one, such as CI's, it takes the graphics away at the first picture.
 */
const WEBGPU = [
  '--enable-unsafe-webgpu',
  '--use-webgpu-adapter=swiftshader',
  '--enable-features=Vulkan',
  '--use-vulkan=swiftshader',
  '--use-angle=swiftshader',
];

/** Does `work` on a page of a browser that has WebGPU. */
export async function withWebGpu<T>(baseURL: string, work: (page: Page) => Promise<T>): Promise<T> {
  const browser = await chromium.launch({ args: WEBGPU });
  try {
    return await work(await browser.newPage({ baseURL }));
  } finally {
    await browser.close();
  }
}
