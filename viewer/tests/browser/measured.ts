/** Runs a measurement of bench/ in the browser. */
import { expect } from '@playwright/test';
import type { Page } from '@playwright/test';

const BENCH = 'http://localhost:4174/tests/browser/bench/index.html';

/** What the bench answers to `query`. */
export async function measured(page: Page, query: string): Promise<unknown> {
  await page.goto(`${BENCH}?${query}`);
  const result = page.locator('#result');
  await expect(result).not.toBeEmpty({ timeout: 60_000 });
  const answer: unknown = JSON.parse((await result.textContent()) ?? '');
  expect(answer).not.toHaveProperty('error');
  return answer;
}
