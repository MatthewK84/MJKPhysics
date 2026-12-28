/** Runs a measurement of bench/ in the browser. */
import { expect } from '@playwright/test';
import type { Page } from '@playwright/test';

const BENCH = 'http://localhost:4174/tests/browser/bench/';

/** What the bench answers to `query`, or what its page called `name` does. */
export async function measured(page: Page, query: string, name = 'index'): Promise<unknown> {
  await page.goto(`${BENCH}${name}.html?${query}`);
  const result = page.locator('#result');
  await expect(result).not.toBeEmpty({ timeout: 100_000 });
  const answer: unknown = JSON.parse((await result.textContent()) ?? '');
  expect(answer).not.toHaveProperty('error');
  return answer;
}
