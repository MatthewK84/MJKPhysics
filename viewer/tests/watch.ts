/** Noticing what must not happen on a page, in the browser tests. */
import type { Page } from '@playwright/test';

/** Collects what must not happen on `page`: errors, and requests to anywhere else. */
export function watch(page: Page, address: string): readonly string[] {
  const problems: string[] = [];
  page.on('pageerror', (error) => problems.push(`error: ${error.message}`));
  page.on('console', (message) => {
    if (message.type() === 'error') {
      problems.push(`console: ${message.text()}`);
    }
  });
  page.on('request', (request) => {
    if (!request.url().startsWith(address) && !request.url().startsWith('data:')) {
      problems.push(`request: ${request.url()}`);
    }
  });
  return problems;
}
