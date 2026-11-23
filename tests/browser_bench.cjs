// Headless Chrome runner for the existing deterministic browser benches.
// node tests/browser_bench.cjs URL runs/result.json [timeout-ms]
const { chromium } = require('playwright');
const fs = require('node:fs');
const path = require('node:path');
(async () => {
  const url =
    process.argv[2] || 'http://127.0.0.1:18081/navbench.html?physics=1&tasks=south-corridor,behind-narrow,doorway';
  const output = process.argv[3] || 'runs/bench-result.json';
  const timeout = Number(process.argv[4]) || 1200000;
  const listener = new WebSocket(url.replace(/^http/, 'ws').replace(/\/[^/]*$/, '/ws?role=listener'));
  listener.addEventListener('message', (e) => {
    try {
      const m = JSON.parse(e.data);
      if (m.type === 'bench_progress') console.log('PROGRESS', JSON.stringify(m.data));
    } catch {}
  });
  const browser = await chromium.launch({
    channel: 'chrome',
    headless: true,
    args: ['--use-angle=swiftshader', '--enable-unsafe-swiftshader', '--disable-background-timer-throttling'],
  });
  try {
    const page = await browser.newPage({ viewport: { width: 1400, height: 1000 } });
    page.on('pageerror', (e) => console.log('PAGE ERROR', e.message));
    await page.goto(url);
    await page.waitForFunction(
      () =>
        window.__BENCH_RESULT__ || /(?:NAVBENCH|BENCH) ERROR/.test(document.getElementById('out')?.textContent || ''),
      {},
      { timeout },
    );
    const result = await page.evaluate(() => window.__BENCH_RESULT__);
    if (!result) throw Error(await page.locator('#out').innerText());
    fs.mkdirSync(path.dirname(output), { recursive: true });
    fs.writeFileSync(output, JSON.stringify(result, null, 2));
    console.log('RESULT', JSON.stringify(result.summary || result));
  } finally {
    listener.close();
    await browser.close();
  }
})().catch((e) => {
  console.error(e);
  process.exitCode = 1;
});
