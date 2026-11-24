// Headless Chrome runner for the existing deterministic browser benches.
// node tests/browser_bench.cjs URL runs/result.json [timeout-ms]
const { chromium } = require('playwright');
const fs = require('node:fs');
const path = require('node:path');
const { execFileSync } = require('node:child_process');
const { randomUUID, createHash } = require('node:crypto');
const sourceSnapshot = () => {
  const root = path.join(__dirname, '../public/js');
  return Object.fromEntries(fs.readdirSync(root).filter(p=>/\.(m?js)$/.test(p)).sort().map(p=>
    [p,createHash('sha256').update(fs.readFileSync(path.join(root,p))).digest('hex')]));
};
(async () => {
  const requestedUrl =
    process.argv[2] || 'http://127.0.0.1:18081/navbench.html?physics=1&tasks=south-corridor,behind-narrow,doorway';
  const scopedProgress = new URL(requestedUrl).pathname.endsWith('/navbench.html');
  const sourceBefore = scopedProgress ? sourceSnapshot() : null;
  const runId = randomUUID(),
    target = new URL(requestedUrl);
  if (scopedProgress) target.searchParams.set('runId', runId);
  const url = target.href;
  const output = process.argv[3] || 'runs/bench-result.json';
  const timeout = Number(process.argv[4]) || 1200000;
  const idleScanFitGated=process.argv.includes('--idle-scan-fit-gated');
  const legacyIdleScanFit=process.argv.includes('--legacy-idle-scan-fit');
  const candidate=idleScanFitGated||legacyIdleScanFit?require('./idle-scan-fit.cjs')(fs.readFileSync(path.join(__dirname,'../public/js/vslam.js'),'utf8'),{gated:true,legacy:legacyIdleScanFit}):null;
  const oldBandArg=process.argv.indexOf('--legacy-height-band-ref');
  const oldBandRef=oldBandArg>=0?process.argv[oldBandArg+1]:null;
  if(oldBandArg>=0&&!oldBandRef)throw Error('Missing legacy height-band revision');
  const oldBand=oldBandRef?execFileSync('git',['show',`${oldBandRef}:public/js/mapping.js`]):null;
  const listener = new WebSocket(url.replace(/^http/, 'ws').replace(/\/[^/]*$/, '/ws?role=listener'));
  listener.addEventListener('message', (e) => {
    try {
      const m = JSON.parse(e.data);
      if (m.type === 'bench_progress') {
        if (scopedProgress && m.data?.runId !== runId) return;
        if (m.data?.task) {
          const { planTrace, traj, estimatorTrace, depthTrace, ...task } = m.data.task;
          console.log(
            'PROGRESS',
            JSON.stringify({ task, tracePlans: planTrace?.length, trajectorySamples: traj?.length,
              estimatorSamples: estimatorTrace?.length }),
          );
        } else console.log('PROGRESS', JSON.stringify(m.data));
      }
    } catch {}
  });
  const browser = await chromium.launch({
    channel: 'chrome',
    headless: true,
    args: ['--use-angle=swiftshader', '--enable-unsafe-swiftshader', '--disable-background-timer-throttling'],
  });
  try {
    const page = await browser.newPage({ viewport: { width: 1400, height: 1000 } });
    if(candidate)await page.route('**/js/vslam.js',r=>r.fulfill({contentType:'application/javascript',body:candidate}));
    if(oldBand)await page.route('**/js/mapping.js',r=>r.fulfill({contentType:'application/javascript',body:oldBand}));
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
    if(candidate)result.experimental={idleScanFitGated:!legacyIdleScanFit,legacyIdleScanFit,moduleSha256:createHash('sha256').update(candidate).digest('hex')};
    if(oldBand)result.experimental={...result.experimental,legacyHeightBandRef:oldBandRef,mappingModuleSha256:createHash('sha256').update(oldBand).digest('hex')};
    if (sourceBefore) {
      const after = sourceSnapshot();
      const changed = [...new Set([...Object.keys(sourceBefore),...Object.keys(after)])]
        .filter(p=>sourceBefore[p]!==after[p]);
      result.localSource = {sha256:sourceBefore,changedDuringRun:changed};
      if (changed.length) { result.validBaseline = false; console.log('SOURCE_CHANGED',JSON.stringify(changed)); }
    }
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
