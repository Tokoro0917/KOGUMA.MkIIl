const { chromium } = require('playwright');
(async () => {
  const outDir = process.argv[2];
  const views = process.argv.slice(3);
  const browser = await chromium.launch({ args: ['--use-gl=angle', '--use-angle=swiftshader', '--enable-unsafe-swiftshader'] });
  const page = await browser.newPage({ viewport: { width: 1600, height: 1100 }, deviceScaleFactor: 1 });
  page.on('console', m => console.log('console:', m.text()));
  page.on('pageerror', e => console.log('pageerror:', e.message));
  for (const v of views) {
    await page.goto(`http://127.0.0.1:8765/cad_render.html?view=${v}`);
    await page.waitForFunction(() => window.__done === true, null, { timeout: 120000 });
    await page.screenshot({ path: `${outDir}/cad_${v}.png` });
    console.log('saved', v);
  }
  await browser.close();
})();
