// ビューア(tools/viewer.html)にログと迷路を読み込ませて、画面を撮る
const { chromium } = require('playwright');
(async () => {
  const [viewer, out, ...files] = process.argv.slice(2);
  const browser = await chromium.launch();
  const page = await browser.newPage({ viewport: { width: 1500, height: 1000 }, deviceScaleFactor: 2 });
  page.on('pageerror', e => console.log('pageerror:', e.message));
  await page.goto('file://' + viewer);
  await page.setInputFiles('#fOpen', files);
  await page.waitForTimeout(2500);
  // 一覧の項目を順に表示して撮る
  const items = await page.$$('#list > *');
  console.log('items', items.length);
  const texts = await page.$$eval('#list *', els => els.map(e => e.textContent.trim()).filter(t => t).slice(0, 30));
  console.log(JSON.stringify(texts));
  await page.screenshot({ path: out + '/viewer_maze.png' });
  await items[1].click();
  await page.waitForTimeout(2000);
  await page.screenshot({ path: out + '/viewer_log.png' });
  await browser.close();
})();
