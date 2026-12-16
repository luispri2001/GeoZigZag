// Run with Node.js (>=20), Playwright, and a live-enabled GeoZigZag web server (--enable-live-acquisition).
// Set STUDIO_URL, CHROME_PATH, SCREENSHOT_DIR to override defaults.
const assert = require("node:assert/strict");
const { mkdir } = require("node:fs/promises");
const { join } = require("node:path");
const { test } = require("node:test");
const { chromium } = require("playwright");

const studioUrl = process.env.STUDIO_URL || "http://127.0.0.1:8792/";
const screenshotDir = process.env.SCREENSHOT_DIR;
const chromePath = process.env.CHROME_PATH || "/usr/bin/google-chrome";

test("live guided acquisition workflow renders progressive canvas, guidance, health lights and responsive layout", async () => {
  const browser = await chromium.launch({
    executablePath: chromePath,
    headless: true,
    args: ["--no-sandbox", "--disable-dev-shm-usage"],
  });

  const consoleErrors = [];
  const pageErrors = [];
  try {
    const context = await browser.newContext({ viewport: { width: 1440, height: 900 } });
    const page = await context.newPage();
    page.on("console", msg => {
      if (msg.type() === "error") consoleErrors.push(msg.text());
    });
    page.on("pageerror", err => pageErrors.push(String(err)));

    await page.goto(studioUrl, { waitUntil: "networkidle" });

    // Confirm live acquisition is enabled on this server
    const caps = await page.evaluate(async () => (await fetch("/api/phase2/live/capabilities")).json());
    assert.equal(caps.enabled, true, "Expected live capabilities enabled");
    assert.equal(caps.mission_approved, false);

    await page.locator("#coverageTab").click();
    await page.locator("#surveyTab").click();
    await page.waitForFunction(() => {
      const btn = document.getElementById("phase2LiveSurvey");
      return btn && !btn.disabled;
    });
    await page.locator("#phase2LiveSurvey").click();

    await assert.doesNotReject(page.locator("#liveAcquisitionPanel").waitFor({ state: "visible", timeout: 5000 }));
    assert.equal(await page.locator("#metricWorkspace").isVisible(), true);
    assert.equal(await page.locator("#liveMetricBanner").isVisible(), true);

    // Select a real recording (prefer Straight if available)
    await page.locator("#liveRecordingSelect option").nth(1).waitFor({ state: "attached", timeout: 10000 });
    const recValue = await page.evaluate(() => {
      const sel = document.getElementById("liveRecordingSelect");
      const opts = [...sel.options].filter(o => o.value);
      const pref = opts.find(o => /straight/i.test(o.textContent)) || opts[0];
      return pref ? pref.value : "";
    });
    assert.ok(recValue, "Expected at least one recording for 1x replay E2E test");
    await page.locator("#liveRecordingSelect").selectOption(recValue);
    await page.locator("#livePlaybackRate").selectOption("1.0");
    await page.locator("#liveUpdateInterval").selectOption("1.0");
    await page.locator(".live-meta-details summary").click();
    await page.locator("#liveMetaField").fill("Browser E2E Parcel");
    await page.locator("#liveMetaOperator").fill("Operator");
    await page.locator("#liveMetaCrop").fill("Vineyard");

    await page.locator("#liveStartBtn").click();
    await page.locator("#liveSaveMetaBtn").click();

    // Wait for progressive frames & guidance updates on real 1.0x replay
    await page.waitForFunction(() => {
      const obsDots = document.querySelectorAll("#metricSvg circle").length;
      const trajLines = document.querySelectorAll("#metricSvg polyline").length;
      const headline = document.getElementById("liveGuidanceHeadline")?.textContent || "";
      return obsDots > 3 && trajLines >= 1 && headline.length > 0;
    }, { timeout: 25000 });

    // Allow enough time at 1.0x for Phase 2.9 convergence + checklist + health lights
    await page.waitForTimeout(4500);

    const desktopCheck = await page.evaluate(() => {
      const panel = document.getElementById("surveyPanel");
      const pr = panel.getBoundingClientRect();
      const bannerRect = document.getElementById("liveMetricBanner").getBoundingClientRect();
      const svgWrapRect = document.querySelector("#metricWorkspace .metric-svg-wrap").getBoundingClientRect();
      const badInputs = [...panel.querySelectorAll("input, select, button")]
        .filter(el => el.offsetParent !== null)
        .filter(el => {
          const r = el.getBoundingClientRect();
          return r.right > pr.right + 2 || r.left < pr.left - 2;
        }).length;
      return {
        overflowX: document.documentElement.scrollWidth > window.innerWidth + 1,
        badInputs,
        bannerHeight: bannerRect.height,
        bannerAboveSvg: bannerRect.bottom <= svgWrapRect.top + 2,
        headline: document.getElementById("liveGuidanceHeadline")?.textContent || "",
        p29: document.getElementById("liveGuidanceCode")?.textContent || "",
        banner: document.getElementById("liveMetricBanner")?.textContent || "",
        checklistCount: document.querySelectorAll("#liveChecklist .live-check-item").length,
        lightCount: document.querySelectorAll("#liveHealthLights .live-light").length,
      };
    });
    assert.equal(desktopCheck.overflowX, false, "Unexpected desktop horizontal overflow");
    assert.equal(desktopCheck.badInputs, 0, "Panel controls overflow container on desktop");
    assert.ok(desktopCheck.bannerHeight >= 24 && desktopCheck.bannerAboveSvg, `Live metric banner must be visible above SVG, got height=${desktopCheck.bannerHeight}, above=${desktopCheck.bannerAboveSvg}`);
    assert.ok(desktopCheck.checklistCount >= 5, "Missing info checklist should render");
    assert.equal(desktopCheck.lightCount, 4, "Four health traffic lights should render");
    assert.ok(desktopCheck.p29.includes("Phase 2.9"), `Expected Phase 2.9 status badge, got: ${desktopCheck.p29}`);

    // Test pause & resume controls while replay runs (if still running)
    if (await page.locator("#livePauseBtn").isEnabled()) {
      await page.locator("#livePauseBtn").click();
      await page.waitForFunction(() => document.getElementById("livePauseBtn")?.textContent === "Resume", { timeout: 5000 });
      await page.locator("#livePauseBtn").click();
    }

    if (screenshotDir) {
      await page.evaluate(() => {
        const sc = document.querySelector("#planningSettings .scroll");
        if (sc) sc.scrollTop = 0;
      });
      await page.waitForTimeout(150);
      await mkdir(screenshotDir, { recursive: true });
      await page.screenshot({ path: join(screenshotDir, "live_acquisition_desktop.png"), fullPage: false });
    }

    // Mobile responsive check (390x844)
    await page.setViewportSize({ width: 390, height: 844 });
    await page.waitForTimeout(300);
    const mobileCheck = await page.evaluate(() => {
      const panel = document.getElementById("surveyPanel");
      const pr = panel.getBoundingClientRect();
      const bannerRect = document.getElementById("liveMetricBanner").getBoundingClientRect();
      const svgWrapRect = document.querySelector("#metricWorkspace .metric-svg-wrap").getBoundingClientRect();
      const legendRect = document.querySelector("#metricWorkspace .metric-legend-row").getBoundingClientRect();
      const badInputs = [...panel.querySelectorAll("input, select, button")]
        .filter(el => el.offsetParent !== null)
        .filter(el => {
          const r = el.getBoundingClientRect();
          return r.right > pr.right + 2 || r.left < pr.left - 2;
        }).length;
      return {
        overflowX: document.documentElement.scrollWidth > window.innerWidth + 1,
        badInputs,
        bannerAboveSvg: bannerRect.bottom <= svgWrapRect.top + 2,
        svgAboveLegend: svgWrapRect.bottom <= legendRect.top + 2,
        svgHeight: svgWrapRect.height,
      };
    });
    assert.equal(mobileCheck.overflowX, false, "Unexpected mobile horizontal overflow");
    assert.equal(mobileCheck.badInputs, 0, "Live panel controls overflow container on mobile (390px)");
    assert.ok(
      mobileCheck.bannerAboveSvg && mobileCheck.svgAboveLegend && mobileCheck.svgHeight >= 120,
      `Mobile metric canvas layout invalid: ${JSON.stringify(mobileCheck)}`,
    );

    if (screenshotDir) {
      await page.screenshot({ path: join(screenshotDir, "live_acquisition_mobile.png"), fullPage: true });
    }

    // Clean stop + switching back to Import preserves workflow
    if (await page.locator("#liveStopBtn").isEnabled()) {
      await page.locator("#liveStopBtn").click();
      await page.waitForFunction(() => !document.getElementById("liveStopBtn")?.disabled, { timeout: 8000 }).catch(() => {});
    }
    await page.locator("#phase2ImportMode").click();
    assert.equal(await page.locator("#liveAcquisitionPanel").isVisible(), false);
    assert.equal(await page.locator("#phase2RecordingSelect").isVisible(), true);

    assert.deepEqual(consoleErrors, [], `Browser console errors: ${consoleErrors.join("; ")}`);
    assert.deepEqual(pageErrors, [], `Uncaught page errors: ${pageErrors.join("; ")}`);
  } finally {
    await browser.close();
  }
});
