import { expect, test } from '@playwright/test';
import { execFileSync } from 'node:child_process';
import path from 'node:path';
import { fileURLToPath } from 'node:url';

const HERE = path.dirname(fileURLToPath(import.meta.url));
const REPO = path.resolve(HERE, '..', '..', '..');
const FIXTURES = path.join(REPO, 'build', 'web-e2e-fixtures');
const LIVE_SOCKET = path.join(FIXTURES, 'data', 'live.sock');
const PARALLEL_RUN = path.join(FIXTURES, 'records', 'run_web_parallel');
const ACTUATOR = 'parallel/ankle/actuator/ankle_motor_a/position';
const LOGICAL = 'parallel/ankle/logical_joint/ankle_pitch/velocity';
const LOGICAL_POSITION = 'parallel/ankle/logical_joint/ankle_pitch/position';
const ROTOR_A_POSITION = 'parallel/ankle/rotor/ankle_motor_a/position_rad';
const ROTOR_B_CURRENT = 'parallel/ankle/rotor/ankle_motor_b/current_a';

test.describe.configure({ mode: 'serial' });

async function ready(page) {
  await expect
    .poll(() =>
      page.evaluate(() => Boolean(globalThis.__workbench?.catalogTimer)),
    )
    .toBe(true);
}

async function openRun(page, name) {
  await ready(page);
  if (!(await page.locator('#experiment-browser').isVisible())) {
    await page.click('#experiment-picker-toggle');
  }
  await page.fill('#run-search', name);
  const item = page
    .locator('#run-list .run-item')
    .filter({
      has: page.locator('.run-name', { hasText: new RegExp(`^${name}$`) }),
    })
    .first();
  await expect(item).toBeVisible();
  await item.locator('button').click();
  await expect(page.locator('#experiment-browser')).toBeHidden();
  await expect(page.locator('#run-title')).toHaveText(name);
}

async function chartId(page) {
  return page.evaluate(
    () => document.querySelector('.chart')?.dataset.chartId ?? null,
  );
}

async function drop(page, signalId, targetChartId = null) {
  return page.evaluate(
    ({ signalId, targetChartId }) => {
      const signal = [...document.querySelectorAll('.signal')].find(
        (item) => item.dataset.signalId === signalId,
      );
      const target = targetChartId
        ? document.querySelector(
            `.chart-body[data-chart-id="${targetChartId}"]`,
          )
        : document.querySelector('#dock-root .workspace-empty');
      if (!signal || !target) {
        return { ok: false, signal: Boolean(signal), target: Boolean(target) };
      }
      const data = new DataTransfer();
      signal.dispatchEvent(
        new DragEvent('dragstart', { bubbles: true, dataTransfer: data }),
      );
      const box = target.getBoundingClientRect();
      const event = {
        bubbles: true,
        dataTransfer: data,
        clientX: targetChartId ? box.left + box.width / 2 : box.left + 20,
        clientY: targetChartId ? box.top + box.height / 2 : box.top + 20,
      };
      target.dispatchEvent(new DragEvent('dragover', event));
      target.dispatchEvent(new DragEvent('drop', event));
      return { ok: true };
    },
    { signalId, targetChartId },
  );
}

test.describe('parallel joint feedback', () => {
  test('groups both sides with the same fields, units and sources', async ({
    page,
  }) => {
    await page.goto('/');
    await openRun(page, 'run_web_parallel');
    const binding = page.locator('.signal-group[data-binding="ankle"]');
    await expect(binding).toHaveCount(1);
    await expect(binding.locator('h3')).toContainText('ankle');
    await expect(binding.locator('h3')).toContainText('Direct motor control');
    const subgroups = binding.locator('.signal-subgroup');
    await expect(subgroups).toHaveCount(2);
    await expect(subgroups.nth(0).locator('h4')).toHaveText('Direct motors');
    await expect(subgroups.nth(1).locator('h4')).toHaveText('Logical joints');
    const axes = binding.locator('.signal-axis');
    await expect(axes).toHaveCount(4);
    expect(await axes.locator('.signal-axis-name').allTextContents()).toEqual([
      'ankle_motor_a',
      'ankle_motor_b',
      'ankle_roll',
      'ankle_pitch',
    ]);
    for (const subgroup of [0, 1]) {
      const units = await subgroups
        .nth(subgroup)
        .locator('.signal-axis > .signal .signal-unit')
        .allTextContents();
      expect(units).toEqual(['rad', 'rad_s', 'Nm', 'rad', 'rad_s', 'Nm']);
    }
    const motorA = axes.nth(0);
    await expect(motorA.locator(':scope > .signal')).toHaveCount(3);
    const rotorDetails = motorA.locator('.signal-details');
    await expect(rotorDetails).toHaveCount(1);
    await expect(rotorDetails.locator('summary')).toContainText(
      'Raw rotor details',
    );
    await expect(rotorDetails.locator('summary')).toContainText(
      'Real feedback',
    );
    await expect(rotorDetails.locator('.signal')).toHaveCount(3);
    expect(
      await rotorDetails.locator('.signal-unit').allTextContents(),
    ).toEqual(['rad', 'rad_s', 'A']);
    await rotorDetails.locator('summary').click();
    await expect(rotorDetails).toHaveAttribute('open', '');
    await expect(axes.nth(2).locator(':scope > .signal')).toHaveCount(3);
    await expect(axes.nth(2).locator('.signal-details')).toHaveCount(0);
    await expect(subgroups.nth(0).locator('.axis-source').first()).toHaveText(
      'Real feedback',
    );
    await expect(subgroups.nth(1).locator('.axis-source').first()).toHaveText(
      'SDK-derived',
    );
    const derivedTorque = subgroups
      .nth(1)
      .locator('.signal')
      .filter({ hasText: 'feedback torque' })
      .first();
    await expect(derivedTorque).toHaveAttribute('title', /estimated/);
    await expect(derivedTorque).toHaveAttribute(
      'title',
      /not a measured torque/,
    );
    const ids = await page
      .locator('.signal-axis > .signal[data-signal-id^="parallel/"]')
      .evaluateAll((items) => items.map((item) => item.dataset.signalId));
    expect(ids).toHaveLength(12);
    expect(ids.some((id) => /rotor|raw/.test(id))).toBe(false);
    const detailIds = await page
      .locator('.signal-details .signal[data-signal-id^="parallel/"]')
      .evaluateAll((items) => items.map((item) => item.dataset.signalId));
    expect(detailIds).toHaveLength(6);
    expect(detailIds).toContain(ROTOR_A_POSITION);
  });

  test('plots available rotor detail and leaves an absent rotor unpublished', async ({
    page,
  }) => {
    await page.goto('/');
    await openRun(page, 'run_web_parallel');
    const motorAxes = page.locator(
      '.signal-group[data-binding="ankle"] .signal-subgroup[data-side="actuator"] .signal-axis',
    );
    for (let axis = 0; axis < 2; axis += 1) {
      const details = motorAxes.nth(axis).locator('.signal-details');
      await details.locator('summary').click();
      await expect(details).toHaveAttribute('open', '');
    }
    expect(await drop(page, ROTOR_A_POSITION)).toEqual({ ok: true });
    expect(await drop(page, ROTOR_B_CURRENT, await chartId(page))).toEqual({
      ok: true,
    });
    await expect
      .poll(() => page.evaluate(() => __workbench.series.length))
      .toBe(2);
    const series = await page.evaluate(() =>
      Object.fromEntries(
        __workbench.series.map((entry) => [
          entry.signal.id,
          {
            valid: entry.points.filter((point) => point.valid).length,
            total: entry.points.length,
            units: entry.signal.unit,
            source: entry.signal.feedback_source,
          },
        ]),
      ),
    );
    expect(series[ROTOR_A_POSITION].valid).toBeGreaterThan(0);
    expect(series[ROTOR_A_POSITION].units).toBe('rad');
    expect(series[ROTOR_A_POSITION].source).toBe('real_measured');
    expect(series[ROTOR_B_CURRENT].total).toBe(0);
    expect(series[ROTOR_B_CURRENT].units).toBe('A');
    await expect(page.locator('.chart-legend .legend-item')).toHaveCount(2);
  });

  test('does not match ordinary signals when searching a parallel source', async ({
    page,
  }) => {
    await page.goto('/');
    await openRun(page, 'run_web_a');
    await page.fill('#signal-search', 'source unavailable');
    await expect(page.locator('#signal-tree .signal')).toHaveCount(0);
    await page.fill('#signal-search', 'left_hip');
    await expect(page.locator('#signal-tree .signal').first()).toBeVisible();
    await page.fill('#signal-search', '');
    await expect(page.locator('#signal-tree .signal').first()).toBeVisible();
    await openRun(page, 'run_web_parallel');
    await page.fill('#signal-search', 'rotor current');
    const binding = page.locator('.signal-group[data-binding="ankle"]');
    await expect(binding).toBeVisible();
    await expect(binding.locator('.signal-axis')).toHaveCount(2);
    await expect(binding.locator('.signal-details')).toHaveCount(2);
    await expect(binding.locator('.signal-details .signal')).toHaveCount(2);
  });

  test('logical control keeps the IDs but replaces plotted values and sources', async ({
    page,
  }) => {
    await page.goto('/');
    await openRun(page, 'run_web_parallel');
    expect(await drop(page, ACTUATOR)).toEqual({ ok: true });
    expect(await drop(page, LOGICAL_POSITION, await chartId(page))).toEqual({
      ok: true,
    });
    await expect
      .poll(() => page.evaluate(() => __workbench.series.length))
      .toBe(2);
    const direct = await page.evaluate(() => ({
      values: Object.fromEntries(
        __workbench.series.map((entry) => [
          entry.signal.id,
          entry.points.find((point) => point.valid)?.v ?? null,
        ]),
      ),
      sources: [...document.querySelectorAll('.legend-source')].map(
        (element) => element.textContent,
      ),
    }));
    expect(direct.values[ACTUATOR]).toBeGreaterThan(0.15);
    expect(direct.values[ACTUATOR]).toBeLessThan(0.3);
    expect(direct.values[LOGICAL_POSITION]).toBeGreaterThan(-0.6);
    expect(direct.values[LOGICAL_POSITION]).toBeLessThan(-0.4);
    expect(direct.sources).toEqual(['Real feedback', 'SDK-derived']);
    await openRun(page, 'run_web_parallel_logical');
    await expect(page.locator('.chart')).toHaveCount(0);
    expect(await page.evaluate(() => __workbench.series)).toEqual([]);
    const binding = page.locator('.signal-group[data-binding="ankle"]');
    await expect(binding.locator('h3')).toContainText('Logical joint control');
    await expect(
      binding
        .locator('.signal-subgroup[data-side="actuator"] .axis-source')
        .first(),
    ).toHaveText('SDK-derived');
    await expect(
      binding
        .locator('.signal-subgroup[data-side="logical_joint"] .axis-source')
        .first(),
    ).toHaveText('Real feedback');
    expect(await drop(page, ACTUATOR)).toEqual({ ok: true });
    expect(await drop(page, LOGICAL_POSITION, await chartId(page))).toEqual({
      ok: true,
    });
    await expect
      .poll(() => page.evaluate(() => __workbench.series.length))
      .toBe(2);
    const logical = await page.evaluate(() => ({
      ids: __workbench.series.map((entry) => entry.signal.id),
      values: Object.fromEntries(
        __workbench.series.map((entry) => [
          entry.signal.id,
          entry.points.find((point) => point.valid)?.v ?? null,
        ]),
      ),
      sources: [...document.querySelectorAll('.legend-source')].map(
        (element) => element.textContent,
      ),
    }));
    expect(logical.ids.sort()).toEqual(Object.keys(direct.values).sort());
    expect(logical.values[ACTUATOR]).toBeGreaterThan(1.1);
    expect(logical.values[ACTUATOR]).toBeLessThan(1.3);
    expect(logical.values[LOGICAL_POSITION]).toBeGreaterThan(1.3);
    expect(logical.values[LOGICAL_POSITION]).toBeLessThan(1.5);
    expect(logical.values[ACTUATOR]).not.toBe(direct.values[ACTUATOR]);
    expect(logical.values[LOGICAL_POSITION]).not.toBe(
      direct.values[LOGICAL_POSITION],
    );
    expect(logical.sources).toEqual(['SDK-derived', 'Real feedback']);
  });

  test('charts one direct motor and one logical signal on one time range', async ({
    page,
  }) => {
    await page.goto('/');
    await openRun(page, 'run_web_parallel');
    expect(await drop(page, ACTUATOR)).toEqual({ ok: true });
    const id = await chartId(page);
    expect(await drop(page, LOGICAL, id)).toEqual({ ok: true });
    await expect(page.locator('.chart-legend .legend-item')).toHaveCount(2);
    const labels = page.locator('.chart-legend .legend-label');
    await expect(labels.nth(0)).toContainText('Direct motor ankle_motor_a');
    await expect(labels.nth(1)).toContainText('Logical joint ankle_pitch');
    await expect(
      page.locator('.chart-legend .legend-source').nth(0),
    ).toHaveText('Real feedback');
    await expect(
      page.locator('.chart-legend .legend-source').nth(1),
    ).toHaveText('SDK-derived');
    await expect(
      page.locator('.chart-legend .legend-item').nth(0),
    ).toHaveAttribute('title', /Measured feedback from the real hardware/);
    await expect(page.locator('.chart-legend .legend-unit').nth(0)).toHaveText(
      'rad',
    );
    await expect(page.locator('.chart-legend .legend-unit').nth(1)).toHaveText(
      'rad_s',
    );
    await expect
      .poll(() =>
        page.evaluate(
          () =>
            __workbench.series.filter(
              (entry) =>
                entry.signal.id ===
                  'parallel/ankle/actuator/ankle_motor_a/position' ||
                entry.signal.id ===
                  'parallel/ankle/logical_joint/ankle_pitch/velocity',
            ).length,
        ),
      )
      .toBe(2);
    const series = await page.evaluate(() => {
      const entries = __workbench.series.filter((entry) =>
        [
          'parallel/ankle/actuator/ankle_motor_a/position',
          'parallel/ankle/logical_joint/ankle_pitch/velocity',
        ].includes(entry.signal.id),
      );
      return {
        ids: entries.map((entry) => entry.signal.id),
        first: entries.map((entry) => String(entry.points[0].t)),
        last: entries.map((entry) => String(entry.points.at(-1).t)),
        invalid: entries[1].points.filter((point) => !point.valid).length,
        units: entries.map((entry) => entry.signal.unit),
        window: [
          String(__workbench.timeWindow.beginUs),
          String(__workbench.timeWindow.endUs),
        ],
      };
    });
    expect(series.ids).toEqual([ACTUATOR, LOGICAL]);
    expect(series.first[0]).toBe(series.first[1]);
    expect(series.last[0]).toBe(series.last[1]);
    expect(series.units).toEqual(['rad', 'rad_s']);
    expect(series.invalid).toBeGreaterThan(0);
    expect(series.window[0].length).toBeGreaterThan(0);
    expect(
      await page.locator('.chart-canvas').evaluate((canvas) => {
        const context = canvas.getContext('2d');
        const data = context.getImageData(
          0,
          0,
          canvas.width,
          canvas.height,
        ).data;
        let ink = 0;
        for (let index = 3; index < data.length; index += 4) {
          if (data[index] !== 0) ink += 1;
        }
        return ink;
      }),
    ).toBeGreaterThan(100);
  });

  test('a run switch clears the old values and source labels', async ({
    page,
  }) => {
    await page.goto('/');
    await openRun(page, 'run_web_parallel');
    await drop(page, ACTUATOR);
    await expect
      .poll(() => page.evaluate(() => __workbench.series.length))
      .toBe(1);
    expect(
      await page.evaluate(() => __workbench.series[0].signal.feedback_source),
    ).toBe('real_measured');
    await openRun(page, 'run_web_a');
    await expect(page.locator('.chart')).toHaveCount(0);
    await expect(
      page.locator('.signal[data-signal-id^="parallel/"]'),
    ).toHaveCount(0);
    await expect(page.locator('.axis-source')).toHaveCount(0);
    expect(await page.evaluate(() => __workbench.series)).toEqual([]);
    expect(
      await page.evaluate(() =>
        __workbench.catalog.some((signal) => signal.binding),
      ),
    ).toBe(false);
    await openRun(page, 'run_web_parallel');
    await expect(
      page.locator('.signal-group[data-binding="ankle"]'),
    ).toBeVisible();
    expect(await page.evaluate(() => __workbench.series)).toEqual([]);
  });

  test('live ticks appear on both traces and committed rows replace them', async ({
    page,
  }) => {
    // Derive the next tick from the run's current committed index so repeated
    // attempts start live-only even after an earlier attempt committed a row.
    const next = JSON.parse(
      execFileSync(
        'python3',
        [
          path.join(HERE, 'commit_live_tick.py'),
          '--run',
          PARALLEL_RUN,
          '--print-next',
        ],
        { encoding: 'utf8' },
      ),
    );
    // The helper emits the exact tick as decimal strings. A JSON number above
    // 2**53 would already be rounded here, so keep both values as strings.
    const futureStart = next.stamp;
    const liveSeq = next.seq;
    expect(typeof futureStart).toBe('string');
    expect(BigInt(futureStart) > 2n ** 53n).toBe(true);
    const liveValue = 0.77;
    const liveLogicalValue = 0.98;
    const send = (args) =>
      execFileSync('python3', [
        path.join(HERE, 'send_live.py'),
        '--socket',
        LIVE_SOCKET,
        '--run',
        PARALLEL_RUN,
        '--parallel',
        ...args,
      ]);
    send([
      '--start',
      futureStart,
      '--count',
      '1',
      '--seq',
      liveSeq,
      '--value',
      String(liveValue),
    ]);
    await page.goto('/');
    await ready(page);
    await expect
      .poll(() =>
        page.evaluate(
          () =>
            __workbench.runs.find((run) => run.name === 'run_web_parallel')
              ?.run_id ?? null,
        ),
      )
      .not.toBeNull();
    const id = await page.evaluate(
      () =>
        __workbench.runs.find((run) => run.name === 'run_web_parallel').run_id,
    );
    await page.evaluate(
      async (runId) => __workbench.LoadRun(runId, undefined, 'live'),
      id,
    );
    await expect(page.locator('#experiment-state')).toContainText('Live');
    await drop(page, ACTUATOR);
    await drop(page, LOGICAL_POSITION, await chartId(page));
    const pointsAt = (stamp, seq) =>
      page.evaluate(
        ({ target, sequence }) =>
          Object.fromEntries(
            __workbench.series.map((entry) => [
              entry.signal.id,
              entry.points.filter(
                (point) => point.t === target && point.seq === sequence,
              ),
            ]),
          ),
        { target: stamp, sequence: seq },
      );
    const waitForTick = async (stamp, seq) => {
      let seen = null;
      await expect
        .poll(async () => {
          seen = await pointsAt(stamp, seq);
          return [ACTUATOR, LOGICAL_POSITION].every(
            (signalId) => seen[signalId]?.length === 1,
          );
        })
        .toBe(true);
      return seen;
    };
    const liveTick = await waitForTick(futureStart, liveSeq);
    expect(liveTick[ACTUATOR]).toHaveLength(1);
    expect(liveTick[ACTUATOR][0].v).toBe(liveValue);
    expect(liveTick[ACTUATOR][0].valid).toBe(true);
    expect(liveTick[LOGICAL_POSITION]).toHaveLength(1);
    expect(liveTick[LOGICAL_POSITION][0].v).toBeCloseTo(liveLogicalValue, 6);
    expect(liveTick[LOGICAL_POSITION][0].valid).toBe(true);
    // The live copy becomes committed with the same stamp and sequence.
    execFileSync('python3', [
      path.join(HERE, 'commit_live_tick.py'),
      '--run',
      PARALLEL_RUN,
      '--stamp',
      futureStart,
      '--seq',
      liveSeq,
    ]);
    const liveCatalog = await page.evaluate(() =>
      __workbench.catalog
        .filter((signal) => signal.binding)
        .map((signal) => [signal.id, signal.unit, signal.feedback_source]),
    );
    await openRun(page, 'run_web_parallel');
    await expect(page.locator('#experiment-state')).toContainText('History');
    const committedTick = await waitForTick(futureStart, liveSeq);
    expect(committedTick[ACTUATOR]).toHaveLength(1);
    expect(committedTick[ACTUATOR][0].v).toBeCloseTo(0.21, 6);
    expect(committedTick[ACTUATOR][0].valid).toBe(true);
    expect(committedTick[LOGICAL_POSITION]).toHaveLength(1);
    expect(committedTick[LOGICAL_POSITION][0].v).toBeCloseTo(-0.49, 6);
    expect(committedTick[LOGICAL_POSITION][0].valid).toBe(true);
    expect(committedTick[ACTUATOR][0].v).not.toBe(liveValue);
    const history = await page.evaluate(() => ({
      ids: __workbench.series.map((entry) => entry.signal.id),
      sources: [...document.querySelectorAll('.legend-source')].map(
        (element) => element.textContent,
      ),
      catalog: __workbench.catalog
        .filter((signal) => signal.binding)
        .map((signal) => [signal.id, signal.unit, signal.feedback_source]),
    }));
    expect(history.ids.sort()).toEqual([ACTUATOR, LOGICAL_POSITION].sort());
    expect(history.sources).toEqual(['Real feedback', 'SDK-derived']);
    expect(history.catalog).toEqual(liveCatalog);
  });

  test('leaves the Bench logical pose semantics unchanged', async ({
    page,
  }) => {
    await page.route('**/api/bench/state', (route) =>
      route.fulfill({
        json: {
          ok: true,
          available: true,
          fresh: true,
          age_ms: 0,
          expires_in_ms: 1000,
          run_id: '1'.repeat(32),
          backend: 'real',
          joints: ['ankle_motor_a', 'ankle_motor_b'],
          imu: {
            orientation_rpy: {
              order: 'roll,pitch,yaw',
              unit: 'rad',
              axis_frame: 'base_link',
            },
          },
          sample: {
            stamp_us: '1000',
            state_seq: '11',
            execution_state: 5,
            output_action: 3,
            bench_ready: true,
            bench_key: 'b',
            backend: 'real',
            measured_q: [0.9, -0.9],
            joint_valid: [true, true],
            bench_pose_joints: ['left_hip', 'left_knee'],
            bench_pose_measured_q: [0.3, -0.4],
            bench_pose_joint_valid: [true, true],
            imu_valid: true,
            imu_orientation_rpy: [0.05, -0.1, 0.2],
          },
        },
      }),
    );
    await page.goto('/');
    await ready(page);
    await page.click('#tab-maintenance');
    await expect(page.locator('#bench-caption')).toContainText(
      'Real · Bench / No drive output',
    );
    await expect(page.locator('#bench-message')).toContainText(
      'Measured angles from the current runtime sample',
    );
    await expect
      .poll(() =>
        page.evaluate(
          () =>
            globalThis.__workbench.benchPose.lastSnapshot?.sample
              .bench_pose_joints?.length ?? 0,
        ),
      )
      .toBe(2);
    await expect
      .poll(() =>
        page.evaluate(() => {
          const values = globalThis.__workbench.benchPose.lastPose?.jointValues;
          return values ? Object.fromEntries(values) : null;
        }),
      )
      .toEqual({ left_hip: 0.3, left_knee: -0.4 });
    await expect
      .poll(() =>
        page.evaluate(() => {
          const canvas = document.querySelector('#bench-canvas');
          const data = canvas
            .getContext('2d')
            .getImageData(0, 0, canvas.width, canvas.height).data;
          let ink = 0;
          for (let index = 3; index < data.length; index += 4) {
            if (data[index] !== 0) ink += 1;
          }
          return ink;
        }),
      )
      .toBeGreaterThan(200);
  });
});
