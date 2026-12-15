import { test, expect } from '@playwright/test';

const READY = {
  ok: true,
  available: true,
  fresh: true,
  age_ms: 0,
  expires_in_ms: 1000,
  run_id: '1'.repeat(32),
  backend: 'real',
  joints: ['left_hip', 'left_knee'],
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
    bench_key: 'k',
    backend: 'real',
    measured_q: [0.3, -0.4],
    joint_valid: [true, true],
    imu_valid: true,
    imu_orientation_rpy: [0.05, -0.1, 0.2],
  },
};

function state(overrides = {}, sample = {}) {
  return {
    ...READY,
    ...overrides,
    sample: { ...READY.sample, ...sample },
  };
}

async function maintenance(page, payload, { delayMs = 0 } = {}) {
  let calls = 0;
  await page.route('**/api/bench/state', async (route) => {
    calls += 1;
    if (delayMs && calls > 1) {
      await new Promise((resolve) => setTimeout(resolve, delayMs));
    }
    const body = typeof payload === 'function' ? payload(calls) : payload;
    await route.fulfill({ json: body });
  });
  await page.goto('/');
  await expect
    .poll(() => page.evaluate(() => Boolean(globalThis.__workbench?.benchPose)))
    .toBe(true);
  await page.click('#tab-maintenance');
  await expect(page.locator('#page-maintenance')).toBeVisible();
}

async function canvasInk(page) {
  return page.evaluate(() => {
    const canvas = document.querySelector('#bench-canvas');
    if (!canvas || canvas.offsetParent === null) {
      return 0;
    }
    const context = canvas.getContext('2d');
    const data = context.getImageData(0, 0, canvas.width, canvas.height).data;
    let ink = 0;
    for (let index = 3; index < data.length; index += 4) {
      if (data[index] !== 0) {
        ink += 1;
      }
    }
    return ink;
  });
}

test('shows the empty stage when no current runtime is available', async ({
  page,
}) => {
  await maintenance(page, {
    ok: true,
    available: false,
    reason: 'No current runtime is publishing telemetry.',
  });
  await expect(page.locator('#bench-message')).toContainText(
    'No current runtime',
  );
  await expect(page.locator('#bench-stage')).toBeVisible();
  await expect(page.locator('#bench-stage')).toHaveClass(/is-stale/);
  expect(await canvasInk(page)).toBe(0);
});

test('renders a fresh Real ZeroTorque pose without a prompt box', async ({
  page,
}) => {
  await maintenance(
    page,
    state({}, { execution_state: 1, output_action: 0, bench_ready: false }),
  );
  await expect(page.locator('#bench-prompt')).toHaveCount(0);
  await expect(page.locator('#bench-caption')).toContainText(
    'Real · ZeroTorque / ZeroTorque',
  );
  await expect(page.locator('#bench-caption')).toContainText('Sample 0.001 s');
  await expect(page.locator('#bench-stage')).toBeVisible();
  await expect.poll(() => canvasInk(page)).toBeGreaterThan(200);
  await expect(
    page.locator('#page-maintenance button, #page-maintenance input'),
  ).toHaveCount(0);
});

test('renders a fresh Bench sample with a mapped pose', async ({ page }) => {
  await maintenance(page, state());
  await expect(page.locator('#bench-message')).toContainText('Measured angles');
  await expect(page.locator('#bench-stage')).toBeVisible();
  await expect(page.locator('#bench-caption')).toContainText('Sample 0.001 s');
  await expect.poll(() => canvasInk(page)).toBeGreaterThan(200);
  await expect
    .poll(() =>
      page.evaluate(
        () => globalThis.__workbench.benchPose.canvas?.drawnMeshTriangles ?? 0,
      ),
    )
    .toBeGreaterThan(0);
});

test('draws a horizontal ground reference beneath the robot', async ({
  page,
}) => {
  await maintenance(page, state());
  await expect.poll(() => canvasInk(page)).toBeGreaterThan(200);
  const ground = await page.evaluate(() => {
    const pose = globalThis.__workbench.benchPose.lastPose;
    let minZ = Infinity;
    for (const transform of pose.transforms.values()) {
      minZ = Math.min(minZ, transform.position[2]);
    }
    return {
      ...globalThis.__workbench.benchPose.canvas.lastGround,
      minZ,
    };
  });
  expect(ground.center).toHaveLength(3);
  expect(ground.center.every(Number.isFinite)).toBe(true);
  expect(ground.halfExtent).toBeGreaterThan(0.1);
  expect(ground.center[2]).toBeLessThanOrEqual(ground.minZ);
});

test('polls at 10 Hz without repainting the same measured sample', async ({
  page,
}) => {
  let calls = 0;
  let sequence = 11;
  await page.clock.install();
  await page.route('**/api/bench/state', (route) => {
    calls += 1;
    return route.fulfill({
      json: state({}, { state_seq: String(sequence) }),
    });
  });
  await page.goto('/');
  await expect
    .poll(() => page.evaluate(() => Boolean(globalThis.__workbench?.benchPose)))
    .toBe(true);
  await page.clock.pauseAt(new Date(Date.now() + 1000));
  await page.locator('#tab-maintenance').evaluate((element) => element.click());
  const caption = page.locator('#bench-caption');
  await expect(caption).toContainText('Sample 0.001 s');
  await page.evaluate(() => {
    const canvas = globalThis.__workbench.benchPose.canvas;
    const draw = canvas.Draw.bind(canvas);
    globalThis.draws = 0;
    canvas.Draw = (...args) => {
      globalThis.draws += 1;
      return draw(...args);
    };
  });
  expect(calls).toBe(1);
  await page.clock.runFor(99);
  expect(calls).toBe(1);
  await page.clock.runFor(1);
  await expect.poll(() => calls).toBe(2);
  expect(await page.evaluate(() => globalThis.draws)).toBe(0);
  sequence = 12;
  await page.clock.runFor(100);
  await expect.poll(() => calls).toBe(3);
  await expect.poll(() => page.evaluate(() => globalThis.draws)).toBe(1);
});

test('can switch to Experiment while the mesh worker is still loading', async ({
  page,
}) => {
  await page.route('**/src/bench_mesh_worker.js', (route) =>
    route.fulfill({
      contentType: 'text/javascript',
      body: `
        self.onmessage = () => console.log('bench mesh load started');
      `,
    }),
  );
  const started = page.waitForEvent('console', {
    predicate: (message) => message.text() === 'bench mesh load started',
    timeout: 5000,
  });
  await maintenance(page, state());
  await started;
  await page.locator('#tab-workbench').click({ timeout: 1000 });
  await expect(page.locator('#page-workbench')).toBeVisible();
});

test('draws and labels the measured skeleton when WebGL is unavailable', async ({
  page,
}) => {
  await page.addInitScript(() => {
    const getContext = HTMLCanvasElement.prototype.getContext;
    HTMLCanvasElement.prototype.getContext = function (kind, ...options) {
      return kind.startsWith('webgl') || kind === 'experimental-webgl'
        ? null
        : getContext.call(this, kind, ...options);
    };
  });
  await maintenance(page, state());
  await expect(page.locator('#bench-caption')).toContainText('Skeleton only');
  await expect.poll(() => canvasInk(page)).toBeGreaterThan(200);
});

test('renders measured poses in every Real mode without standby evidence', async ({
  page,
}) => {
  let sample = { execution_state: 0, output_action: 0, bench_ready: false };
  await maintenance(page, () => state({}, sample));
  for (const [execution_state, output_action, mode] of [
    [0, 0, 'Boot'],
    [2, 1, 'Damping'],
    [3, 2, 'Tracking'],
    [4, 0, 'Fault'],
    [5, 3, 'Bench'],
  ]) {
    sample = {
      ...sample,
      state_seq: String(100 + execution_state),
      execution_state,
      output_action,
    };
    await expect(page.locator('#bench-caption')).toContainText(mode);
    await expect(page.locator('#bench-stage')).not.toHaveClass(/is-stale/);
    expect(await canvasInk(page)).toBeGreaterThan(200);
  }
  await expect(page.locator('#bench-message')).toContainText(
    'Waiting for every configured axis',
  );
});

test('renders a fresh Sim sample in every mode with a simulation label', async ({
  page,
}) => {
  let sample = {
    backend: 'sim',
    execution_state: 2,
    output_action: 1,
    bench_ready: false,
  };
  await maintenance(page, () => state({ backend: 'sim' }, sample));
  for (const [execution_state, output_action, mode] of [
    [0, 0, 'Boot'],
    [2, 1, 'Damping'],
    [3, 2, 'Tracking'],
    [4, 0, 'Fault'],
    [5, 3, 'Bench'],
  ]) {
    sample = {
      ...sample,
      state_seq: String(100 + execution_state),
      execution_state,
      output_action,
      backend: 'sim',
    };
    await expect(page.locator('#bench-caption')).toContainText('Sim');
    await expect(page.locator('#bench-caption')).toContainText(mode);
    await expect(page.locator('#bench-stage')).not.toHaveClass(/is-stale/);
    expect(await canvasInk(page)).toBeGreaterThan(200);
  }
  await expect(page.locator('#bench-message')).toContainText(
    'simulated backend',
  );
});

test('renders a fresh Sim ZeroTorque pose without a prompt box', async ({
  page,
}) => {
  await maintenance(
    page,
    state(
      { backend: 'sim' },
      {
        backend: 'sim',
        execution_state: 1,
        output_action: 0,
        bench_ready: false,
      },
    ),
  );
  await expect(page.locator('#bench-prompt')).toHaveCount(0);
  await expect(page.locator('#bench-message')).toContainText(
    'simulation sample',
  );
  await expect(page.locator('#bench-caption')).toContainText('Sim');
  await expect(page.locator('#bench-caption')).toContainText('Sample 0.001 s');
  await expect.poll(() => canvasInk(page)).toBeGreaterThan(200);
});

test('refuses a Fake runtime instead of drawing measurements', async ({
  page,
}) => {
  await maintenance(page, state({ backend: 'fake' }, { backend: 'fake' }));
  await expect(page.locator('#bench-message')).toContainText(
    'requires a Real or Sim runtime',
  );
  await expect(page.locator('#bench-stage')).toHaveClass(/is-stale/);
  expect(await canvasInk(page)).toBe(0);
});

test('greys and labels a stale Sim last pose', async ({ page }) => {
  let current = state({ backend: 'sim' }, { backend: 'sim' });
  await maintenance(page, () => current);
  await expect.poll(() => canvasInk(page)).toBeGreaterThan(200);

  current = state(
    {
      backend: 'sim',
      fresh: false,
      expires_in_ms: 0,
      stale_reason: 'The simulation sample belongs to a different boot.',
    },
    { backend: 'sim' },
  );
  await expect(page.locator('#bench-message')).toContainText('different boot');
  await expect(page.locator('#bench-message')).toContainText(
    'Showing the last valid pose',
  );
  await expect(page.locator('#bench-stage')).toHaveClass(/is-stale/);
  expect(await canvasInk(page)).toBeGreaterThan(200);
});

test('greys the last pose on data loss and clears it on a new run', async ({
  page,
}) => {
  let current = state();
  await maintenance(page, () => current);
  await expect.poll(() => canvasInk(page)).toBeGreaterThan(200);

  current = state({}, { joint_valid: [false, true] });
  await expect(page.locator('#bench-stage')).toHaveClass(/is-stale/);
  expect(await canvasInk(page)).toBeGreaterThan(200);

  current = { available: false, reason: 'No current runtime' };
  await expect(page.locator('#bench-message')).toContainText(
    'Showing the last valid pose',
  );
  await expect(page.locator('#bench-stage')).toHaveClass(/is-stale/);
  expect(await canvasInk(page)).toBeGreaterThan(200);

  current = state({ run_id: '2'.repeat(32) }, { imu_valid: false });
  await expect(page.locator('#bench-message')).toContainText('IMU');
  expect(await canvasInk(page)).toBe(0);
});

test('refuses to apply an unresolved IMU frame', async ({ page }) => {
  await maintenance(
    page,
    state(
      {
        imu: {
          orientation_rpy: {
            order: 'roll,pitch,yaw',
            axis_frame: 'unknown',
          },
        },
      },
      {},
    ),
  );
  await expect(page.locator('#bench-message')).toContainText(
    'IMU orientation frame',
  );
  await expect(page.locator('#bench-stage')).toBeVisible();
  await expect(page.locator('#bench-stage')).toHaveClass(/is-stale/);
});

test('rotates the measured pose and mesh about the URDF joint axis', async ({
  page,
}) => {
  let q = 0;
  await page.route('**/api/bench/state', (route) =>
    route.fulfill({
      json: state(
        {},
        {
          state_seq: q === 0 ? '11' : '12',
          measured_q: [q, 0],
          imu_orientation_rpy: [0, 0, 0],
        },
      ),
    }),
  );
  await page.goto('/');
  await expect
    .poll(() => page.evaluate(() => Boolean(globalThis.__workbench?.benchPose)))
    .toBe(true);
  await page.click('#tab-maintenance');
  await expect(page.locator('#bench-message')).toContainText('Measured angles');
  const first = await page.evaluate(() =>
    globalThis.__workbench.benchPose.lastPose.transforms
      .get('knee_link')
      .position.slice(),
  );
  q = Math.PI / 2;
  await expect
    .poll(() =>
      page.evaluate(
        () =>
          globalThis.__workbench.benchPose.lastPose.transforms.get('knee_link')
            .position[0],
      ),
    )
    .toBeLessThan(first[0] - 0.1);
  await expect
    .poll(() =>
      page.evaluate(
        () => globalThis.__workbench.benchPose.canvas?.drawnMeshTriangles ?? 0,
      ),
    )
    .toBeGreaterThan(0);
});

test('a slow URDF load cannot revive an expired sample', async ({ page }) => {
  let calls = 0;
  await page.route('**/api/bench/state', async (route) => {
    calls += 1;
    if (calls > 1) {
      await new Promise((resolve) => setTimeout(resolve, 3000));
    }
    await route.fulfill({ json: state() });
  });
  await page.route('**/api/bench/urdf', async (route) => {
    await new Promise((resolve) => setTimeout(resolve, 1500));
    await route.continue();
  });
  await page.goto('/');
  await expect
    .poll(() => page.evaluate(() => Boolean(globalThis.__workbench?.benchPose)))
    .toBe(true);
  await page.click('#tab-maintenance');
  await expect(page.locator('#bench-message')).toContainText(
    'Telemetry expired',
    { timeout: 4000 },
  );
  await page.waitForTimeout(1200);
  await expect(page.locator('#bench-message')).toContainText(
    'Telemetry expired',
  );
  await expect(page.locator('#bench-stage')).toHaveClass(/is-stale/);
});

test('keeps an explicit mapping failure stable across polls', async ({
  page,
}) => {
  const errors = [];
  page.on('pageerror', (error) => errors.push(error.message));
  await maintenance(
    page,
    state(
      { joints: ['missing_joint'] },
      { measured_q: [0.2], joint_valid: [true] },
    ),
  );
  await expect(page.locator('#bench-message')).toContainText('missing_joint');
  await page.waitForTimeout(800);
  await expect(page.locator('#bench-message')).toContainText('missing_joint');
  await expect(page.locator('#bench-stage')).toHaveClass(/is-stale/);
  expect(errors).toEqual([]);
});

test('greys the view when freshness expires even if the request hangs', async ({
  page,
}) => {
  await maintenance(page, state(), { delayMs: 2500 });
  await expect(page.locator('#bench-message')).toContainText('Measured angles');
  await expect(page.locator('#bench-stage')).not.toHaveClass(/is-stale/);
  await expect(page.locator('#bench-message')).toContainText(
    'Telemetry expired',
    { timeout: 4000 },
  );
  await expect(page.locator('#bench-stage')).toHaveClass(/is-stale/);
});

test('stops telemetry polling and drawing after leaving Bench maintenance', async ({
  page,
}) => {
  await maintenance(page, state());
  await expect.poll(() => canvasInk(page)).toBeGreaterThan(200);
  await page.evaluate(() => {
    const canvas = globalThis.__workbench.benchPose.canvas;
    const draw = canvas.Draw.bind(canvas);
    globalThis.drawsAfterLeave = 0;
    canvas.Draw = (...args) => {
      globalThis.drawsAfterLeave += 1;
      return draw(...args);
    };
  });
  await page.click('#tab-workbench');
  await expect(page.locator('#page-workbench')).toBeVisible();
  // One frame already in flight at the click may finish; nothing new may start.
  await page.waitForTimeout(100);
  await page.evaluate(() => {
    globalThis.drawsAfterLeave = 0;
  });
  await page.waitForTimeout(400);
  expect(
    await page.evaluate(() => globalThis.__workbench.benchPose.active),
  ).toBe(false);
  expect(await page.evaluate(() => globalThis.drawsAfterLeave)).toBe(0);
});
