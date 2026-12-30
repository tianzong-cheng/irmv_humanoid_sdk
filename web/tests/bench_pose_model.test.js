import assert from 'node:assert/strict';
import test from 'node:test';

import { Project } from '../src/bench_pose_canvas.js';
import { BenchPoseView } from '../src/bench_pose.js';

import {
  BuildPoseModel,
  ComputePose,
  SelectPoseMeasurements,
} from '../src/bench_pose_model.js';

test('bench camera preserves handedness from above the front-left side', () => {
  const forward = Project([1, 0, 0]);
  const left = Project([0, 1, 0]);
  const up = Project([0, 0, 1]);
  // The camera is on the positive X, Y and Z side of the robot.
  assert.ok(forward.depth > 0 && left.depth > 0 && up.depth > 0);
  assert.ok(up.y < 0);
  // Canvas Y grows downward. X cross Y must point along positive Z.
  const area = forward.y * left.x - forward.x * left.y;
  assert.ok(Math.abs(area - up.depth) < 1e-12);
});

const URDF = {
  robot_name: 'bench-mini',
  root_link: 'base_link',
  links: [
    { name: 'base_link', visuals: [] },
    { name: 'hip_link', visuals: [] },
    { name: 'knee_link', visuals: [] },
  ],
  joints: [
    {
      name: 'left_hip',
      type: 'revolute',
      parent: 'base_link',
      child: 'hip_link',
      origin: { xyz: [0, 0, 0.1], rpy: [0, 0, 0] },
      axis: [0, 1, 0],
      limit: { lower: -1, upper: 1 },
    },
    {
      name: 'left_knee',
      type: 'continuous',
      parent: 'hip_link',
      child: 'knee_link',
      origin: { xyz: [0, 0, -0.2], rpy: [0, 0, 0] },
      axis: [0, 1, 0],
      limit: null,
    },
  ],
  assets: [],
};

const IMU_META = {
  orientation_rpy: {
    order: 'roll,pitch,yaw',
    unit: 'rad',
    axis_frame: 'base_link',
  },
};

function sample(overrides = {}) {
  return {
    measured_q: [0, 0],
    joint_valid: [true, true],
    imu_valid: true,
    imu_orientation_rpy: [0, 0, 0],
    ...overrides,
  };
}

function near(actual, expected, tolerance = 1e-9) {
  assert.ok(
    Math.abs(actual - expected) <= tolerance,
    `${actual} is not within ${tolerance} of ${expected}`,
  );
}

function position(pose, link) {
  return pose.transforms.get(link).position;
}

test('maps every measured joint to exactly one URDF joint', () => {
  const built = BuildPoseModel(URDF, ['left_hip', 'left_knee']);
  assert.equal(built.ok, true);
  assert.deepEqual(built.model.jointOrder, ['left_hip', 'left_knee']);
});

test('refuses a runtime joint that has no URDF joint', () => {
  const built = BuildPoseModel(URDF, ['left_hip', 'right_knee']);
  assert.equal(built.ok, false);
  assert.match(built.error, /right_knee/);
});

test('refuses a movable URDF joint with no measurement', () => {
  const built = BuildPoseModel(URDF, ['left_hip']);
  assert.equal(built.ok, false);
  assert.match(built.error, /left_knee/);
});

test('applies the measured angle through the URDF joint origin and axis', () => {
  const built = BuildPoseModel(URDF, ['left_hip', 'left_knee']);
  const pose = ComputePose(
    built.model,
    sample({ measured_q: [Math.PI / 2, 0] }),
    IMU_META,
  );
  assert.equal(pose.ok, true);
  near(position(pose, 'hip_link')[2], 0.1);
  near(position(pose, 'knee_link')[0], -0.2);
  near(position(pose, 'knee_link')[2], 0.1);
});

test('never fills a missing measurement with zero', () => {
  const built = BuildPoseModel(URDF, ['left_hip', 'left_knee']);
  const invalid = ComputePose(
    built.model,
    sample({ joint_valid: [true, false] }),
    IMU_META,
  );
  assert.equal(invalid.ok, false);
  assert.match(invalid.error, /left_knee/);
  const missing = ComputePose(
    built.model,
    sample({ measured_q: [0] }),
    IMU_META,
  );
  assert.equal(missing.ok, false);
});

test('requires a known and valid IMU frame before applying orientation', () => {
  const built = BuildPoseModel(URDF, ['left_hip', 'left_knee']);
  const unknown = ComputePose(built.model, sample(), {
    orientation_rpy: { order: 'roll,pitch,yaw', axis_frame: 'unknown' },
  });
  assert.equal(unknown.ok, false);
  assert.match(unknown.error, /IMU/);
  const invalid = ComputePose(
    built.model,
    sample({ imu_valid: false }),
    IMU_META,
  );
  assert.equal(invalid.ok, false);
});

test('frames the measured IMU orientation through the URDF link chain', () => {
  const built = BuildPoseModel(URDF, ['left_hip', 'left_knee']);
  const pose = ComputePose(
    built.model,
    sample({ imu_orientation_rpy: [0, 0, Math.PI / 2] }),
    IMU_META,
  );
  assert.equal(pose.ok, true);
  const knee = position(pose, 'knee_link');
  near(knee[0], 0);
  near(knee[2], -0.1);
});

test('prefers the SDK-resolved paired pose fields without relabelling AB', () => {
  const selected = SelectPoseMeasurements({
    joints: ['left_ankle_a', 'left_ankle_b'],
    sample: {
      bench_pose_joints: ['left_ankle_pitch', 'left_ankle_roll'],
      bench_pose_measured_q: [0.1, -0.2],
      bench_pose_joint_valid: [true, true],
    },
  });
  assert.equal(selected.ok, true);
  assert.deepEqual(selected.joints, ['left_ankle_pitch', 'left_ankle_roll']);
  assert.deepEqual(selected.measuredQ, [0.1, -0.2]);
  assert.deepEqual(selected.jointValid, [true, true]);
});

test('uses the runtime layout when the recorder marks paired fields absent', () => {
  const selected = SelectPoseMeasurements({
    joints: ['left_hip'],
    sample: {
      measured_q: [0.4],
      joint_valid: [true],
      bench_pose_available: false,
      bench_pose_joints: [],
      bench_pose_measured_q: [],
      bench_pose_joint_valid: [],
    },
  });
  assert.equal(selected.ok, true);
  assert.deepEqual(selected.joints, ['left_hip']);
  assert.deepEqual(selected.measuredQ, [0.4]);
});

test('refuses an incomplete paired pose mapping', () => {
  const selected = SelectPoseMeasurements({
    joints: ['left_hip'],
    sample: {
      bench_pose_joints: ['left_ankle_pitch'],
      bench_pose_measured_q: [0.1],
    },
  });
  assert.equal(selected.ok, false);
  assert.match(selected.error, /paired Bench pose/);
});

test('Real Boot and Fault mark partial chains and keep live angles measured', () => {
  const { model } = BuildPoseModel(URDF, ['left_hip', 'left_knee']);
  const partial = sample({
    backend: 'real',
    measured_q: [0.9, 0.25],
    joint_valid: [false, true],
  });
  for (const execution_state of [0, 4]) {
    const pose = ComputePose(model, { ...partial, execution_state }, IMU_META);
    assert.equal(pose.ok, true);
    assert.deepEqual([...pose.missing], ['left_hip']);
    assert.equal(pose.jointValues.has('left_hip'), false);
    assert.equal(pose.jointValues.get('left_knee'), 0.25);
    near(position(pose, 'knee_link')[0], 0);
    assert.equal(pose.transforms.get('base_link').estimated, false);
    assert.equal(pose.transforms.get('hip_link').estimated, true);
    assert.equal(pose.transforms.get('knee_link').estimated, true);
  }
  for (const overrides of [
    { backend: 'sim' },
    { execution_state: 3 },
    { joint_valid: [false, false] },
    { joint_valid: [null, true] },
    { imu_valid: false },
  ]) {
    const input = { ...partial, execution_state: 4, ...overrides };
    assert.equal(ComputePose(model, input, IMU_META).ok, false);
  }
});

test('Fault view names missing joints, expires and resumes on fresh data', () => {
  const message = { dataset: {} };
  const caption = {};
  const elements = { '#bench-message': message, '#bench-caption': caption };
  const view = new BenchPoseView({
    document: { querySelector: (key) => elements[key] },
  });
  view.urdf = URDF;
  view.canvas = { Draw: () => true, Clear: () => {}, missingMesh: null };
  const snapshot = {
    available: true,
    fresh: true,
    backend: 'real',
    joints: ['left_hip', 'left_knee'],
    imu: IMU_META,
    sample: sample({
      state_seq: '1',
      execution_state: 4,
      output_action: 0,
      joint_valid: [true, false],
    }),
  };
  view.Render(snapshot);
  assert.match(caption.textContent, /Fault/);
  assert.match(message.textContent, /Partial pose.*left_knee/);
  view.Render({ ...snapshot, fresh: false });
  assert.match(message.textContent, /expired.*last partial pose/);
  snapshot.sample.state_seq = '2';
  snapshot.sample.joint_valid = [true, true];
  view.Render(snapshot);
  assert.equal(message.dataset.state, 'ready');
  assert.equal(view.lastPose.missing.size, 0);
});
