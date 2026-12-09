import assert from 'node:assert/strict';
import test from 'node:test';

import {
  GroupCatalog,
  IsDerivedSource,
  SourceDetail,
  SourceLabel,
} from '../src/signals.js';
import { SelectPoseMeasurements } from '../src/bench_pose_model.js';

const BINDING = 'ankle group';
const ACTUATORS = ['motor left', 'motor_right'];
const LOGICAL = ['ankle/roll', 'ankle_pitch'];
const FIELDS = [
  ['position', 'rad', 'joint_position'],
  ['velocity', 'rad_s', 'joint_velocity'],
  ['feedback_torque', 'Nm', 'joint_torque'],
];

function parallelSignal(side, axis, field, name, controlSpace, source) {
  const escaped = (value) => encodeURIComponent(value).replaceAll('%20', ' ');
  const label = side === 'actuator' ? 'Direct motor' : 'Logical joint';
  return {
    id: `parallel/${escaped(BINDING)}/${side}/${escaped(name)}/${field}`,
    source: 'runtime',
    joint_name: name,
    field,
    label: `${label} ${name} ${field.replace('_', ' ')}`,
    unit: FIELDS.find(([entry]) => entry === field)[1],
    quantity: FIELDS.find(([entry]) => entry === field)[2],
    value_kind: 'scalar',
    validity: `parallel_${field}`,
    binding: BINDING,
    side,
    axis_index: axis,
    feedback_source: source,
    binding_control_space: controlSpace,
  };
}

const ROTOR_FIELDS = [
  ['position_rad', 'rad', 'rotor_position'],
  ['velocity_rad_s', 'rad_s', 'rotor_velocity'],
  ['current_a', 'A', 'rotor_current'],
];

function rotorSignal(axis, field, name, controlSpace) {
  const unit = ROTOR_FIELDS.find(([entry]) => entry === field);
  return {
    id: `parallel/${BINDING}/rotor/${name}/${field}`,
    source: 'runtime',
    joint_name: name,
    field,
    label: `Direct motor ${name} rotor ${field.replaceAll('_', ' ')}`,
    unit: unit[1],
    quantity: unit[2],
    value_kind: 'scalar',
    validity: 'parallel_rotor_available',
    binding: BINDING,
    side: 'actuator',
    axis_index: axis,
    detail: 'rotor',
    feedback_source: 'real_measured',
    binding_control_space: controlSpace,
  };
}

function parallelCatalog(controlSpace = 'direct_motor') {
  const signals = [];
  for (const [side, names, source] of [
    ['actuator', ACTUATORS, 'real_measured'],
    ['logical_joint', LOGICAL, 'shared_solver_derived'],
  ]) {
    for (const [axis, name] of names.entries()) {
      for (const [field] of FIELDS) {
        signals.push(
          parallelSignal(side, axis, field, name, controlSpace, source),
        );
      }
    }
  }
  return signals;
}

test('groups each binding once with both subgroups in either control mode', () => {
  for (const controlSpace of ['direct_motor', 'logical_joint']) {
    const groups = GroupCatalog(parallelCatalog(controlSpace));
    assert.equal(groups.length, 1, controlSpace);
    const [group] = groups;
    assert.equal(group.kind, 'parallel');
    assert.equal(group.name, BINDING);
    assert.equal(group.controlSpace, controlSpace);
    assert.equal(
      group.controlLabel,
      controlSpace === 'direct_motor'
        ? 'Direct motor control'
        : 'Logical joint control',
    );
    assert.deepEqual(
      group.subgroups.map((subgroup) => subgroup.name),
      ['Direct motors', 'Logical joints'],
    );
    const axes = group.subgroups.flatMap((subgroup) => subgroup.axes);
    assert.deepEqual(
      axes.map((axis) => [axis.side, axis.index, axis.name]),
      [
        ['actuator', 0, ACTUATORS[0]],
        ['actuator', 1, ACTUATORS[1]],
        ['logical_joint', 0, LOGICAL[0]],
        ['logical_joint', 1, LOGICAL[1]],
      ],
    );
    for (const axis of axes) {
      assert.deepEqual(
        axis.signals.map((signal) => [signal.field, signal.unit]),
        FIELDS.map(([field, unit]) => [field, unit]),
      );
      assert.equal(
        axis.sourceLabel,
        axis.side === 'actuator' ? 'Real feedback' : 'SDK-derived',
      );
    }
  }
});

test('keeps raw rotor details below the motor axis, not among its signals', () => {
  const catalog = parallelCatalog();
  for (const [axis, name] of ACTUATORS.entries()) {
    for (const [field, , quantity] of ROTOR_FIELDS) {
      const signal = rotorSignal(axis, field, name, 'direct_motor');
      signal.quantity = quantity;
      catalog.push(signal);
    }
  }
  const [group] = GroupCatalog(catalog);
  for (const [axis, name] of ACTUATORS.entries()) {
    const motor = group.subgroups[0].axes[axis];
    assert.equal(motor.name, name);
    assert.deepEqual(
      motor.signals.map((signal) => signal.field),
      ['position', 'velocity', 'feedback_torque'],
    );
    assert.deepEqual(
      motor.details.map((signal) => [signal.field, signal.unit]),
      ROTOR_FIELDS.map(([field, unit]) => [field, unit]),
    );
    assert.equal(motor.details[0].feedback_source, 'real_measured');
  }
  assert.deepEqual(group.subgroups[1].axes[0].details, []);
});

test('keeps a motor axis when only a rotor detail matches a search', () => {
  const rotor = rotorSignal(0, 'current_a', ACTUATORS[0], 'direct_motor');
  const [group] = GroupCatalog([rotor]);
  assert.equal(group.kind, 'parallel');
  assert.equal(group.subgroups[0].axes.length, 1);
  const [axis] = group.subgroups[0].axes;
  assert.equal(axis.name, ACTUATORS[0]);
  assert.deepEqual(axis.signals, []);
  assert.deepEqual(
    axis.details.map((signal) => [signal.field, signal.unit]),
    [['current_a', 'A']],
  );
  assert.deepEqual(group.subgroups[1].axes, []);
});

test('labels each source and never calls a derived torque measured', () => {
  assert.equal(SourceLabel('real_measured'), 'Real feedback');
  assert.equal(SourceLabel('shared_solver_derived'), 'SDK-derived');
  assert.equal(
    SourceLabel('simulation_engine_feedback'),
    'Simulation engine feedback',
  );
  assert.equal(
    SourceLabel('simulation_engine_solved'),
    'Simulation engine solved',
  );
  assert.equal(SourceLabel(''), 'Source unavailable');
  assert.equal(IsDerivedSource('real_measured'), false);
  assert.equal(IsDerivedSource('shared_solver_derived'), true);
  assert.equal(IsDerivedSource('simulation_engine_solved'), true);
  for (const source of ['shared_solver_derived', 'simulation_engine_solved']) {
    const detail = SourceDetail({
      feedback_source: source,
      field: 'feedback_torque',
    });
    assert.match(detail, /estimate|solved/);
    assert.doesNotMatch(detail, /Measured/);
  }
  assert.match(
    SourceDetail({
      feedback_source: 'simulation_engine_feedback',
      field: 'feedback_torque',
    }),
    /simulated, not measured/,
  );
});

test('keeps ordinary runs grouped by joint and source as before', () => {
  const catalog = [
    {
      id: 'runtime/left_hip/q',
      source: 'runtime',
      joint_name: 'left_hip',
      field: 'q',
      label: 'position target',
      unit: 'rad',
      quantity: 'joint_position',
    },
    {
      id: 'runtime/left_hip/dq',
      source: 'runtime',
      joint_name: 'left_hip',
      field: 'dq',
      label: 'velocity target',
      unit: 'rad_s',
      quantity: 'joint_velocity',
    },
    {
      id: 'runtime//imu_orientation_roll',
      source: 'runtime',
      joint_name: '',
      field: 'imu_orientation_roll',
      label: 'IMU orientation roll',
      unit: 'rad',
      quantity: 'imu_orientation',
    },
    {
      id: 'application//yaw',
      source: 'application',
      joint_name: '',
      field: 'yaw',
      label: 'yaw rate',
      unit: 'rad_s',
      quantity: 'body_yaw_rate',
    },
  ];
  const groups = GroupCatalog(catalog);
  assert.deepEqual(
    groups.map((group) => [group.kind, group.name, group.signals.length]),
    [
      ['ordinary', 'left_hip', 2],
      ['ordinary', 'runtime · diagnostics', 1],
      ['ordinary', 'application', 1],
    ],
  );
  assert.equal(
    groups.every((group) => group.kind === 'ordinary'),
    true,
  );
});

test('Bench uses the paired logical pose instead of motor snapshot joints', () => {
  const selected = SelectPoseMeasurements({
    joints: ACTUATORS,
    sample: {
      measured_q: [0.1, 0.2],
      joint_valid: [true, true],
      bench_pose_joints: LOGICAL,
      bench_pose_measured_q: [0.31, -0.42],
      bench_pose_joint_valid: [true, false],
    },
  });
  assert.deepEqual(selected, {
    ok: true,
    joints: LOGICAL,
    measuredQ: [0.31, -0.42],
    jointValid: [true, false],
    source: 'paired',
  });
  const incomplete = SelectPoseMeasurements({
    joints: ACTUATORS,
    sample: {
      measured_q: [0.1, 0.2],
      joint_valid: [true, true],
      bench_pose_joints: LOGICAL,
      bench_pose_measured_q: [0.31, -0.42],
    },
  });
  assert.equal(incomplete.ok, false);
  assert.doesNotMatch(incomplete.error, /ankle_motor/);
});
