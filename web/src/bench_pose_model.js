/**
 * Pure model behind the Bench maintenance pose view.
 *
 * The service sends a normalised URDF. This module resolves every runtime
 * joint to exactly one revolute URDF joint, evaluates the URDF tree from one
 * coupled live sample, and frames the measured IMU orientation through the
 * URDF link graph. Real Boot and Fault can show partial geometry.
 * Missing angles stay out of jointValues and mark all dependent transforms.
 */

const IDENTITY = [
  [1, 0, 0],
  [0, 1, 0],
  [0, 0, 1],
];

function Multiply(a, b) {
  return a.map((row) =>
    [0, 1, 2].map(
      (column) =>
        row[0] * b[0][column] + row[1] * b[1][column] + row[2] * b[2][column],
    ),
  );
}

function MultiplyVector(matrix, vector) {
  return matrix.map(
    (row) => row[0] * vector[0] + row[1] * vector[1] + row[2] * vector[2],
  );
}

function Transpose(matrix) {
  return [0, 1, 2].map((row) => [0, 1, 2].map((column) => matrix[column][row]));
}

function Add(a, b) {
  return [a[0] + b[0], a[1] + b[1], a[2] + b[2]];
}

function RotationRollPitchYaw([roll, pitch, yaw]) {
  const cr = Math.cos(roll);
  const sr = Math.sin(roll);
  const cp = Math.cos(pitch);
  const sp = Math.sin(pitch);
  const cy = Math.cos(yaw);
  const sy = Math.sin(yaw);
  // URDF fixed axes: Rz(yaw) * Ry(pitch) * Rx(roll).
  return [
    [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
    [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
    [-sp, cp * sr, cp * cr],
  ];
}

function RotationAxis(axis, angle) {
  const length = Math.hypot(axis[0], axis[1], axis[2]);
  if (!(length > 0)) {
    return null;
  }
  const x = axis[0] / length;
  const y = axis[1] / length;
  const z = axis[2] / length;
  const c = Math.cos(angle);
  const s = Math.sin(angle);
  const t = 1 - c;
  return [
    [t * x * x + c, t * x * y - s * z, t * x * z + s * y],
    [t * x * y + s * z, t * y * y + c, t * y * z - s * x],
    [t * x * z - s * y, t * y * z + s * x, t * z * z + c],
  ];
}

function FiniteVector(value, size = 3) {
  return (
    Array.isArray(value) &&
    value.length >= size &&
    value
      .slice(0, size)
      .every((item) => typeof item === 'number' && Number.isFinite(item))
  );
}

function OriginRotation(origin, label) {
  const xyz = origin?.xyz ?? [0, 0, 0];
  const rpy = origin?.rpy ?? [0, 0, 0];
  if (!FiniteVector(xyz) || !FiniteVector(rpy)) {
    return { error: `the URDF origin of ${label} is not a finite vector` };
  }
  return { xyz, rpy };
}

/**
 * @param {object} urdf Normalised URDF from `/api/bench/urdf`.
 * @param {string[]} runtimeJoints Ordered runtime joint names from metadata.
 * @returns {{ok:true, model:object}|{ok:false, error:string}}
 */
export function BuildPoseModel(urdf, runtimeJoints) {
  if (!urdf || !Array.isArray(urdf.links) || !Array.isArray(urdf.joints)) {
    return { ok: false, error: 'The URDF model is incomplete.' };
  }
  if (
    !Array.isArray(runtimeJoints) ||
    runtimeJoints.length === 0 ||
    !runtimeJoints.every((name) => typeof name === 'string' && name)
  ) {
    return { ok: false, error: 'The runtime joint layout is unavailable.' };
  }
  const links = new Map();
  for (const link of urdf.links) {
    if (!link || typeof link.name !== 'string' || links.has(link.name)) {
      return { ok: false, error: 'The URDF repeats or omits a link name.' };
    }
    links.set(link.name, link);
  }
  if (typeof urdf.root_link !== 'string' || !links.has(urdf.root_link)) {
    return { ok: false, error: 'The URDF root link is unknown.' };
  }
  const jointByName = new Map();
  const jointByChild = new Map();
  const children = new Map();
  for (const joint of urdf.joints) {
    if (
      !joint ||
      typeof joint.name !== 'string' ||
      jointByName.has(joint.name)
    ) {
      return { ok: false, error: 'The URDF repeats or omits a joint name.' };
    }
    if (!links.has(joint.parent) || !links.has(joint.child)) {
      return {
        ok: false,
        error: `The URDF joint ${joint.name} names an unknown link.`,
      };
    }
    if (jointByChild.has(joint.child)) {
      return {
        ok: false,
        error: `The URDF link ${joint.child} has more than one parent joint.`,
      };
    }
    const origin = OriginRotation(joint.origin, joint.name);
    if (origin.error) {
      return { ok: false, error: origin.error };
    }
    jointByName.set(joint.name, { ...joint, origin });
    jointByChild.set(joint.child, joint.name);
    children.set(joint.parent, [
      ...(children.get(joint.parent) ?? []),
      joint.name,
    ]);
  }
  const movable = urdf.joints.filter((joint) => joint.type !== 'fixed');
  const measured = new Set(runtimeJoints);
  for (const name of runtimeJoints) {
    if (runtimeJoints.indexOf(name) !== runtimeJoints.lastIndexOf(name)) {
      return { ok: false, error: `The runtime joint ${name} is repeated.` };
    }
    const joint = jointByName.get(name);
    if (!joint) {
      return {
        ok: false,
        error: `The runtime joint ${name} has no URDF joint.`,
      };
    }
    if (joint.type !== 'revolute' && joint.type !== 'continuous') {
      return {
        ok: false,
        error: `The URDF joint ${name} is not a revolute joint.`,
      };
    }
  }
  for (const joint of movable) {
    if (!measured.has(joint.name)) {
      return {
        ok: false,
        error: `The URDF joint ${joint.name} has no runtime measurement.`,
      };
    }
  }
  return {
    ok: true,
    model: {
      urdf,
      links,
      jointByName,
      jointByChild,
      children,
      jointOrder: [...runtimeJoints],
      rootLink: urdf.root_link,
    },
  };
}

/**
 * @param {object} model Built model from `BuildPoseModel`.
 * @param {object} sample One coupled runtime sample.
 * @param {object|null} imuMetadata The run's `imu` metadata object.
 */
export function ComputePose(model, sample, imuMetadata) {
  if (!sample || typeof sample !== 'object') {
    return { ok: false, error: 'The runtime sample is unavailable.' };
  }
  if (!FiniteVector(sample.measured_q, model.jointOrder.length)) {
    return {
      ok: false,
      error: 'The runtime did not publish the measured joint columns.',
    };
  }
  if (
    !Array.isArray(sample.joint_valid) ||
    sample.joint_valid.length < model.jointOrder.length
  ) {
    return { ok: false, error: 'The runtime did not publish joint validity.' };
  }
  const allowPartial =
    sample.backend === 'real' &&
    (sample.execution_state === 0 || sample.execution_state === 4);
  const missing = new Set();
  const jointValues = new Map();
  for (const [index, name] of model.jointOrder.entries()) {
    if (allowPartial && sample.joint_valid[index] === false) {
      missing.add(name);
      continue;
    }
    if (sample.joint_valid[index] !== true) {
      return {
        ok: false,
        error: `The runtime reports no valid measurement for ${name}.`,
      };
    }
    if (!Number.isFinite(sample.measured_q[index])) {
      return {
        ok: false,
        error: `The runtime measurement for ${name} is not a finite angle.`,
      };
    }
    jointValues.set(name, sample.measured_q[index]);
  }

  if (jointValues.size === 0) {
    return { ok: false, error: 'No valid joint measurements are available.' };
  }

  const transforms = new Map();
  const visit = (link, position, rotation, estimated = false) => {
    transforms.set(link, { position, rotation, estimated });
    for (const jointName of model.children.get(link) ?? []) {
      const joint = model.jointByName.get(jointName);
      const origin = {
        position: joint.origin.xyz,
        rotation: RotationRollPitchYaw(joint.origin.rpy),
      };
      let jointRotation = IDENTITY;
      if (joint.type !== 'fixed') {
        // URDF zero is a drawing reference only, never a measured angle.
        const angle = missing.has(joint.name) ? 0 : jointValues.get(joint.name);
        if (!Number.isFinite(angle)) {
          return false;
        }
        jointRotation = RotationAxis(joint.axis, angle);
        if (jointRotation === null) {
          return false;
        }
      }
      const childPosition = Add(
        position,
        MultiplyVector(rotation, origin.position),
      );
      const childRotation = Multiply(
        Multiply(rotation, origin.rotation),
        jointRotation,
      );
      const childEstimated = estimated || missing.has(jointName);
      if (!visit(joint.child, childPosition, childRotation, childEstimated)) {
        return false;
      }
    }
    return true;
  };
  if (!visit(model.rootLink, [0, 0, 0], IDENTITY)) {
    return {
      ok: false,
      error: 'The URDF kinematic tree could not be evaluated.',
    };
  }

  const orientation = imuMetadata?.orientation_rpy;
  if (orientation?.order && orientation.order !== 'roll,pitch,yaw') {
    return {
      ok: false,
      error: `The IMU orientation order is unsupported: ${orientation.order}.`,
    };
  }
  const frame = orientation?.axis_frame;
  if (typeof frame !== 'string' || !frame || frame === 'unknown') {
    return {
      ok: false,
      error: 'The IMU orientation frame is unknown; no pose is shown.',
    };
  }
  if (sample.imu_valid !== true) {
    return {
      ok: false,
      error: 'The runtime reports no valid IMU orientation.',
    };
  }
  if (!FiniteVector(sample.imu_orientation_rpy)) {
    return {
      ok: false,
      error: 'The runtime IMU orientation is not a finite roll/pitch/yaw.',
    };
  }
  const measured = transforms.get(frame);
  if (!measured) {
    return {
      ok: false,
      error: `The IMU frame ${frame} is not a URDF link.`,
    };
  }
  const worldImu = RotationRollPitchYaw(sample.imu_orientation_rpy);
  const worldRoot = Multiply(worldImu, Transpose(measured.rotation));
  const world = new Map();
  for (const [link, transform] of transforms) {
    world.set(link, {
      estimated: measured.estimated || transform.estimated,
      position: MultiplyVector(worldRoot, transform.position),
      rotation: Multiply(worldRoot, transform.rotation),
    });
  }
  return { ok: true, transforms: world, jointValues, missing };
}

/**
 * Choose the SDK-resolved pose coordinates when the active layout differs.
 *
 * A coupled ankle may run direct-motor while the URDF names logical joints.
 * The runtime then publishes paired `bench_pose_*` columns; an incomplete pair
 * is refused, never reinterpreted as the active direct-motor layout. Otherwise
 * use runtime feedback.
 */
export function SelectPoseMeasurements(snapshot) {
  const sample = snapshot?.sample ?? {};
  const fields = [
    'bench_pose_joints',
    'bench_pose_measured_q',
    'bench_pose_joint_valid',
  ];
  const present = fields.filter((name) => sample[name] !== undefined);
  if (
    sample.bench_pose_available !== false &&
    (sample.bench_pose_available === true || present.length > 0)
  ) {
    if (present.length !== fields.length) {
      return {
        ok: false,
        error: 'The paired Bench pose mapping is incomplete; no pose is shown.',
      };
    }
    const joints = sample.bench_pose_joints;
    const measuredQ = sample.bench_pose_measured_q;
    const jointValid = sample.bench_pose_joint_valid;
    if (
      !Array.isArray(joints) ||
      joints.length === 0 ||
      !joints.every((name) => typeof name === 'string' && name) ||
      !Array.isArray(measuredQ) ||
      measuredQ.length !== joints.length ||
      !measuredQ.every(
        (value) => typeof value === 'number' && Number.isFinite(value),
      ) ||
      !Array.isArray(jointValid) ||
      jointValid.length !== joints.length ||
      !jointValid.every((value) => typeof value === 'boolean')
    ) {
      return {
        ok: false,
        error:
          'The paired Bench pose mapping is not a complete joint/value layout; no pose is shown.',
      };
    }
    return {
      ok: true,
      joints: [...joints],
      measuredQ: [...measuredQ],
      jointValid: [...jointValid],
      source: 'paired',
    };
  }
  const joints = snapshot?.joints;
  if (
    !Array.isArray(joints) ||
    joints.length === 0 ||
    !joints.every((name) => typeof name === 'string' && name)
  ) {
    return { ok: false, error: 'The runtime joint layout is unavailable.' };
  }
  return {
    ok: true,
    joints: [...joints],
    measuredQ: sample.measured_q,
    jointValid: sample.joint_valid,
    source: 'runtime',
  };
}

export { Multiply, RotationRollPitchYaw };

export const BenchPoseModel = {
  BuildPoseModel,
  ComputePose,
  SelectPoseMeasurements,
};

export { MultiplyVector };
