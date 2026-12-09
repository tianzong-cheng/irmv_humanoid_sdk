/** Signal identity helpers shared by the models and the views. */

const UNSAFE = /[^A-Za-z0-9_.-]/gu;

const PARALLEL_FIELDS = ['position', 'velocity', 'feedback_torque'];
const PARALLEL_DETAIL_FIELDS = ['position_rad', 'velocity_rad_s', 'current_a'];
const PARALLEL_SIDES = ['actuator', 'logical_joint'];
const PARALLEL_SUBGROUPS = {
  actuator: 'Direct motors',
  logical_joint: 'Logical joints',
};
const PARALLEL_SOURCE_LABELS = {
  real_measured: 'Real feedback',
  shared_solver_derived: 'SDK-derived',
  simulation_engine_feedback: 'Simulation engine feedback',
  simulation_engine_solved: 'Simulation engine solved',
};
const DERIVED_SOURCES = new Set([
  'shared_solver_derived',
  'simulation_engine_solved',
]);

export function EscapeJoint(name) {
  return String(name ?? '').replace(UNSAFE, (character) => {
    const bytes = new TextEncoder().encode(character);
    return [...bytes]
      .map((byte) => `%${byte.toString(16).toUpperCase().padStart(2, '0')}`)
      .join('');
  });
}

export function SignalId(source, jointName, field) {
  return `${source}/${EscapeJoint(jointName)}/${field}`;
}

export function DecodeSignalId(id) {
  const parts = String(id).split('/');
  if (parts.length !== 3) {
    throw new Error(`not a canonical signal id: ${id}`);
  }
  let joint = '';
  try {
    joint = decodeURIComponent(parts[1]);
  } catch {
    joint = parts[1];
  }
  return { source: parts[0], jointName: joint, field: parts[2] };
}

export function SignalKey(signal) {
  if (signal && typeof signal.id === 'string') {
    return signal.id;
  }
  return SignalId(signal.source, signal.joint_name, signal.field);
}

export function SameAxis(left, right) {
  return (
    Boolean(left) &&
    Boolean(right) &&
    left.quantity === right.quantity &&
    left.unit === right.unit
  );
}

export function CatalogMap(catalog) {
  const map = new Map();
  for (const signal of Array.isArray(catalog) ? catalog : []) {
    if (signal && typeof signal.id === 'string') {
      map.set(signal.id, signal);
    }
  }
  return map;
}

/** Whether one catalog entry is an observation of a parallel binding. */
export function IsParallelSignal(signal) {
  return (
    Boolean(signal) &&
    typeof signal.binding === 'string' &&
    signal.binding.length > 0 &&
    PARALLEL_SIDES.includes(signal.side)
  );
}

/** Whether one entry is an optional raw detail below a direct-motor axis. */
export function IsParallelDetailSignal(signal) {
  return IsParallelSignal(signal) && signal.detail === 'rotor';
}

/** The words the workbench uses for one axis's declared source. */
export function SourceLabel(source) {
  return PARALLEL_SOURCE_LABELS[source] ?? 'Source unavailable';
}

/** A longer description for tooltips; never calls derived data measured. */
export function SourceDetail(signal) {
  const source = signal?.feedback_source;
  switch (source) {
    case 'real_measured':
      return signal?.field === 'feedback_torque'
        ? 'Measured motor feedback (real hardware).'
        : 'Measured feedback from the real hardware.';
    case 'shared_solver_derived':
      return signal?.field === 'feedback_torque'
        ? 'Feedback torque estimated by the SDK solver from the paired motor measurement; not a measured torque.'
        : 'Derived by the SDK solver from the paired motor measurement.';
    case 'simulation_engine_feedback':
      return 'Native feedback reported by the simulation engine; simulated, not measured hardware.';
    case 'simulation_engine_solved':
      return signal?.field === 'feedback_torque'
        ? 'Feedback torque solved by the simulation engine; simulated, not a measured torque.'
        : 'Solved by the simulation engine; simulated, not measured hardware.';
    default:
      return 'The run did not declare this axis source.';
  }
}

/** Whether an axis source is an estimate rather than a measurement. */
export function IsDerivedSource(source) {
  return DERIVED_SOURCES.has(source);
}

export function ControlSpaceLabel(controlSpace) {
  if (controlSpace === 'direct_motor') {
    return 'Direct motor control';
  }
  if (controlSpace === 'logical_joint') {
    return 'Logical joint control';
  }
  return '';
}

function EmptyParallelAxis(side, index) {
  return {
    side,
    index,
    name: '',
    source: '',
    signals: [],
    details: [],
  };
}

function ParallelGroup(binding) {
  return {
    kind: 'parallel',
    name: binding,
    controlSpace: '',
    subgroups: PARALLEL_SIDES.map((side) => ({
      kind: side,
      name: PARALLEL_SUBGROUPS[side],
      axes: [EmptyParallelAxis(side, 0), EmptyParallelAxis(side, 1)],
    })),
    signals: [],
  };
}

function AddParallelSignal(group, signal) {
  const side = signal.side;
  const subgroup = group.subgroups.find((entry) => entry.kind === side);
  if (!subgroup) {
    return;
  }
  const index = Number(signal.axis_index);
  const axis = subgroup.axes.find((entry) => entry.index === index);
  if (!axis) {
    return;
  }
  axis.name = axis.name || signal.joint_name;
  if (!axis.source && typeof signal.feedback_source === 'string') {
    axis.source = signal.feedback_source;
  }
  if (IsParallelDetailSignal(signal)) {
    axis.details.push(signal);
  } else {
    axis.signals.push(signal);
  }
  group.signals.push(signal);
  if (!group.controlSpace && signal.binding_control_space) {
    group.controlSpace = signal.binding_control_space;
  }
}

function FinishParallelGroup(group) {
  group.subgroups = group.subgroups.map((subgroup) => ({
    ...subgroup,
    axes: subgroup.axes
      .filter((axis) => axis.signals.length > 0 || axis.details.length > 0)
      .map((axis) => ({
        ...axis,
        signalSource: axis.source,
        sourceLabel: SourceLabel(axis.source),
        signals: [...axis.signals].sort(
          (left, right) =>
            PARALLEL_FIELDS.indexOf(left.field) -
            PARALLEL_FIELDS.indexOf(right.field),
        ),
        details: [...axis.details].sort(
          (left, right) =>
            PARALLEL_DETAIL_FIELDS.indexOf(left.field) -
            PARALLEL_DETAIL_FIELDS.indexOf(right.field),
        ),
      })),
  }));
  group.controlLabel = ControlSpaceLabel(group.controlSpace);
  return group;
}

/**
 * Group the catalog for the signal tree.
 *
 * Ordinary signals keep the existing joint/source grouping. Every binding is
 * one `parallel` group with the same two subgroups and both ordered axes; the
 * control space is a label, never a filter. Axis order and source come from the
 * catalog fields the run declared, so a JSON key order cannot silently swap
 * motor A with motor B.
 */
export function GroupCatalog(catalog) {
  const parallels = [];
  const normal = [];
  const ordinary = new Map();
  const parallel = new Map();
  for (const signal of Array.isArray(catalog) ? catalog : []) {
    if (!signal || typeof signal.id !== 'string') {
      continue;
    }
    if (IsParallelSignal(signal)) {
      let group = parallel.get(signal.binding);
      if (!group) {
        group = ParallelGroup(signal.binding);
        parallel.set(signal.binding, group);
        parallels.push(group);
      }
      AddParallelSignal(group, signal);
      continue;
    }
    const groupName =
      signal.source === 'application'
        ? 'application'
        : signal.joint_name || 'runtime · diagnostics';
    const key = `${signal.source}:${groupName}`;
    let group = ordinary.get(key);
    if (!group) {
      group = {
        kind: 'ordinary',
        name: groupName,
        source: signal.source,
        signals: [],
      };
      ordinary.set(key, group);
      normal.push(group);
    }
    group.signals.push(signal);
  }
  // A binding is the primary subject of a parallel run; its group leads the
  // tree. Ordinary joint signals keep their original relative order below it.
  return [...parallels.map(FinishParallelGroup), ...normal];
}
