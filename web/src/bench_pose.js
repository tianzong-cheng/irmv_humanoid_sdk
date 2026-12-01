/**
 * Bench maintenance page: one read-only pose view of the current latched run.
 *
 * It polls the service's coupled bench state, never sends a command, and greys
 * the view as soon as the freshness deadline passes even if a request hangs.
 */

import {
  BuildPoseModel,
  ComputePose,
  Multiply,
  RotationRollPitchYaw,
  SelectPoseMeasurements,
} from './bench_pose_model.js';
import { ParseMesh, TransformMesh } from './mesh_geometry.js';

const EXECUTION_STATES = new Map([
  [0, 'Boot'],
  [1, 'ZeroTorque'],
  [2, 'Damping'],
  [3, 'Tracking'],
  [4, 'Fault'],
  [5, 'Bench'],
]);

const OUTPUT_ACTIONS = new Map([
  [0, 'ZeroTorque'],
  [1, 'Damping'],
  [2, 'Tracking'],
  [3, 'No drive output'],
]);

const CAMERA_YAW = (-35 * Math.PI) / 180;
const CAMERA_PITCH = (24 * Math.PI) / 180;

function Project(point) {
  const cosYaw = Math.cos(CAMERA_YAW);
  const sinYaw = Math.sin(CAMERA_YAW);
  const x = point[0] * cosYaw + point[1] * sinYaw;
  const depth = -point[0] * sinYaw + point[1] * cosYaw;
  const cosPitch = Math.cos(CAMERA_PITCH);
  const sinPitch = Math.sin(CAMERA_PITCH);
  return {
    x,
    y: -(point[2] * cosPitch - depth * sinPitch),
    depth: depth * cosPitch + point[2] * sinPitch,
  };
}

function Rotate(vector, rotation) {
  return [
    rotation[0][0] * vector[0] +
      rotation[0][1] * vector[1] +
      rotation[0][2] * vector[2],
    rotation[1][0] * vector[0] +
      rotation[1][1] * vector[1] +
      rotation[1][2] * vector[2],
    rotation[2][0] * vector[0] +
      rotation[2][1] * vector[1] +
      rotation[2][2] * vector[2],
  ];
}

function VisualFrame(visual, transform) {
  const origin = visual.origin ?? { xyz: [0, 0, 0], rpy: [0, 0, 0] };
  const offset = Rotate(origin.xyz, transform.rotation);
  return {
    center: [
      offset[0] + transform.position[0],
      offset[1] + transform.position[1],
      offset[2] + transform.position[2],
    ],
    rotation: Multiply(transform.rotation, RotationRollPitchYaw(origin.rpy)),
  };
}

function WorldPoint(local, rotation, center) {
  const rotated = Rotate(local, rotation);
  return [
    center[0] + rotated[0],
    center[1] + rotated[1],
    center[2] + rotated[2],
  ];
}

const BOX_EDGES = [
  [0, 1],
  [0, 2],
  [0, 4],
  [1, 3],
  [1, 5],
  [2, 3],
  [2, 6],
  [3, 7],
  [4, 5],
  [4, 6],
  [5, 7],
  [6, 7],
];

class PoseCanvas {
  constructor(canvas) {
    this.canvas = canvas;
    this.context = canvas.getContext('2d');
    this.drawnMeshTriangles = 0;
    this.missingMesh = null;
  }

  Clear() {
    const { canvas, context } = this;
    const ratio = globalThis.devicePixelRatio || 1;
    canvas.width = Math.max(1, Math.round(canvas.clientWidth * ratio));
    canvas.height = Math.max(1, Math.round(canvas.clientHeight * ratio));
    context.setTransform(ratio, 0, 0, ratio, 0, 0);
    context.clearRect(0, 0, canvas.clientWidth, canvas.clientHeight);
    this.drawnMeshTriangles = 0;
    this.missingMesh = null;
  }

  Draw(model, pose, meshGeometries) {
    this.Clear();
    const { canvas, context } = this;
    const width = canvas.clientWidth;
    const height = canvas.clientHeight;
    if (width <= 0 || height <= 0) {
      return;
    }
    const items = [];
    const all = [];
    for (const [name, transform] of pose.transforms) {
      all.push(transform.position);
      const link = model.links.get(name);
      for (const visual of link?.visuals ?? []) {
        const frame = VisualFrame(visual, transform);
        const geometry = visual.geometry;
        if (geometry.type === 'mesh') {
          const triangles = meshGeometries?.get(geometry.path);
          if (!triangles || triangles.length === 0) {
            this.missingMesh = geometry.path;
            continue;
          }
          const world = TransformMesh(
            triangles,
            frame.rotation,
            frame.center,
            geometry.scale ?? [1, 1, 1],
          );
          items.push({ type: 'mesh', triangles: world });
          for (const triangle of world) {
            all.push(...triangle);
          }
        } else if (geometry.type === 'box') {
          const half = geometry.size.map((value) => Math.abs(value) / 2);
          const corners = [];
          for (const sx of [-1, 1]) {
            for (const sy of [-1, 1]) {
              for (const sz of [-1, 1]) {
                corners.push(
                  WorldPoint(
                    [sx * half[0], sy * half[1], sz * half[2]],
                    frame.rotation,
                    frame.center,
                  ),
                );
              }
            }
          }
          items.push({ type: 'box', corners });
          all.push(...corners);
        } else if (geometry.type === 'cylinder') {
          const radius = Math.abs(geometry.radius);
          const halfLength = Math.abs(geometry.length) / 2;
          const bottom = [];
          const top = [];
          const segments = 32;
          for (let index = 0; index < segments; index += 1) {
            const angle = (index / segments) * Math.PI * 2;
            const x = Math.cos(angle) * radius;
            const y = Math.sin(angle) * radius;
            bottom.push(
              WorldPoint([x, y, -halfLength], frame.rotation, frame.center),
            );
            top.push(
              WorldPoint([x, y, halfLength], frame.rotation, frame.center),
            );
          }
          items.push({ type: 'cylinder', bottom, top });
          all.push(...bottom, ...top);
        } else if (geometry.type === 'sphere') {
          const radius = Math.abs(geometry.radius);
          items.push({
            type: 'sphere',
            center: frame.center,
            radius,
          });
          all.push(
            [frame.center[0] + radius, frame.center[1], frame.center[2]],
            [frame.center[0] - radius, frame.center[1], frame.center[2]],
            [frame.center[0], frame.center[1] + radius, frame.center[2]],
            [frame.center[0], frame.center[1] - radius, frame.center[2]],
            [frame.center[0], frame.center[1], frame.center[2] + radius],
            [frame.center[0], frame.center[1], frame.center[2] - radius],
          );
        }
      }
    }
    if (all.length === 0) {
      return;
    }
    let minX = Infinity;
    let maxX = -Infinity;
    let minY = Infinity;
    let maxY = -Infinity;
    for (const point of all) {
      const item = Project(point);
      if (item.x < minX) minX = item.x;
      if (item.x > maxX) maxX = item.x;
      if (item.y < minY) minY = item.y;
      if (item.y > maxY) maxY = item.y;
    }
    const spanX = Math.max(1e-6, maxX - minX);
    const spanY = Math.max(1e-6, maxY - minY);
    const scale = Math.min((width * 0.82) / spanX, (height * 0.82) / spanY);
    const offsetX = width / 2 - ((minX + maxX) / 2) * scale;
    // Project already flips screen Y, so the centering offset also subtracts.
    const offsetY = height / 2 - ((minY + maxY) / 2) * scale;
    const screen = (point) => ({
      x: point.x * scale + offsetX,
      y: point.y * scale + offsetY,
    });

    // A faint reference tripod at the root keeps orientation legible.
    const root = pose.transforms.get(model.rootLink);
    if (root) {
      const base = screen(Project(root.position));
      const axes = [
        { rotation: [0, 0, 1], color: '#69c9da' },
        { rotation: [1, 0, 0], color: '#edbd72' },
        { rotation: [0, 1, 0], color: '#ef9bb1' },
      ];
      const axisLength = Math.max(spanX, spanY) * 0.08;
      context.lineWidth = 1;
      for (const axis of axes) {
        const direction = Rotate(axis.rotation, root.rotation);
        const end = screen(
          Project([
            root.position[0] + direction[0] * axisLength,
            root.position[1] + direction[1] * axisLength,
            root.position[2] + direction[2] * axisLength,
          ]),
        );
        context.strokeStyle = axis.color;
        context.beginPath();
        context.moveTo(base.x, base.y);
        context.lineTo(end.x, end.y);
        context.stroke();
      }
    }

    // Exact visual geometry: mesh triangles, box wireframes, cylinder rings
    // and sphere silhouettes. There is no generic placeholder shape.
    for (const item of items) {
      context.fillStyle = 'rgba(105, 201, 218, 0.10)';
      context.strokeStyle = 'rgba(105, 201, 218, 0.55)';
      context.lineWidth = 1;
      if (item.type === 'mesh') {
        context.beginPath();
        for (const triangle of item.triangles) {
          const a = screen(Project(triangle[0]));
          const b = screen(Project(triangle[1]));
          const c = screen(Project(triangle[2]));
          context.moveTo(a.x, a.y);
          context.lineTo(b.x, b.y);
          context.lineTo(c.x, c.y);
          context.closePath();
        }
        context.fill();
        context.stroke();
        this.drawnMeshTriangles += item.triangles.length;
      } else if (item.type === 'box') {
        const corners = item.corners.map((point) => screen(Project(point)));
        const mean = corners.reduce(
          (sum, point) => ({
            x: sum.x + point.x / corners.length,
            y: sum.y + point.y / corners.length,
          }),
          { x: 0, y: 0 },
        );
        const sorted = [...corners].sort(
          (a, b) =>
            Math.atan2(a.y - mean.y, a.x - mean.x) -
            Math.atan2(b.y - mean.y, b.x - mean.x),
        );
        context.beginPath();
        context.moveTo(sorted[0].x, sorted[0].y);
        for (const point of sorted.slice(1)) {
          context.lineTo(point.x, point.y);
        }
        context.closePath();
        context.fill();
        context.stroke();
        context.beginPath();
        for (const [from, to] of BOX_EDGES) {
          context.moveTo(corners[from].x, corners[from].y);
          context.lineTo(corners[to].x, corners[to].y);
        }
        context.stroke();
      } else if (item.type === 'cylinder') {
        const bottom = item.bottom.map((point) => screen(Project(point)));
        const top = item.top.map((point) => screen(Project(point)));
        context.beginPath();
        for (const ring of [bottom, top]) {
          context.moveTo(ring[0].x, ring[0].y);
          for (const point of ring.slice(1)) {
            context.lineTo(point.x, point.y);
          }
          context.closePath();
        }
        context.fill();
        context.stroke();
        context.beginPath();
        for (let index = 0; index < bottom.length; index += 8) {
          context.moveTo(bottom[index].x, bottom[index].y);
          context.lineTo(top[index].x, top[index].y);
        }
        context.stroke();
      } else if (item.type === 'sphere') {
        const center = screen(Project(item.center));
        const radius = Math.abs(item.radius) * scale;
        context.beginPath();
        context.arc(center.x, center.y, radius, 0, Math.PI * 2);
        context.fill();
        context.stroke();
      }
    }

    // The kinematic skeleton is the measured structure, never decorative.
    context.lineWidth = 2.5;
    context.strokeStyle = 'rgba(232, 240, 246, 0.9)';
    for (const [parent, children] of model.children) {
      const from = pose.transforms.get(parent);
      if (!from) {
        continue;
      }
      for (const jointName of children) {
        const joint = model.jointByName.get(jointName);
        const to = pose.transforms.get(joint.child);
        if (!to) {
          continue;
        }
        const a = screen(Project(from.position));
        const b = screen(Project(to.position));
        context.beginPath();
        context.moveTo(a.x, a.y);
        context.lineTo(b.x, b.y);
        context.stroke();
        if (joint.type !== 'fixed') {
          context.beginPath();
          context.fillStyle = '#83cba8';
          context.arc(b.x, b.y, 3, 0, Math.PI * 2);
          context.fill();
        }
      }
    }

    // Label the root and the deepest measured links without overlapping noise.
    context.fillStyle = '#9aaec0';
    context.font = '11px ui-monospace, SFMono-Regular, Menlo, monospace';
    const labeled = new Set([model.rootLink]);
    for (const joint of model.jointByName.values()) {
      if (joint.type !== 'fixed' && pose.transforms.has(joint.child)) {
        labeled.add(joint.child);
      }
    }
    for (const name of labeled) {
      const transform = pose.transforms.get(name);
      if (!transform) {
        continue;
      }
      const point = screen(Project(transform.position));
      context.fillText(name, point.x + 6, point.y - 5);
    }
  }
}

export class BenchPoseView {
  constructor(options = {}) {
    this.document = options.document ?? globalThis.document;
    this.api = options.api;
    this.fetchImpl = options.fetchImpl ?? globalThis.fetch?.bind(globalThis);
    this.now = options.now ?? (() => Date.now());
    this.intervalMs = options.intervalMs ?? 250;
    this.urdf = null;
    this.urdfError = null;
    this.urdfAttempted = false;
    this.meshGeometries = new Map();
    this.model = null;
    this.modelKey = '';
    this.modelError = '';
    this.runId = null;
    this.lastSnapshot = null;
    this.deadline = 0;
    this.active = false;
    this.inFlight = false;
    this.controller = null;
    this.timer = null;
    this.canvas = null;
    this.rendered = false;
  }

  $(selector) {
    return this.document.querySelector(selector);
  }

  Open() {
    if (this.active) {
      return;
    }
    this.active = true;
    this.lastSnapshot = null;
    this.deadline = 0;
    this.SetPrompt(null);
    this.SetLiveness('Checking telemetry…', 'unavailable');
    this.SetMessage('Checking the current runtime…');
    this.ClearPose();
    if (!this.canvas) {
      const element = this.$('#bench-canvas');
      if (element) {
        this.canvas = new PoseCanvas(element);
      }
    }
    this.LoadUrdf();
    this.Poll();
    this.timer = setInterval(() => this.Tick(), this.intervalMs);
  }

  Close() {
    this.active = false;
    if (this.timer !== null) {
      clearInterval(this.timer);
      this.timer = null;
    }
    this.controller?.abort();
    this.controller = null;
    this.inFlight = false;
  }

  Tick() {
    if (!this.active) {
      return;
    }
    if (this.lastSnapshot && this.deadline > 0 && this.now() > this.deadline) {
      this.Render(this.lastSnapshot, { stale: true });
    }
    this.Poll();
  }

  async LoadMeshes(payload) {
    const geometries = new Map();
    const assets = Array.isArray(payload.assets) ? payload.assets : [];
    if (assets.length > 0 && typeof this.fetchImpl !== 'function') {
      throw new Error('the browser cannot fetch the local mesh assets');
    }
    for (const asset of assets) {
      if (typeof asset?.path !== 'string' || typeof asset?.url !== 'string') {
        throw new Error('the URDF asset list is incomplete');
      }
      const response = await this.fetchImpl(asset.url, {
        credentials: 'same-origin',
      });
      if (!response?.ok) {
        throw new Error(
          `the mesh asset could not be read: ${asset.path} (HTTP ${response?.status ?? '?'})`,
        );
      }
      const buffer = await response.arrayBuffer();
      if (buffer.byteLength > 64 * 1024 * 1024) {
        throw new Error(`the mesh asset is larger than 64 MiB: ${asset.path}`);
      }
      const parsed = ParseMesh(asset.path, buffer);
      if (!parsed.ok) {
        throw new Error(`${asset.path}: ${parsed.error}`);
      }
      geometries.set(asset.path, parsed.triangles);
    }
    return geometries;
  }

  async LoadUrdf() {
    if (this.urdfAttempted || !this.api?.BenchUrdf) {
      return;
    }
    this.urdfAttempted = true;
    try {
      const payload = await this.api.BenchUrdf();
      if (payload.available !== true) {
        this.urdf = null;
        this.urdfError = payload.error ?? 'The URDF bundle is unavailable.';
      } else {
        this.meshGeometries = await this.LoadMeshes(payload);
        this.urdf = payload;
        this.urdfError = null;
      }
    } catch (error) {
      this.urdf = null;
      this.meshGeometries = new Map();
      this.urdfError = error.message;
      this.urdfAttempted = false;
    }
    if (this.lastSnapshot) {
      this.Render(this.lastSnapshot, {
        stale: this.now() > this.deadline,
      });
    }
  }

  async Poll() {
    if (!this.active || this.inFlight || !this.api?.BenchState) {
      return;
    }
    const requestStarted = this.now();
    const controller = new AbortController();
    this.inFlight = true;
    this.controller = controller;
    try {
      const snapshot = await this.api.BenchState({ signal: controller.signal });
      if (!this.active || this.controller !== controller) {
        return;
      }
      this.Render(snapshot, {
        receivedAt: requestStarted,
        updateDeadline: true,
      });
    } catch (error) {
      if (
        error?.name === 'AbortError' ||
        !this.active ||
        this.controller !== controller
      ) {
        return;
      }
      this.ShowUnavailable(`The live service is unreachable: ${error.message}`);
    } finally {
      if (this.controller === controller) {
        this.inFlight = false;
        this.controller = null;
      }
    }
  }

  SetLiveness(text, state) {
    const element = this.$('#bench-liveness');
    if (!element) {
      return;
    }
    element.textContent = text;
    element.dataset.state = state;
  }

  SetMessage(text, state = 'muted') {
    const element = this.$('#bench-message');
    if (element) {
      element.textContent = text ?? '';
      element.dataset.state = state;
    }
  }

  SetPrompt(key) {
    const prompt = this.$('#bench-prompt');
    if (prompt) {
      prompt.hidden = key === null;
    }
    const binding = this.$('#bench-key');
    if (binding && key !== null) {
      binding.textContent = key;
    }
  }

  SetStage(visible) {
    const stage = this.$('#bench-stage');
    if (stage) {
      stage.hidden = !visible;
    }
  }

  ClearPose() {
    this.canvas?.Clear();
    this.rendered = false;
    this.lastPose = null;
    this.SetStage(false);
  }

  ShowEmptyStage() {
    this.canvas?.Clear();
    this.rendered = false;
    this.lastPose = null;
    this.SetStage(true);
    this.$('#bench-stage')?.classList.add('is-stale');
  }

  ShowLoss(message) {
    this.SetMessage(message, 'unavailable');
    if (!this.rendered) {
      this.ShowEmptyStage();
      return;
    }
    this.SetStage(true);
    this.$('#bench-stage')?.classList.add('is-stale');
  }

  ShowUnavailable(message) {
    this.SetPrompt(null);
    this.SetLiveness('Telemetry unavailable', 'unavailable');
    this.SetMessage(message, 'unavailable');
    this.lastSnapshot = null;
    this.deadline = 0;
    this.ShowEmptyStage();
  }

  Render(snapshot, options = {}) {
    if (!snapshot || snapshot.available !== true) {
      this.ShowUnavailable(
        snapshot?.reason ?? 'No current runtime telemetry is available.',
      );
      return;
    }
    const runId = snapshot.run_id ?? null;
    if (this.runId !== runId) {
      // A pose from a previous runtime identity must never survive into a new
      // run, even for the one paint before the new sample is evaluated.
      this.runId = runId;
      this.model = null;
      this.modelKey = '';
      this.modelError = '';
      this.ClearPose();
    }
    this.lastSnapshot = snapshot;
    if (options.updateDeadline === true) {
      // Use the request start, not the response arrival: a slow reply must not
      // extend the freshness window. A stale re-render never changes it.
      this.deadline =
        (options.receivedAt ?? this.now()) +
        Math.max(0, Number(snapshot.expires_in_ms ?? 0));
    }
    const stale = options.stale === true;
    const expired =
      stale ||
      snapshot.fresh !== true ||
      (this.deadline > 0 && this.now() > this.deadline);
    const sample = snapshot.sample ?? {};
    const backend = sample.backend ?? snapshot.backend;
    const state = sample.execution_state;
    const action = sample.output_action;
    const stateName = EXECUTION_STATES.get(state) ?? `State ${state}`;
    const actionName = OUTPUT_ACTIONS.get(action) ?? `Action ${action}`;
    this.SetLiveness(
      expired ? 'Telemetry expired' : 'Live telemetry',
      expired ? 'expired' : 'live',
    );

    if (expired) {
      this.SetPrompt(null);
      this.SetMessage(
        `Telemetry expired. The pose is greyed until a fresh sample arrives.${
          snapshot.stale_reason ? ` ${snapshot.stale_reason}` : ''
        }`,
        'expired',
      );
      if (this.rendered) {
        this.SetStage(true);
        this.$('#bench-stage')?.classList.add('is-stale');
      } else {
        this.ShowEmptyStage();
      }
      return;
    }
    this.$('#bench-stage')?.classList.remove('is-stale');

    if (backend !== 'real') {
      this.SetPrompt(null);
      this.ShowLoss(
        'Only a Real run can enter Bench. This runtime is not a Real deployment.',
      );
      return;
    }

    if (state === 1 && action === 0) {
      const key =
        typeof sample.bench_key === 'string' && sample.bench_key
          ? sample.bench_key
          : null;
      this.SetPrompt(key);
      this.SetMessage(
        key === null
          ? 'The runtime did not publish the effective Bench key.'
          : 'The mechanism must be supported before entering Bench.',
        key === null ? 'unavailable' : 'prompt',
      );
      this.ClearPose();
      return;
    }
    this.SetPrompt(null);

    if (state === 5 && action === 3) {
      if (sample.bench_ready !== true) {
        this.SetMessage(
          'Bench is latched. Waiting for every configured axis to report fresh standby evidence.',
          'waiting',
        );
        if (!this.rendered) {
          this.ShowEmptyStage();
        } else {
          this.SetStage(true);
          this.$('#bench-stage')?.classList.add('is-stale');
        }
        return;
      }
      this.RenderPose(snapshot, sample);
      return;
    }

    this.ShowLoss(
      `Bench entry is only available from ZeroTorque. Current state: ${stateName} / ${actionName}.`,
    );
  }

  RenderPose(snapshot, sample) {
    if (!this.urdf) {
      this.ShowLoss(
        this.urdfError ?? 'The URDF is still loading; the pose is unavailable.',
      );
      return;
    }
    const selected = SelectPoseMeasurements(snapshot);
    if (!selected.ok) {
      this.ShowLoss(selected.error);
      return;
    }
    const joints = selected.joints;
    const key = joints.join('\u0000');
    if (this.modelKey !== key) {
      const built = BuildPoseModel(this.urdf, joints);
      this.modelKey = key;
      if (!built.ok) {
        this.model = null;
        this.modelError = built.error;
      } else {
        this.model = built.model;
        this.modelError = '';
      }
    }
    if (!this.model) {
      this.ShowLoss(
        this.modelError || 'The runtime joints do not map to this URDF.',
      );
      return;
    }
    const pose = ComputePose(
      this.model,
      {
        ...sample,
        measured_q: selected.measuredQ,
        joint_valid: selected.jointValid,
      },
      snapshot.imu,
    );
    if (!pose.ok) {
      this.ShowLoss(pose.error);
      return;
    }
    this.SetStage(true);
    this.$('#bench-stage')?.classList.remove('is-stale');
    this.canvas?.Draw(this.model, pose, this.meshGeometries);
    this.rendered = true;
    if (this.canvas?.missingMesh) {
      this.ShowLoss(`The mesh was not loaded: ${this.canvas.missingMesh}`);
      return;
    }
    this.lastPose = pose;
    this.SetMessage(
      'Measured angles at the current Bench sample. Reported standby is not a safe-to-touch signal.',
      'ready',
    );
    const caption = this.$('#bench-caption');
    if (caption) {
      const stamp = String(sample.stamp_us ?? '');
      caption.textContent = `Sample ${stamp} us · ${sample.state_seq ?? '?'} · ${this.model.jointOrder.length} measured joints`;
    }
  }
}

export const BenchPose = { BenchPoseView };
