/**
 * Bench maintenance page: read-only measured pose in every Real and Sim mode.
 *
 * It polls one coherent state and pose sample, never sends a command, and greys
 * stale data even if a request hangs. Sim samples stay labelled as simulation
 * evidence and never inherit a Real run's pose.
 */

import {
  BuildPoseModel,
  ComputePose,
  SelectPoseMeasurements,
} from './bench_pose_model.js';
import { PoseCanvas } from './bench_pose_canvas.js';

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

function LoadMesh(worker, asset, signal) {
  return new Promise((resolve, reject) => {
    const finish = (error, mesh) => {
      signal.removeEventListener('abort', abort);
      worker.onmessage = worker.onerror = worker.onmessageerror = null;
      if (error) reject(error);
      else resolve(mesh);
    };
    const abort = () => finish(signal.reason);
    signal.addEventListener('abort', abort, { once: true });
    worker.onmessage = ({ data }) => {
      if (data?.error) {
        finish(new Error(data.error));
      } else if (
        data?.path !== asset?.path ||
        !(data?.positions instanceof Float32Array)
      ) {
        finish(new Error('Invalid mesh worker response.'));
      } else {
        finish(null, data);
      }
    };
    worker.onerror = () =>
      finish(new Error('The mesh worker could not start.'));
    worker.onmessageerror = () =>
      finish(new Error('Could not receive the decoded mesh.'));
    try {
      worker.postMessage(asset);
    } catch (error) {
      finish(error);
    }
  });
}

export class BenchPoseView {
  constructor(options = {}) {
    this.document = options.document ?? globalThis.document;
    this.api = options.api;
    this.now = options.now ?? (() => Date.now());
    this.intervalMs = options.intervalMs ?? 100;
    this.urdf = null;
    this.urdfError = null;
    this.urdfAttempted = false;
    this.loadController = null;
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
    this.lastFrame = null;
    this.lastFrameUsedMesh = false;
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
    this.SetLiveness('Checking telemetry…', 'unavailable');
    this.SetMessage('Checking the current runtime…');
    this.ShowEmptyStage();
    if (!this.canvas) {
      const element = this.$('#bench-canvas');
      if (element) {
        const mesh =
          typeof Worker === 'function' ? this.$('#bench-mesh-canvas') : null;
        this.canvas = new PoseCanvas(element, mesh);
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
    if (this.loadController) {
      this.loadController.abort();
      this.loadController = null;
      this.urdfAttempted = false;
    }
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

  async LoadMeshes(payload, signal) {
    const assets = payload.assets ?? [];
    if (!this.canvas?.usesMesh || assets.length === 0) {
      return;
    }
    const worker = new Worker(
      new URL('./bench_mesh_worker.js', import.meta.url),
      {
        type: 'module',
      },
    );
    try {
      for (const asset of assets) {
        signal.throwIfAborted();
        if (!this.canvas.usesMesh) {
          break;
        }
        const mesh = await LoadMesh(worker, asset, signal);
        signal.throwIfAborted();
        this.canvas.SetMesh(asset.path, mesh);
      }
    } finally {
      worker.terminate();
    }
  }

  async LoadUrdf() {
    if (this.urdfAttempted || !this.api?.BenchUrdf) {
      return;
    }
    this.urdfAttempted = true;
    const controller = new AbortController();
    this.loadController = controller;
    const { signal } = controller;
    try {
      const payload = await this.api.BenchUrdf({ signal });
      signal.throwIfAborted();
      if (payload.available !== true) {
        this.urdfError = payload.error ?? 'The URDF bundle is unavailable.';
      } else {
        await this.LoadMeshes(payload, signal);
        signal.throwIfAborted();
        this.urdf = payload;
        this.urdfError = null;
      }
    } catch (error) {
      if (signal.aborted) {
        return;
      }
      this.urdfError = error.message;
      this.urdfAttempted = false;
    } finally {
      if (this.loadController === controller) {
        this.loadController = null;
      }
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

  ShowEmptyStage() {
    this.canvas?.Clear();
    this.rendered = false;
    this.lastPose = null;
    this.lastFrame = null;
    const caption = this.$('#bench-caption');
    if (caption) {
      caption.textContent = '';
    }
    this.$('#bench-stage')?.classList.add('is-stale');
  }

  ShowLoss(message, state = 'unavailable') {
    const last = this.lastPose?.missing.size
      ? 'Showing the last partial pose.'
      : 'Showing the last valid pose.';
    this.SetMessage(this.rendered ? `${message} ${last}` : message, state);
    if (!this.rendered) {
      this.ShowEmptyStage();
    } else {
      this.$('#bench-stage')?.classList.add('is-stale');
    }
  }

  ShowUnavailable(message) {
    this.SetLiveness('Telemetry unavailable', 'unavailable');
    this.lastSnapshot = null;
    this.deadline = 0;
    this.ShowLoss(message);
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
      this.ShowEmptyStage();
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
      expired
        ? 'Telemetry expired'
        : backend === 'sim'
          ? 'Live simulation telemetry'
          : 'Live telemetry',
      expired ? 'expired' : 'live',
    );

    if (expired) {
      this.ShowLoss(
        `Telemetry expired.${snapshot.stale_reason ? ` ${snapshot.stale_reason}` : ''}`,
        'expired',
      );
      return;
    }

    if (backend !== 'real' && backend !== 'sim') {
      this.ShowLoss('Live pose visualization requires a Real or Sim runtime.');
      return;
    }

    this.RenderPose(snapshot, sample, stateName, actionName, backend);
  }

  RenderPose(snapshot, sample, stateName, actionName, backend = 'real') {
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
        backend,
        measured_q: selected.measuredQ,
        joint_valid: selected.jointValid,
      },
      snapshot.imu,
    );
    if (!pose.ok) {
      this.ShowLoss(pose.error);
      return;
    }
    const stamp = String(sample.stamp_us ?? '');
    const sequence = String(sample.state_seq ?? '?');
    const frame = `${stamp}/${sequence}`;
    const usesMesh = this.canvas?.usesMesh === true;
    if (frame !== this.lastFrame || usesMesh !== this.lastFrameUsedMesh) {
      if (!this.canvas?.Draw(this.model, pose)) {
        return;
      }
      if (this.canvas.missingMesh !== null) {
        this.ShowLoss(`The mesh was not loaded: ${this.canvas.missingMesh}`);
        return;
      }
      this.rendered = true;
      this.lastPose = pose;
      this.lastFrame = frame;
      this.lastFrameUsedMesh = usesMesh;
      const caption = this.$('#bench-caption');
      if (caption) {
        const runtimeLabel = backend === 'sim' ? 'Sim' : 'Real';
        const fallback = usesMesh ? '' : ' · Skeleton only';
        const seconds = Number(stamp) / 1e6;
        const time = Number.isFinite(seconds) ? seconds.toFixed(3) : '?';
        caption.textContent = `${runtimeLabel} · ${stateName} / ${actionName} · Sample ${time} s${fallback}`;
      }
    }
    this.$('#bench-stage')?.classList.remove('is-stale');
    if (pose.missing.size) {
      this.SetMessage(
        `Partial pose · No measurement for ${[...pose.missing].join(', ')}. Orange links use a 0° reference at missing joints.`,
        'waiting',
      );
    } else if (sample.execution_state === 5 && sample.bench_ready !== true) {
      this.SetMessage(
        backend === 'sim'
          ? 'Bench is latched. Waiting for the simulated backend to report fresh Bench evidence.'
          : 'Bench is latched. Waiting for every configured axis to report fresh standby evidence.',
        'waiting',
      );
    } else {
      this.SetMessage(
        backend === 'sim'
          ? 'Measured angles from the current simulation sample.'
          : 'Measured angles from the current runtime sample.',
        'ready',
      );
    }
  }
}

export const BenchPose = { BenchPoseView };
