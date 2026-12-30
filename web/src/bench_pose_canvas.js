/**
 * Bench pose rendering: bounded display meshes through a small WebGL scene and
 * measured skeleton, primitives, axes and labels through a 2D overlay.
 *
 * Mesh positions and bounds are uploaded once per asset path. Every frame only
 * transforms the shared geometry with a per-visual model matrix; no vertex is
 * read or rewritten on the CPU. Mesh visuals are presentation-simplified by
 * the loader to a bounded triangle budget; measured angles and primitive
 * shapes stay exact. If WebGL is unavailable or lost, the overlay falls back to
 * the bounded visual AABBs, primitives and skeleton and never approximates the
 * mesh with Canvas 2D triangles.
 */

import { Multiply, RotationRollPitchYaw } from './bench_pose_model.js';

const CAMERA_YAW = (-35 * Math.PI) / 180;
const CAMERA_PITCH = (24 * Math.PI) / 180;
const COS_YAW = Math.cos(CAMERA_YAW);
const SIN_YAW = Math.sin(CAMERA_YAW);
const COS_PITCH = Math.cos(CAMERA_PITCH);
const SIN_PITCH = Math.sin(CAMERA_PITCH);

// Screen right × screen up points toward the camera (increasing depth).
const CAMERA_X = [-COS_YAW, -SIN_YAW, 0];
const CAMERA_Y = [SIN_YAW * SIN_PITCH, -COS_YAW * SIN_PITCH, COS_PITCH];
const CAMERA_Z = [-SIN_YAW * COS_PITCH, COS_YAW * COS_PITCH, SIN_PITCH];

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

const CYLINDER_SEGMENTS = 32;
const ESTIMATED_COLOR = [0.94, 0.58, 0.22];
const MESH_COLOR = [0.41, 0.72, 0.8];
const GROUND_DIVISIONS = 16;
const GROUND_PLANE_COLOR = [0.28, 0.38, 0.47];
const GROUND_GRID_COLOR = [0.55, 0.66, 0.75];
const GROUND_PLANE_ALPHA = 0.22;
const GROUND_GRID_ALPHA = 0.5;
const LIGHT_DIRECTION = [-0.36, -0.55, 0.75];
const LIGHT_LENGTH = Math.hypot(...LIGHT_DIRECTION);
const LIGHT = LIGHT_DIRECTION.map((value) => value / LIGHT_LENGTH);

const VERTEX_SOURCE = `
attribute vec3 aPosition;
uniform mat4 uModel;
uniform vec3 uCameraX;
uniform vec3 uCameraY;
uniform vec3 uCameraZ;
uniform vec2 uScale;
uniform vec2 uCenter;
uniform vec2 uDepth;
varying vec3 vWorld;
void main() {
  vec4 world = uModel * vec4(aPosition, 1.0);
  vWorld = world.xyz;
  float cx = dot(world.xyz, uCameraX);
  float cy = dot(world.xyz, uCameraY);
  float cz = dot(world.xyz, uCameraZ);
  gl_Position = vec4(
    (cx - uCenter.x) * uScale.x,
    (cy + uCenter.y) * uScale.y,
    1.0 - (cz - uDepth.x) * uDepth.y,
    1.0
  );
}
`;

function FragmentSource(derivatives) {
  return `${derivatives ? '#extension GL_OES_standard_derivatives : enable\n' : ''}
precision mediump float;
uniform vec3 uColor;
uniform vec3 uLight;
uniform float uUnlit;
uniform float uAlpha;
varying vec3 vWorld;
void main() {
  float light = 1.0;
#ifdef GL_OES_standard_derivatives
  if (uUnlit < 0.5) {
    vec3 normal = cross(dFdx(vWorld), dFdy(vWorld));
    float length = length(normal);
    if (length > 0.000001) {
      light = 0.35 + 0.65 * abs(dot(normal / length, uLight));
    }
  }
#endif
  gl_FragColor = vec4(uColor * light, uAlpha);
}
`;
}

function Dot(a, b) {
  return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}

export function Project(point) {
  // Use the WebGL basis directly. Canvas Y increases downward.
  return {
    x: Dot(point, CAMERA_X),
    y: -Dot(point, CAMERA_Y),
    depth: Dot(point, CAMERA_Z),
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

function BoundsCorners(bounds, scale, rotation, center) {
  const corners = [];
  for (const sx of [-1, 1]) {
    for (const sy of [-1, 1]) {
      for (const sz of [-1, 1]) {
        corners.push(
          WorldPoint(
            [
              (sx < 0 ? bounds[0] : bounds[3]) * scale[0],
              (sy < 0 ? bounds[1] : bounds[4]) * scale[1],
              (sz < 0 ? bounds[2] : bounds[5]) * scale[2],
            ],
            rotation,
            center,
          ),
        );
      }
    }
  }
  return corners;
}

function CompileShader(gl, type, source) {
  const shader = gl.createShader(type);
  if (!shader) {
    return null;
  }
  gl.shaderSource(shader, source);
  gl.compileShader(shader);
  if (!gl.getShaderParameter(shader, gl.COMPILE_STATUS)) {
    gl.deleteShader(shader);
    return null;
  }
  return shader;
}

function BuildProgram(gl) {
  const derivatives = gl.getExtension('OES_standard_derivatives');
  const vertex = CompileShader(gl, gl.VERTEX_SHADER, VERTEX_SOURCE);
  const fragment = CompileShader(
    gl,
    gl.FRAGMENT_SHADER,
    FragmentSource(Boolean(derivatives)),
  );
  if (!vertex || !fragment) {
    if (vertex) gl.deleteShader(vertex);
    if (fragment) gl.deleteShader(fragment);
    return null;
  }
  const program = gl.createProgram();
  if (!program) {
    gl.deleteShader(vertex);
    gl.deleteShader(fragment);
    return null;
  }
  gl.attachShader(program, vertex);
  gl.attachShader(program, fragment);
  gl.linkProgram(program);
  gl.deleteShader(vertex);
  gl.deleteShader(fragment);
  if (!gl.getProgramParameter(program, gl.LINK_STATUS)) {
    gl.deleteProgram(program);
    return null;
  }
  return program;
}

function SizeCanvas(canvas, context) {
  if (!canvas) {
    return { width: 0, height: 0 };
  }
  const ratio = globalThis.devicePixelRatio || 1;
  const width = canvas.clientWidth;
  const height = canvas.clientHeight;
  const bufferWidth = Math.max(1, Math.round(width * ratio));
  const bufferHeight = Math.max(1, Math.round(height * ratio));
  if (canvas.width !== bufferWidth) {
    canvas.width = bufferWidth;
  }
  if (canvas.height !== bufferHeight) {
    canvas.height = bufferHeight;
  }
  if (context) {
    context.setTransform(ratio, 0, 0, ratio, 0, 0);
    context.clearRect(0, 0, width, height);
  }
  return { width, height };
}

function NormalizeBounds(bounds, positions) {
  if (
    bounds &&
    bounds.length === 6 &&
    [...bounds].every((value) => Number.isFinite(value)) &&
    bounds[0] <= bounds[3] &&
    bounds[1] <= bounds[4] &&
    bounds[2] <= bounds[5]
  ) {
    return [bounds[0], bounds[1], bounds[2], bounds[3], bounds[4], bounds[5]];
  }
  let minX = Infinity;
  let minY = Infinity;
  let minZ = Infinity;
  let maxX = -Infinity;
  let maxY = -Infinity;
  let maxZ = -Infinity;
  for (let index = 0; index + 2 < positions.length; index += 3) {
    const x = positions[index];
    const y = positions[index + 1];
    const z = positions[index + 2];
    if (x < minX) minX = x;
    if (y < minY) minY = y;
    if (z < minZ) minZ = z;
    if (x > maxX) maxX = x;
    if (y > maxY) maxY = y;
    if (z > maxZ) maxZ = z;
  }
  if (![minX, minY, minZ, maxX, maxY, maxZ].every(Number.isFinite)) {
    return null;
  }
  return [minX, minY, minZ, maxX, maxY, maxZ];
}

export class PoseCanvas {
  constructor(overlayCanvas, meshCanvas) {
    this.overlayCanvas = overlayCanvas ?? null;
    this.meshCanvas = meshCanvas ?? null;
    this.context = overlayCanvas?.getContext('2d') ?? null;
    this.gl = null;
    this.program = null;
    this.locations = null;
    this.usesMesh = false;
    this.contextLost = false;
    this.meshes = new Map();
    this.drawnMeshTriangles = 0;
    this.missingMesh = null;
    this.lastModel = null;
    this.lastPose = null;
    this.lastGround = null;
    this.modelMatrix = new Float32Array(16);
    this.groundPlaneBuffer = null;
    this.groundGridBuffer = null;
    this.groundPlaneCount = 6;
    this.groundGridCount = 0;
    this.boundLost = (event) => this.HandleContextLost(event);
    this.boundRestored = () => this.HandleContextRestored();
    if (this.meshCanvas?.addEventListener) {
      this.meshCanvas.addEventListener(
        'webglcontextlost',
        this.boundLost,
        false,
      );
      this.meshCanvas.addEventListener(
        'webglcontextrestored',
        this.boundRestored,
        false,
      );
    }
    this.InitWebGL();
  }

  InitWebGL() {
    const canvas = this.meshCanvas;
    if (!canvas) {
      this.usesMesh = false;
      return false;
    }
    let gl = this.gl;
    if (!gl || gl.isContextLost()) {
      try {
        gl =
          canvas.getContext('webgl', {
            alpha: true,
            antialias: true,
            depth: true,
            premultipliedAlpha: true,
            preserveDrawingBuffer: false,
          }) ??
          canvas.getContext('experimental-webgl', {
            alpha: true,
            antialias: true,
            depth: true,
            premultipliedAlpha: true,
            preserveDrawingBuffer: false,
          });
      } catch {
        gl = null;
      }
    }
    if (!gl) {
      this.gl = null;
      this.usesMesh = false;
      return false;
    }
    const program = BuildProgram(gl);
    if (!program) {
      this.gl = gl;
      this.program = null;
      this.locations = null;
      this.usesMesh = false;
      return false;
    }
    this.gl = gl;
    this.program = program;
    this.locations = {
      position: gl.getAttribLocation(program, 'aPosition'),
      model: gl.getUniformLocation(program, 'uModel'),
      cameraX: gl.getUniformLocation(program, 'uCameraX'),
      cameraY: gl.getUniformLocation(program, 'uCameraY'),
      cameraZ: gl.getUniformLocation(program, 'uCameraZ'),
      scale: gl.getUniformLocation(program, 'uScale'),
      center: gl.getUniformLocation(program, 'uCenter'),
      depth: gl.getUniformLocation(program, 'uDepth'),
      color: gl.getUniformLocation(program, 'uColor'),
      light: gl.getUniformLocation(program, 'uLight'),
      unlit: gl.getUniformLocation(program, 'uUnlit'),
      alpha: gl.getUniformLocation(program, 'uAlpha'),
    };
    this.CreateGroundBuffers(gl);
    this.usesMesh = true;
    return true;
  }

  CreateGroundBuffers(gl) {
    if (!this.groundPlaneBuffer) {
      const plane = gl.createBuffer();
      if (plane) {
        gl.bindBuffer(gl.ARRAY_BUFFER, plane);
        gl.bufferData(
          gl.ARRAY_BUFFER,
          new Float32Array([
            -1, -1, 0, 1, -1, 0, 1, 1, 0, -1, -1, 0, 1, 1, 0, -1, 1, 0,
          ]),
          gl.STATIC_DRAW,
        );
        this.groundPlaneBuffer = plane;
      }
    }
    if (!this.groundGridBuffer) {
      const lines = [];
      for (let index = 0; index <= GROUND_DIVISIONS; index += 1) {
        const value = (index / GROUND_DIVISIONS) * 2 - 1;
        lines.push(value, -1, 0, value, 1, 0);
        lines.push(-1, value, 0, 1, value, 0);
      }
      this.groundGridCount = lines.length / 3;
      const grid = gl.createBuffer();
      if (grid) {
        gl.bindBuffer(gl.ARRAY_BUFFER, grid);
        gl.bufferData(gl.ARRAY_BUFFER, new Float32Array(lines), gl.STATIC_DRAW);
        this.groundGridBuffer = grid;
      }
    }
    gl.bindBuffer(gl.ARRAY_BUFFER, null);
  }

  HandleContextLost(event) {
    event.preventDefault();
    this.contextLost = true;
    this.usesMesh = false;
    this.drawnMeshTriangles = 0;
    this.groundPlaneBuffer = null;
    this.groundGridBuffer = null;
    for (const entry of this.meshes.values()) {
      entry.buffer = null;
    }
  }

  HandleContextRestored() {
    this.contextLost = false;
    if (!this.InitWebGL()) {
      return;
    }
    for (const entry of this.meshes.values()) {
      this.UploadMesh(entry);
    }
    if (this.lastModel && this.lastPose) {
      this.Draw(this.lastModel, this.lastPose);
    }
  }

  UploadMesh(entry) {
    const { gl } = this;
    if (!gl || gl.isContextLost()) {
      entry.buffer = null;
      return false;
    }
    if (entry.buffer) {
      gl.deleteBuffer(entry.buffer);
      entry.buffer = null;
    }
    const buffer = gl.createBuffer();
    if (!buffer) {
      return false;
    }
    gl.bindBuffer(gl.ARRAY_BUFFER, buffer);
    gl.bufferData(gl.ARRAY_BUFFER, entry.positions, gl.STATIC_DRAW);
    entry.buffer = buffer;
    return true;
  }

  /**
   * Cache one parsed mesh. Repeating the same `positions` object keeps the
   * existing GPU buffer; a new payload for a path replaces it.
   * @returns {boolean} whether the payload was usable.
   */
  SetMesh(path, { positions, bounds } = {}) {
    if (typeof path !== 'string' || path === '' || !positions) {
      return false;
    }
    let data;
    if (positions instanceof Float32Array) {
      data = positions;
    } else if (positions instanceof ArrayBuffer) {
      data = new Float32Array(positions);
    } else {
      data = new Float32Array(positions);
    }
    if (data.length === 0 || data.length % 9 !== 0) {
      return false;
    }
    if (!data.every(Number.isFinite)) {
      return false;
    }
    const existing = this.meshes.get(path);
    if (existing && existing.positions === data) {
      return true;
    }
    const normalized = NormalizeBounds(bounds, data);
    if (!normalized) {
      return false;
    }
    if (existing?.buffer && this.gl && !this.gl.isContextLost()) {
      this.gl.deleteBuffer(existing.buffer);
    }
    const entry = {
      path,
      positions: data,
      bounds: normalized,
      count: data.length / 3,
      buffer: null,
    };
    this.meshes.set(path, entry);
    this.UploadMesh(entry);
    return true;
  }

  Clear() {
    const { context, overlayCanvas, meshCanvas, gl } = this;
    SizeCanvas(overlayCanvas, context);
    SizeCanvas(meshCanvas, null);
    if (gl && !gl.isContextLost()) {
      const width = Math.max(1, gl.drawingBufferWidth);
      const height = Math.max(1, gl.drawingBufferHeight);
      gl.viewport(0, 0, width, height);
      gl.clearColor(0, 0, 0, 0);
      gl.clear(gl.COLOR_BUFFER_BIT | gl.DEPTH_BUFFER_BIT);
    }
    this.drawnMeshTriangles = 0;
    this.missingMesh = null;
    this.lastGround = null;
  }

  Draw(model, pose) {
    this.Clear();
    this.lastModel = model;
    this.lastPose = pose;
    const { context, overlayCanvas } = this;
    if (!model || !pose || !context || !overlayCanvas) {
      return false;
    }
    const width = overlayCanvas.clientWidth;
    const height = overlayCanvas.clientHeight;
    if (width <= 0 || height <= 0) {
      return false;
    }

    const items = [];
    let minX = Infinity;
    let maxX = -Infinity;
    let minY = Infinity;
    let maxY = -Infinity;
    let minDepth = Infinity;
    let maxDepth = -Infinity;
    let minWorldX = Infinity;
    let maxWorldX = -Infinity;
    let minWorldY = Infinity;
    let maxWorldY = -Infinity;
    let minWorldZ = Infinity;
    let maxWorldZ = -Infinity;
    const addPoint = (point) => {
      const projected = Project(point);
      if (projected.x < minX) minX = projected.x;
      if (projected.x > maxX) maxX = projected.x;
      if (projected.y < minY) minY = projected.y;
      if (projected.y > maxY) maxY = projected.y;
      if (projected.depth < minDepth) minDepth = projected.depth;
      if (projected.depth > maxDepth) maxDepth = projected.depth;
      if (point[0] < minWorldX) minWorldX = point[0];
      if (point[0] > maxWorldX) maxWorldX = point[0];
      if (point[1] < minWorldY) minWorldY = point[1];
      if (point[1] > maxWorldY) maxWorldY = point[1];
      if (point[2] < minWorldZ) minWorldZ = point[2];
      if (point[2] > maxWorldZ) maxWorldZ = point[2];
    };

    for (const [name, transform] of pose.transforms) {
      addPoint(transform.position);
      const { estimated } = transform;
      const link = model.links.get(name);
      for (const visual of link?.visuals ?? []) {
        const geometry = visual.geometry;
        if (!geometry) {
          continue;
        }
        const frame = VisualFrame(visual, transform);
        if (geometry.type === 'mesh') {
          const entry = this.meshes.get(geometry.path);
          if (!entry) {
            // In fallback mode meshes are intentionally not loaded; the
            // overlay's skeleton and caption already say so.
            if (this.usesMesh) {
              this.missingMesh = geometry.path;
            }
            continue;
          }
          const scale = geometry.scale ?? [1, 1, 1];
          const corners = BoundsCorners(
            entry.bounds,
            scale,
            frame.rotation,
            frame.center,
          );
          for (const corner of corners) {
            addPoint(corner);
          }
          items.push({
            type: 'mesh',
            estimated,
            path: geometry.path,
            frame,
            scale,
            corners,
            triangles: entry.count / 3,
          });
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
          for (const corner of corners) {
            addPoint(corner);
          }
          items.push({ type: 'box', estimated, corners });
        } else if (geometry.type === 'cylinder') {
          const radius = Math.abs(geometry.radius);
          const halfLength = Math.abs(geometry.length) / 2;
          const bottom = [];
          const top = [];
          for (let index = 0; index < CYLINDER_SEGMENTS; index += 1) {
            const angle = (index / CYLINDER_SEGMENTS) * Math.PI * 2;
            const x = Math.cos(angle) * radius;
            const y = Math.sin(angle) * radius;
            bottom.push(
              WorldPoint([x, y, -halfLength], frame.rotation, frame.center),
            );
            top.push(
              WorldPoint([x, y, halfLength], frame.rotation, frame.center),
            );
          }
          for (const point of bottom) {
            addPoint(point);
          }
          for (const point of top) {
            addPoint(point);
          }
          items.push({ type: 'cylinder', estimated, bottom, top });
        } else if (geometry.type === 'sphere') {
          const radius = Math.abs(geometry.radius);
          items.push({
            type: 'sphere',
            estimated,
            center: frame.center,
            radius,
          });
          addPoint([
            frame.center[0] + radius,
            frame.center[1],
            frame.center[2],
          ]);
          addPoint([
            frame.center[0] - radius,
            frame.center[1],
            frame.center[2],
          ]);
          addPoint([
            frame.center[0],
            frame.center[1] + radius,
            frame.center[2],
          ]);
          addPoint([
            frame.center[0],
            frame.center[1] - radius,
            frame.center[2],
          ]);
          addPoint([
            frame.center[0],
            frame.center[1],
            frame.center[2] + radius,
          ]);
          addPoint([
            frame.center[0],
            frame.center[1],
            frame.center[2] - radius,
          ]);
        }
      }
    }
    if (!Number.isFinite(minX) || !Number.isFinite(minY)) {
      return false;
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
    const project = (point) => screen(Project(point));
    const robotSize = Math.max(
      maxWorldX - minWorldX,
      maxWorldY - minWorldY,
      maxWorldZ - minWorldZ,
      0.2,
    );
    const ground = {
      center: [
        (minWorldX + maxWorldX) / 2,
        (minWorldY + maxWorldY) / 2,
        minWorldZ - robotSize * 0.01,
      ],
      halfExtent: robotSize * 1.5,
    };
    const [groundX, groundY, groundZ] = ground.center;
    const groundRadius = ground.halfExtent;
    for (const sx of [-1, 1]) {
      for (const sy of [-1, 1]) {
        const depth = Project([
          groundX + sx * groundRadius,
          groundY + sy * groundRadius,
          groundZ,
        ]).depth;
        if (depth < minDepth) minDepth = depth;
        if (depth > maxDepth) maxDepth = depth;
      }
    }
    const depthSpan = Math.max(1e-3, maxDepth - minDepth);
    const fit = {
      width,
      height,
      scale,
      offsetX,
      offsetY,
      spanX,
      spanY,
      centerX: (minX + maxX) / 2,
      centerY: (minY + maxY) / 2,
      minDepth,
      depthScale: 2 / depthSpan,
    };
    this.lastGround = ground;
    const usesWebGL =
      this.usesMesh &&
      this.gl &&
      !this.gl.isContextLost() &&
      this.program &&
      this.locations;
    if (!usesWebGL) {
      this.DrawGround2D(context, project, ground);
    }

    // A faint reference tripod at the root keeps orientation legible.
    const root = pose.transforms.get(model.rootLink);
    if (root) {
      const base = project(root.position);
      const axes = [
        { rotation: [0, 0, 1], color: '#69c9da' },
        { rotation: [1, 0, 0], color: '#edbd72' },
        { rotation: [0, 1, 0], color: '#ef9bb1' },
      ];
      const axisLength = Math.max(spanX, spanY) * 0.08;
      context.lineWidth = 1;
      for (const axis of axes) {
        const direction = Rotate(axis.rotation, root.rotation);
        const end = project([
          root.position[0] + direction[0] * axisLength,
          root.position[1] + direction[1] * axisLength,
          root.position[2] + direction[2] * axisLength,
        ]);
        context.strokeStyle = axis.color;
        context.beginPath();
        context.moveTo(base.x, base.y);
        context.lineTo(end.x, end.y);
        context.stroke();
      }
    }

    // Box/cylinder/sphere visuals stay cheap 2D primitives; the measured mesh
    // is drawn exactly by WebGL below.
    for (const item of items) {
      context.fillStyle = item.estimated
        ? 'rgba(240, 148, 56, 0.16)'
        : 'rgba(105, 201, 218, 0.10)';
      context.strokeStyle = item.estimated
        ? '#f09438'
        : 'rgba(105, 201, 218, 0.55)';
      context.lineWidth = 1;
      if (item.type === 'mesh') {
        const entry = this.meshes.get(item.path);
        if (this.usesMesh && entry?.buffer) {
          continue;
        }
        // No exact mesh on the CPU: the bounded local AABB is the fallback.
        const corners = item.corners.map(project);
        context.strokeStyle = 'rgba(154, 174, 192, 0.75)';
        context.setLineDash([4, 3]);
        context.beginPath();
        for (const [from, to] of BOX_EDGES) {
          context.moveTo(corners[from].x, corners[from].y);
          context.lineTo(corners[to].x, corners[to].y);
        }
        context.stroke();
        context.setLineDash([]);
      } else if (item.type === 'box') {
        const corners = item.corners.map(project);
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
        const bottom = item.bottom.map(project);
        const top = item.top.map(project);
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
        const center = project(item.center);
        const radius = Math.abs(item.radius) * scale;
        context.beginPath();
        context.arc(center.x, center.y, radius, 0, Math.PI * 2);
        context.fill();
        context.stroke();
      }
    }

    this.RenderMeshes(items, fit, ground);

    // The kinematic skeleton is the measured structure, never decorative.
    context.lineWidth = 2.5;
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
        context.strokeStyle = to.estimated
          ? '#f09438'
          : 'rgba(232, 240, 246, 0.9)';
        const a = project(from.position);
        const b = project(to.position);
        context.beginPath();
        context.moveTo(a.x, a.y);
        context.lineTo(b.x, b.y);
        context.stroke();
        if (joint.type !== 'fixed') {
          context.beginPath();
          context.fillStyle = to.estimated ? '#f09438' : '#83cba8';
          context.arc(b.x, b.y, 3, 0, Math.PI * 2);
          context.fill();
        }
      }
    }

    return true;
  }

  DrawGround2D(context, project, ground) {
    const [centerX, centerY, floorZ] = ground.center;
    const radius = ground.halfExtent;
    const corners = [
      [centerX - radius, centerY - radius, floorZ],
      [centerX + radius, centerY - radius, floorZ],
      [centerX + radius, centerY + radius, floorZ],
      [centerX - radius, centerY + radius, floorZ],
    ].map(project);
    context.fillStyle = 'rgba(154, 174, 192, 0.06)';
    context.strokeStyle = 'rgba(154, 174, 192, 0.28)';
    context.lineWidth = 1;
    context.setLineDash([]);
    context.beginPath();
    context.moveTo(corners[0].x, corners[0].y);
    for (const corner of corners.slice(1)) {
      context.lineTo(corner.x, corner.y);
    }
    context.closePath();
    context.fill();
    context.stroke();
    context.beginPath();
    for (let index = 0; index <= GROUND_DIVISIONS; index += 1) {
      const offset = radius * (2 * (index / GROUND_DIVISIONS) - 1);
      const alongY = [
        project([centerX + offset, centerY - radius, floorZ]),
        project([centerX + offset, centerY + radius, floorZ]),
      ];
      context.moveTo(alongY[0].x, alongY[0].y);
      context.lineTo(alongY[1].x, alongY[1].y);
      const alongX = [
        project([centerX - radius, centerY + offset, floorZ]),
        project([centerX + radius, centerY + offset, floorZ]),
      ];
      context.moveTo(alongX[0].x, alongX[0].y);
      context.lineTo(alongX[1].x, alongX[1].y);
    }
    context.stroke();
  }

  RenderMeshes(items, fit, ground = null) {
    const { gl, program, locations } = this;
    if (!this.usesMesh || !gl || gl.isContextLost() || !program || !locations) {
      return;
    }
    gl.viewport(0, 0, gl.drawingBufferWidth, gl.drawingBufferHeight);
    gl.clearColor(0, 0, 0, 0);
    gl.clear(gl.COLOR_BUFFER_BIT | gl.DEPTH_BUFFER_BIT);
    gl.enable(gl.DEPTH_TEST);
    gl.depthFunc(gl.LEQUAL);
    gl.disable(gl.CULL_FACE);
    gl.disable(gl.BLEND);
    gl.useProgram(program);
    gl.uniform3fv(locations.cameraX, CAMERA_X);
    gl.uniform3fv(locations.cameraY, CAMERA_Y);
    gl.uniform3fv(locations.cameraZ, CAMERA_Z);
    gl.uniform2f(
      locations.scale,
      (2 * fit.scale) / fit.width,
      (2 * fit.scale) / fit.height,
    );
    gl.uniform2f(locations.center, fit.centerX, fit.centerY);
    gl.uniform2f(locations.depth, fit.minDepth, fit.depthScale);
    gl.uniform3fv(locations.light, LIGHT);
    const matrix = this.modelMatrix;
    if (ground && this.groundPlaneBuffer && this.groundGridBuffer) {
      const radius = ground.halfExtent;
      matrix.fill(0);
      matrix[0] = radius;
      matrix[5] = radius;
      matrix[10] = 1;
      matrix[12] = ground.center[0];
      matrix[13] = ground.center[1];
      matrix[14] = ground.center[2];
      matrix[15] = 1;
      gl.uniformMatrix4fv(locations.model, false, matrix);
      gl.disable(gl.DEPTH_TEST);
      gl.depthMask(false);
      gl.enable(gl.BLEND);
      gl.blendFunc(gl.SRC_ALPHA, gl.ONE_MINUS_SRC_ALPHA);
      gl.uniform1f(locations.unlit, 1);
      gl.enableVertexAttribArray(locations.position);
      gl.bindBuffer(gl.ARRAY_BUFFER, this.groundPlaneBuffer);
      gl.vertexAttribPointer(locations.position, 3, gl.FLOAT, false, 0, 0);
      gl.uniform3fv(locations.color, GROUND_PLANE_COLOR);
      gl.uniform1f(locations.alpha, GROUND_PLANE_ALPHA);
      gl.drawArrays(gl.TRIANGLES, 0, this.groundPlaneCount);
      gl.bindBuffer(gl.ARRAY_BUFFER, this.groundGridBuffer);
      gl.vertexAttribPointer(locations.position, 3, gl.FLOAT, false, 0, 0);
      gl.uniform3fv(locations.color, GROUND_GRID_COLOR);
      gl.uniform1f(locations.alpha, GROUND_GRID_ALPHA);
      gl.drawArrays(gl.LINES, 0, this.groundGridCount);
      gl.depthMask(true);
      gl.disable(gl.BLEND);
      gl.enable(gl.DEPTH_TEST);
    }
    gl.uniform1f(locations.unlit, 0);
    gl.uniform1f(locations.alpha, 1);
    for (const item of items) {
      if (item.type !== 'mesh') {
        continue;
      }
      const entry = this.meshes.get(item.path);
      if (!entry?.buffer) {
        continue;
      }
      gl.uniform3fv(
        locations.color,
        item.estimated ? ESTIMATED_COLOR : MESH_COLOR,
      );
      const rotation = item.frame.rotation;
      const scale = item.scale;
      const center = item.frame.center;
      matrix[0] = rotation[0][0] * scale[0];
      matrix[1] = rotation[1][0] * scale[0];
      matrix[2] = rotation[2][0] * scale[0];
      matrix[3] = 0;
      matrix[4] = rotation[0][1] * scale[1];
      matrix[5] = rotation[1][1] * scale[1];
      matrix[6] = rotation[2][1] * scale[1];
      matrix[7] = 0;
      matrix[8] = rotation[0][2] * scale[2];
      matrix[9] = rotation[1][2] * scale[2];
      matrix[10] = rotation[2][2] * scale[2];
      matrix[11] = 0;
      matrix[12] = center[0];
      matrix[13] = center[1];
      matrix[14] = center[2];
      matrix[15] = 1;
      gl.uniformMatrix4fv(locations.model, false, matrix);
      gl.bindBuffer(gl.ARRAY_BUFFER, entry.buffer);
      gl.enableVertexAttribArray(locations.position);
      gl.vertexAttribPointer(locations.position, 3, gl.FLOAT, false, 0, 0);
      gl.drawArrays(gl.TRIANGLES, 0, entry.count);
      this.drawnMeshTriangles += entry.count / 3;
    }
    gl.bindBuffer(gl.ARRAY_BUFFER, null);
    gl.disableVertexAttribArray(locations.position);
  }

  Dispose() {
    const { gl, meshCanvas } = this;
    if (gl && !gl.isContextLost()) {
      for (const entry of this.meshes.values()) {
        if (entry.buffer) {
          gl.deleteBuffer(entry.buffer);
        }
      }
      if (this.groundPlaneBuffer) {
        gl.deleteBuffer(this.groundPlaneBuffer);
      }
      if (this.groundGridBuffer) {
        gl.deleteBuffer(this.groundGridBuffer);
      }
      if (this.program) {
        gl.deleteProgram(this.program);
      }
    }
    this.meshes.clear();
    this.groundPlaneBuffer = null;
    this.groundGridBuffer = null;
    this.lastGround = null;
    this.program = null;
    this.locations = null;
    this.gl = null;
    this.usesMesh = false;
    this.lastModel = null;
    this.lastPose = null;
    if (meshCanvas?.removeEventListener) {
      meshCanvas.removeEventListener('webglcontextlost', this.boundLost, false);
      meshCanvas.removeEventListener(
        'webglcontextrestored',
        this.boundRestored,
        false,
      );
    }
  }
}

export const BenchPoseCanvas = { PoseCanvas };
