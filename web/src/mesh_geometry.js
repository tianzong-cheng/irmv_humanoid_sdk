/**
 * Bounded local mesh parsing for the Bench pose view.
 *
 * URDF meshes are fetched only from the confined localhost bundle. STL
 * (binary and ASCII) and OBJ are interpreted exactly; any other format is
 * refused rather than replaced with a placeholder shape.
 *
 * The worker path parses straight into one flat, non-indexed triangle buffer so
 * a large mesh never builds a tree of per-vertex JavaScript objects. The legacy
 * `ParseMesh` shape stays available for the existing node tests.
 */

export const MAX_MESH_BYTES = 64 * 1024 * 1024;
export const MAX_MESH_TRIANGLES = 500_000;

const MAX_FLOAT32 = 3.4028234663852886e38;

function DecodeText(data) {
  if (typeof data === 'string') {
    return data;
  }
  const bytes =
    data instanceof Uint8Array
      ? data
      : new Uint8Array(
          data.buffer ?? data,
          data.byteOffset ?? 0,
          data.byteLength,
        );
  return new TextDecoder().decode(bytes);
}

function Bytes(data) {
  if (typeof data === 'string') {
    return new TextEncoder().encode(data);
  }
  return data instanceof Uint8Array
    ? data
    : new Uint8Array(
        data.buffer ?? data,
        data.byteOffset ?? 0,
        data.byteLength,
      );
}

function Finite(value, label) {
  if (!Number.isFinite(value)) {
    throw new Error(`${label} is not finite`);
  }
  if (Math.abs(value) > MAX_FLOAT32) {
    throw new Error(`${label} is outside the single-precision range`);
  }
  return value;
}

class FloatList {
  constructor(capacity = 3) {
    this.values = new Float32Array(Math.max(3, capacity));
    this.length = 0;
  }

  Push(value) {
    if (this.length === this.values.length) {
      const next = new Float32Array(this.values.length * 2);
      next.set(this.values);
      this.values = next;
    }
    this.values[this.length] = value;
    this.length += 1;
  }

  ToArray() {
    return this.values.slice(0, this.length);
  }
}

function IsSpace(code) {
  return (
    code === 32 ||
    code === 9 ||
    code === 10 ||
    code === 11 ||
    code === 12 ||
    code === 13 ||
    (code > 127 && /\s/.test(String.fromCharCode(code)))
  );
}

function IsLineBreak(code) {
  return code === 10 || code === 13;
}

function MeshBounds(positions) {
  let minX = Infinity;
  let minY = Infinity;
  let minZ = Infinity;
  let maxX = -Infinity;
  let maxY = -Infinity;
  let maxZ = -Infinity;
  for (let index = 0; index < positions.length; index += 3) {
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
  return [minX, minY, minZ, maxX, maxY, maxZ];
}

/** Bounds of a flat, non-indexed triangle buffer as six local scalars. */
export function ComputeMeshBounds(positions) {
  if (!(positions instanceof Float32Array)) {
    throw new Error('the mesh positions are not a float32 buffer');
  }
  if (positions.length === 0 || positions.length % 9 !== 0) {
    throw new Error('the mesh positions are not a complete triangle list');
  }
  return MeshBounds(positions);
}

function ParseBinaryStl(data) {
  const bytes = Bytes(data);
  if (bytes.byteLength < 84) {
    throw new Error('the binary STL is shorter than its header');
  }
  const view = new DataView(bytes.buffer, bytes.byteOffset, bytes.byteLength);
  const count = view.getUint32(80, true);
  if (count === 0 || count > MAX_MESH_TRIANGLES) {
    throw new Error(`the binary STL triangle count is not usable: ${count}`);
  }
  if (84 + count * 50 !== bytes.byteLength) {
    throw new Error('the binary STL length does not match its triangle count');
  }
  const positions = new Float32Array(count * 9);
  let target = 0;
  for (let triangle = 0; triangle < count; triangle += 1) {
    let source = 84 + triangle * 50 + 12;
    for (let value = 0; value < 9; value += 1) {
      positions[target] = Finite(view.getFloat32(source, true), 'STL vertex');
      target += 1;
      source += 4;
    }
  }
  return positions;
}

function ParseTextStl(data) {
  const text = DecodeText(data);
  const values = new FloatList(3072);
  const expression = /\bvertex\s+(\S+)\s+(\S+)\s+(\S+)/g;
  let match;
  while ((match = expression.exec(text)) !== null) {
    values.Push(Finite(Number(match[1]), 'STL vertex'));
    values.Push(Finite(Number(match[2]), 'STL vertex'));
    values.Push(Finite(Number(match[3]), 'STL vertex'));
    if (values.length > MAX_MESH_TRIANGLES * 9) {
      throw new Error('the ASCII STL has too many vertices');
    }
  }
  if (values.length === 0 || values.length % 9 !== 0) {
    throw new Error('the ASCII STL does not contain complete triangles');
  }
  return values.ToArray();
}

function ParseStl(data) {
  const bytes = Bytes(data);
  if (bytes.byteLength >= 84) {
    const view = new DataView(bytes.buffer, bytes.byteOffset, bytes.byteLength);
    const count = view.getUint32(80, true);
    if (count > 0 && 84 + count * 50 === bytes.byteLength) {
      return ParseBinaryStl(bytes);
    }
  }
  return ParseTextStl(bytes);
}

function PushObjVertex(positions, vertices, index) {
  const offset = index * 3;
  positions.Push(vertices.values[offset]);
  positions.Push(vertices.values[offset + 1]);
  positions.Push(vertices.values[offset + 2]);
}

function PushObjTriangle(positions, vertices, first, second, third) {
  PushObjVertex(positions, vertices, first);
  PushObjVertex(positions, vertices, second);
  PushObjVertex(positions, vertices, third);
  if (positions.length > MAX_MESH_TRIANGLES * 9) {
    throw new Error('the OBJ has too many triangles');
  }
}

function ObjFaceIndex(token, vertexCount) {
  const slash = token.indexOf('/');
  const rawIndex = Number(slash === -1 ? token : token.slice(0, slash));
  if (!Number.isInteger(rawIndex) || rawIndex === 0) {
    throw new Error(`an OBJ face index is invalid: ${token}`);
  }
  const index = rawIndex < 0 ? vertexCount + rawIndex : rawIndex - 1;
  if (index < 0 || index >= vertexCount) {
    throw new Error(`an OBJ face index is outside its vertices: ${token}`);
  }
  return index;
}

function ParseObj(data) {
  const text = DecodeText(data);
  const vertices = new FloatList(3072);
  const positions = new FloatList(3072);
  let cursor = 0;
  while (cursor < text.length) {
    let code = text.charCodeAt(cursor);
    while (cursor < text.length && IsSpace(code)) {
      cursor += 1;
      code = text.charCodeAt(cursor);
    }
    if (cursor >= text.length) {
      break;
    }
    if (code === 35) {
      while (cursor < text.length && !IsLineBreak(text.charCodeAt(cursor))) {
        cursor += 1;
      }
      continue;
    }
    const tokenStart = cursor;
    while (cursor < text.length && !IsSpace(text.charCodeAt(cursor))) {
      cursor += 1;
    }
    const tokenLength = cursor - tokenStart;
    const token = text.charCodeAt(tokenStart);
    if (tokenLength === 1 && token === 118) {
      let components = 0;
      while (cursor < text.length) {
        code = text.charCodeAt(cursor);
        if (IsLineBreak(code)) {
          break;
        }
        while (cursor < text.length && IsSpace(code) && !IsLineBreak(code)) {
          cursor += 1;
          code = text.charCodeAt(cursor);
        }
        if (cursor >= text.length || IsLineBreak(code)) {
          break;
        }
        const valueStart = cursor;
        while (cursor < text.length && !IsSpace(text.charCodeAt(cursor))) {
          cursor += 1;
        }
        if (components < 3) {
          vertices.Push(
            Finite(Number(text.slice(valueStart, cursor)), 'OBJ vertex'),
          );
        }
        components += 1;
      }
      if (components < 3) {
        throw new Error('an OBJ vertex is incomplete');
      }
    } else if (tokenLength === 1 && token === 102) {
      const vertexCount = vertices.length / 3;
      let faceCount = 0;
      let first = 0;
      let previous = 0;
      while (cursor < text.length) {
        code = text.charCodeAt(cursor);
        if (IsLineBreak(code)) {
          break;
        }
        while (cursor < text.length && IsSpace(code) && !IsLineBreak(code)) {
          cursor += 1;
          code = text.charCodeAt(cursor);
        }
        if (cursor >= text.length || IsLineBreak(code)) {
          break;
        }
        const valueStart = cursor;
        while (cursor < text.length && !IsSpace(text.charCodeAt(cursor))) {
          cursor += 1;
        }
        const index = ObjFaceIndex(text.slice(valueStart, cursor), vertexCount);
        if (faceCount === 0) {
          first = index;
        } else if (faceCount === 1) {
          previous = index;
        } else {
          PushObjTriangle(positions, vertices, first, previous, index);
          previous = index;
        }
        faceCount += 1;
      }
      if (faceCount < 3) {
        throw new Error('an OBJ face has fewer than three vertices');
      }
    }
    while (cursor < text.length && !IsLineBreak(text.charCodeAt(cursor))) {
      cursor += 1;
    }
  }
  if (positions.length === 0) {
    throw new Error('the OBJ has no usable faces');
  }
  return positions.ToArray();
}

function MeshByteLength(data) {
  if (typeof data === 'string') {
    return data.length;
  }
  return data instanceof Uint8Array
    ? data.byteLength
    : (data.byteLength ?? data.buffer?.byteLength ?? 0);
}

/**
 * Parse one bounded mesh into a flat, non-indexed GPU buffer.
 *
 * @param {string} path Asset path; its extension selects the parser.
 * @param {ArrayBuffer|Uint8Array|string} data
 * @returns {{ok:true, positions:Float32Array, bounds:number[]}|{ok:false, error:string}}
 */
export function ParseMeshGeometry(path, data) {
  const extension = String(path).split('.').pop()?.toLowerCase() ?? '';
  try {
    if (MeshByteLength(data) > MAX_MESH_BYTES) {
      throw new Error('the mesh is larger than 64 MiB');
    }
    if (extension !== 'stl' && extension !== 'obj') {
      throw new Error(
        `the mesh format is unsupported: .${extension || '(none)'}`,
      );
    }
    const positions = extension === 'stl' ? ParseStl(data) : ParseObj(data);
    return { ok: true, positions, bounds: MeshBounds(positions) };
  } catch (error) {
    return { ok: false, error: error.message };
  }
}

/**
 * @param {string} path Asset path; its extension selects the parser.
 * @param {ArrayBuffer|Uint8Array|string} data
 * @returns {{ok:true, triangles:number[][][]}|{ok:false, error:string}}
 */
export function ParseMesh(path, data) {
  const parsed = ParseMeshGeometry(path, data);
  if (!parsed.ok) {
    return parsed;
  }
  const { positions } = parsed;
  const count = positions.length / 9;
  const triangles = new Array(count);
  for (let triangle = 0; triangle < count; triangle += 1) {
    const offset = triangle * 9;
    triangles[triangle] = [
      [positions[offset], positions[offset + 1], positions[offset + 2]],
      [positions[offset + 3], positions[offset + 4], positions[offset + 5]],
      [positions[offset + 6], positions[offset + 7], positions[offset + 8]],
    ];
  }
  return { ok: true, triangles };
}

/** Apply a URDF visual rotation and origin to parsed local triangles. */
export function TransformMesh(triangles, rotation, center, scale = [1, 1, 1]) {
  return triangles.map((triangle) =>
    triangle.map((point) => {
      const local = [
        point[0] * scale[0],
        point[1] * scale[1],
        point[2] * scale[2],
      ];
      return [
        center[0] +
          rotation[0][0] * local[0] +
          rotation[0][1] * local[1] +
          rotation[0][2] * local[2],
        center[1] +
          rotation[1][0] * local[0] +
          rotation[1][1] * local[1] +
          rotation[1][2] * local[2],
        center[2] +
          rotation[2][0] * local[0] +
          rotation[2][1] * local[1] +
          rotation[2][2] * local[2],
      ];
    }),
  );
}

/**
 * Bound a display mesh with deterministic vertex clustering.
 *
 * The finest cubic grid whose welded triangle count fits `maxTriangles` wins.
 * Collapsed triangles and duplicate welded faces are dropped. This is a
 * presentation-only LOD: measurements and bounds stay exact.
 *
 * @param {Float32Array} positions Non-indexed triangle vertices.
 * @param {number[]} bounds `[minX,minY,minZ,maxX,maxY,maxZ]`.
 * @param {number} maxTriangles Positive display budget.
 * @returns {Float32Array}
 */
export function LimitMeshTriangles(positions, bounds, maxTriangles) {
  const budget = Math.max(1, Math.floor(maxTriangles));
  const count = positions.length / 9;
  if (count <= budget) {
    return positions;
  }
  const size = Math.max(
    bounds[3] - bounds[0],
    bounds[4] - bounds[1],
    bounds[5] - bounds[2],
  );
  if (!(size > 0)) {
    return positions;
  }
  let fallback = positions;
  for (const resolution of [96, 64, 48, 32, 24, 16, 12, 8, 6, 4, 2]) {
    const clustered = ClusterTriangles(positions, bounds, size / resolution);
    fallback = clustered;
    if (clustered.length / 9 <= budget) {
      break;
    }
  }
  return fallback;
}

function ClusterTriangles(positions, bounds, cell) {
  const seen = new Set();
  const output = new Float32Array(positions.length);
  let length = 0;
  const cellOf = (value, start) => Math.floor((value - start) / cell);
  for (let offset = 0; offset < positions.length; offset += 9) {
    const cells = [];
    for (let corner = 0; corner < 3; corner += 1) {
      const base = offset + corner * 3;
      cells.push([
        cellOf(positions[base], bounds[0]),
        cellOf(positions[base + 1], bounds[1]),
        cellOf(positions[base + 2], bounds[2]),
      ]);
    }
    if (
      SameCell(cells[0], cells[1]) ||
      SameCell(cells[1], cells[2]) ||
      SameCell(cells[0], cells[2])
    ) {
      continue;
    }
    const key = cells
      .map(([x, y, z]) => `${x},${y},${z}`)
      .sort()
      .join('|');
    if (seen.has(key)) {
      continue;
    }
    seen.add(key);
    for (const [x, y, z] of cells) {
      output[length++] = Math.min(
        bounds[3],
        Math.max(bounds[0], bounds[0] + (x + 0.5) * cell),
      );
      output[length++] = Math.min(
        bounds[4],
        Math.max(bounds[1], bounds[1] + (y + 0.5) * cell),
      );
      output[length++] = Math.min(
        bounds[5],
        Math.max(bounds[2], bounds[2] + (z + 0.5) * cell),
      );
    }
  }
  return output.subarray(0, length);
}

function SameCell(a, b) {
  return a[0] === b[0] && a[1] === b[1] && a[2] === b[2];
}

export const MeshGeometry = {
  ParseMesh,
  ParseMeshGeometry,
  TransformMesh,
  ComputeMeshBounds,
  LimitMeshTriangles,
};
