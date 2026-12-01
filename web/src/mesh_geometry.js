/**
 * Bounded local mesh parsing for the Bench pose view.
 *
 * URDF meshes are fetched only from the confined localhost bundle. STL
 * (binary and ASCII) and OBJ are interpreted exactly; any other format is
 * refused rather than replaced with a placeholder shape.
 */

const MAX_TRIANGLES = 500_000;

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
  return value;
}

function ParseBinaryStl(data) {
  const bytes = Bytes(data);
  if (bytes.byteLength < 84) {
    throw new Error('the binary STL is shorter than its header');
  }
  const view = new DataView(bytes.buffer, bytes.byteOffset, bytes.byteLength);
  const count = view.getUint32(80, true);
  if (count === 0 || count > MAX_TRIANGLES) {
    throw new Error(`the binary STL triangle count is not usable: ${count}`);
  }
  if (84 + count * 50 !== bytes.byteLength) {
    throw new Error('the binary STL length does not match its triangle count');
  }
  const triangles = [];
  for (let index = 0; index < count; index += 1) {
    let offset = 84 + index * 50 + 12;
    const triangle = [];
    for (let vertex = 0; vertex < 3; vertex += 1) {
      const point = [];
      for (let axis = 0; axis < 3; axis += 1) {
        point.push(Finite(view.getFloat32(offset, true), 'STL vertex'));
        offset += 4;
      }
      triangle.push(point);
    }
    triangles.push(triangle);
  }
  return triangles;
}

function ParseTextStl(data) {
  const text = DecodeText(data);
  const vertices = [];
  const expression = /\bvertex\s+(\S+)\s+(\S+)\s+(\S+)/g;
  let match;
  while ((match = expression.exec(text)) !== null) {
    vertices.push([
      Finite(Number(match[1]), 'STL vertex'),
      Finite(Number(match[2]), 'STL vertex'),
      Finite(Number(match[3]), 'STL vertex'),
    ]);
    if (vertices.length > MAX_TRIANGLES * 3) {
      throw new Error('the ASCII STL has too many vertices');
    }
  }
  if (vertices.length === 0 || vertices.length % 3 !== 0) {
    throw new Error('the ASCII STL does not contain complete triangles');
  }
  const triangles = [];
  for (let index = 0; index < vertices.length; index += 3) {
    triangles.push(vertices.slice(index, index + 3));
  }
  return triangles;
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

function ParseObj(data) {
  const text = DecodeText(data);
  const vertices = [];
  const triangles = [];
  for (const raw of text.split(/\r?\n/)) {
    const parts = raw.trim().split(/\s+/);
    if (parts[0] === 'v') {
      if (parts.length < 4) {
        throw new Error('an OBJ vertex is incomplete');
      }
      vertices.push([
        Finite(Number(parts[1]), 'OBJ vertex'),
        Finite(Number(parts[2]), 'OBJ vertex'),
        Finite(Number(parts[3]), 'OBJ vertex'),
      ]);
    } else if (parts[0] === 'f') {
      const face = parts.slice(1);
      if (face.length < 3) {
        throw new Error('an OBJ face has fewer than three vertices');
      }
      const indices = face.map((token) => {
        const rawIndex = Number(token.split('/')[0]);
        if (!Number.isInteger(rawIndex) || rawIndex === 0) {
          throw new Error(`an OBJ face index is invalid: ${token}`);
        }
        const index = rawIndex < 0 ? vertices.length + rawIndex : rawIndex - 1;
        if (index < 0 || index >= vertices.length) {
          throw new Error(
            `an OBJ face index is outside its vertices: ${token}`,
          );
        }
        return index;
      });
      for (let index = 1; index + 1 < indices.length; index += 1) {
        triangles.push([
          vertices[indices[0]],
          vertices[indices[index]],
          vertices[indices[index + 1]],
        ]);
        if (triangles.length > MAX_TRIANGLES) {
          throw new Error('the OBJ has too many triangles');
        }
      }
    }
  }
  if (triangles.length === 0) {
    throw new Error('the OBJ has no usable faces');
  }
  return triangles;
}

/**
 * @param {string} path Asset path; its extension selects the parser.
 * @param {ArrayBuffer|Uint8Array|string} data
 * @returns {{ok:true, triangles:number[][][]}|{ok:false, error:string}}
 */
export function ParseMesh(path, data) {
  const extension = String(path).split('.').pop()?.toLowerCase() ?? '';
  try {
    if (extension === 'stl') {
      return { ok: true, triangles: ParseStl(data) };
    }
    if (extension === 'obj') {
      return { ok: true, triangles: ParseObj(data) };
    }
    return {
      ok: false,
      error: `the mesh format is unsupported: .${extension || '(none)'}`,
    };
  } catch (error) {
    return { ok: false, error: error.message };
  }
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

export const MeshGeometry = { ParseMesh, TransformMesh };
