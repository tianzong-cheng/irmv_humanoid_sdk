import assert from 'node:assert/strict';
import test from 'node:test';

import {
  LoadMeshAsset,
  RespondToMeshRequest,
} from '../src/bench_mesh_worker.js';

const BASE = 'http://127.0.0.1:8766/';

function binaryStl(triangles) {
  const buffer = new ArrayBuffer(84 + triangles.length * 50);
  const view = new DataView(buffer);
  view.setUint32(80, triangles.length, true);
  triangles.forEach((triangle, index) => {
    let offset = 84 + index * 50 + 12;
    for (const vertex of triangle) {
      for (const value of vertex) {
        view.setFloat32(offset, value, true);
        offset += 4;
      }
    }
  });
  return buffer;
}

function responseFor(buffer, { ok = true, status = 200, headers = {} } = {}) {
  return {
    ok,
    status,
    headers: {
      get(name) {
        return headers[name] ?? headers[name.toLowerCase()] ?? null;
      },
    },
    async arrayBuffer() {
      return buffer;
    },
  };
}

function assetRequest(
  path = 'meshes/base.stl',
  url = '/bench-asset/meshes/base.stl',
) {
  return { path, url };
}

test('loads a same-origin confined asset into flat bounds and triangles', async () => {
  let requested = null;
  const result = await LoadMeshAsset(assetRequest(), {
    baseUrl: BASE,
    fetchImpl: async (url, options) => {
      requested = { url, options };
      return responseFor(
        binaryStl([
          [
            [1, 2, 3],
            [4, 5, 6],
            [0, 0, 1],
          ],
        ]),
      );
    },
  });
  assert.equal(requested.url, `${BASE}bench-asset/meshes/base.stl`);
  assert.equal(requested.options.credentials, 'same-origin');
  assert.equal(result.path, 'meshes/base.stl');
  assert.equal(result.error, undefined);
  assert.ok(result.positions instanceof Float32Array);
  assert.deepEqual(Array.from(result.positions), [1, 2, 3, 4, 5, 6, 0, 0, 1]);
  assert.deepEqual(result.bounds, [0, 0, 1, 4, 5, 6]);
});

test('transfers ownership of the parsed positions buffer', async () => {
  const posted = [];
  const result = await RespondToMeshRequest(
    assetRequest(),
    (message, transfer) => posted.push({ message, transfer }),
    {
      baseUrl: BASE,
      fetchImpl: async () =>
        responseFor(
          binaryStl([
            [
              [0, 0, 0],
              [1, 0, 0],
              [0, 1, 0],
            ],
          ]),
        ),
    },
  );
  assert.equal(posted.length, 1);
  assert.equal(posted[0].message.positions, result.positions);
  assert.equal(posted[0].transfer.length, 1);
  assert.equal(posted[0].transfer[0], result.positions.buffer);
});

test('refuses a cross-origin mesh URL before fetching', async () => {
  let fetched = false;
  const result = await LoadMeshAsset(
    assetRequest(
      'meshes/base.stl',
      'https://example.invalid/bench-asset/meshes/base.stl',
    ),
    {
      baseUrl: BASE,
      fetchImpl: async () => {
        fetched = true;
        return responseFor(new ArrayBuffer(0));
      },
    },
  );
  assert.equal(fetched, false);
  assert.match(result.error, /same-origin/);
  assert.equal(result.path, 'meshes/base.stl');
});

test('refuses a URL outside the confined asset endpoint', async () => {
  const result = await LoadMeshAsset(
    assetRequest('robot.urdf', '/api/bench/urdf'),
    { baseUrl: BASE, fetchImpl: async () => responseFor(new ArrayBuffer(0)) },
  );
  assert.match(result.error, /confined/);
});

test('refuses an asset URL that does not match its path', async () => {
  const result = await LoadMeshAsset(
    assetRequest('meshes/base.stl', '/bench-asset/meshes/other.stl'),
    { baseUrl: BASE, fetchImpl: async () => responseFor(new ArrayBuffer(0)) },
  );
  assert.match(result.error, /does not match/);
});

test('refuses encoded parent segments in an asset URL', async () => {
  const result = await LoadMeshAsset(
    assetRequest('meshes/base.stl', '/bench-asset/..%2fsecret.stl'),
    { baseUrl: BASE, fetchImpl: async () => responseFor(new ArrayBuffer(0)) },
  );
  assert.match(result.error, /bundle/);
});

test('rejects an oversized declared asset before reading it', async () => {
  const result = await LoadMeshAsset(assetRequest(), {
    baseUrl: BASE,
    fetchImpl: async () =>
      responseFor(new ArrayBuffer(0), {
        headers: { 'content-length': String(64 * 1024 * 1024 + 1) },
      }),
  });
  assert.match(result.error, /larger than 64 MiB/);
});

test('reports an HTTP asset failure with its path', async () => {
  const result = await LoadMeshAsset(assetRequest(), {
    baseUrl: BASE,
    fetchImpl: async () =>
      responseFor(new ArrayBuffer(0), {
        ok: false,
        status: 404,
      }),
  });
  assert.match(result.error, /meshes\/base\.stl \(HTTP 404\)/);
});

test('reports a parse failure without throwing', async () => {
  const result = await LoadMeshAsset(
    assetRequest('meshes/base.dae', '/bench-asset/meshes/base.dae'),
    { baseUrl: BASE, fetchImpl: async () => responseFor(new ArrayBuffer(8)) },
  );
  assert.match(result.error, /unsupported/);
});

test('reports a missing request path without fetching', async () => {
  const result = await LoadMeshAsset(
    { url: '/bench-asset/a.stl' },
    {
      baseUrl: BASE,
      fetchImpl: async () => responseFor(new ArrayBuffer(0)),
    },
  );
  assert.equal(result.path, '');
  assert.match(result.error, /path is missing/);
});
