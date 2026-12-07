/**
 * Dedicated module worker for the Bench pose mesh assets.
 *
 * One `{path, url}` request is answered with flat local triangles and their
 * local bounds, or with one bounded error. Fetching and parsing stay off the
 * page's main thread. Only the confined `/bench-asset/` endpoint of the page's
 * own origin is accepted, matching the URDF payload contract.
 */

import {
  LimitMeshTriangles,
  MAX_MESH_BYTES,
  ParseMeshGeometry,
} from './mesh_geometry.js';

const ASSET_PREFIX = '/bench-asset/';
// Keeps software WebGL near the 10 Hz pose target for a 22-mesh robot.
const MAX_DISPLAY_TRIANGLES = 20000;

function ResolveMeshAssetUrl(url, baseUrl) {
  if (typeof url !== 'string' || url.length === 0) {
    throw new Error('the mesh asset URL is missing');
  }
  if (typeof baseUrl !== 'string' || baseUrl.length === 0) {
    throw new Error('the mesh asset origin is unavailable');
  }
  let base;
  try {
    base = new URL(baseUrl);
  } catch {
    throw new Error('the mesh asset origin is malformed');
  }
  let resolved;
  try {
    resolved = new URL(url, base);
  } catch {
    throw new Error('the mesh asset URL is malformed');
  }
  if (resolved.origin !== base.origin) {
    throw new Error('the mesh asset URL is not same-origin');
  }
  if (resolved.username !== '' || resolved.password !== '') {
    throw new Error('the mesh asset URL carries credentials');
  }
  if (resolved.search !== '' || resolved.hash !== '') {
    throw new Error('the mesh asset URL has extra parts');
  }
  if (!resolved.pathname.startsWith(ASSET_PREFIX)) {
    throw new Error('the mesh asset URL leaves the confined endpoint');
  }
  const encodedPath = resolved.pathname.slice(ASSET_PREFIX.length);
  if (encodedPath.length === 0) {
    throw new Error('the mesh asset URL is incomplete');
  }
  let relativePath;
  try {
    relativePath = decodeURIComponent(encodedPath);
  } catch {
    throw new Error('the mesh asset URL is malformed');
  }
  const parts = relativePath.split('/');
  if (
    relativePath.includes('\0') ||
    parts.some((part) => part === '' || part === '.' || part === '..')
  ) {
    throw new Error('the mesh asset URL leaves the local bundle');
  }
  return { url: resolved, relativePath };
}

function ContentLength(response) {
  const raw = response.headers?.get?.('content-length');
  const value = Number(raw);
  return Number.isFinite(value) ? value : null;
}

/**
 * Fetch and parse one mesh request. This never throws: every failure becomes
 * `{path, error}` so the worker can answer every message.
 */
export async function LoadMeshAsset(request, options = {}) {
  const path = typeof request?.path === 'string' ? request.path : '';
  try {
    if (typeof request?.path !== 'string' || request.path.length === 0) {
      throw new Error('the mesh asset path is missing');
    }
    const baseUrl = options.baseUrl ?? globalThis.location?.href;
    const { url, relativePath } = ResolveMeshAssetUrl(request?.url, baseUrl);
    if (relativePath !== request.path) {
      throw new Error(
        `the mesh asset URL does not match its path: ${request.path}`,
      );
    }
    const fetchImpl = options.fetchImpl ?? globalThis.fetch?.bind(globalThis);
    if (typeof fetchImpl !== 'function') {
      throw new Error('the browser cannot fetch the local mesh assets');
    }
    const response = await fetchImpl(url.href, {
      credentials: 'same-origin',
    });
    if (!response?.ok) {
      throw new Error(
        `the mesh asset could not be read: ${request.path} (HTTP ${response?.status ?? '?'})`,
      );
    }
    const contentLength = ContentLength(response);
    if (contentLength !== null && contentLength > MAX_MESH_BYTES) {
      throw new Error(`the mesh asset is larger than 64 MiB: ${request.path}`);
    }
    const buffer = await response.arrayBuffer();
    if (!Number.isFinite(buffer?.byteLength)) {
      throw new Error(`the mesh asset did not yield bytes: ${request.path}`);
    }
    if (buffer.byteLength > MAX_MESH_BYTES) {
      throw new Error(`the mesh asset is larger than 64 MiB: ${request.path}`);
    }
    const parsed = ParseMeshGeometry(request.path, buffer);
    if (!parsed.ok) {
      throw new Error(`${request.path}: ${parsed.error}`);
    }
    // The overlay is a pose display, not a geometry viewer. Bound the
    // per-mesh triangle count so software WebGL still sustains the 10 Hz
    // target; numeric measurements are unaffected.
    const positions = LimitMeshTriangles(
      parsed.positions,
      parsed.bounds,
      MAX_DISPLAY_TRIANGLES,
    );
    return {
      path: request.path,
      positions,
      bounds: parsed.bounds,
      sourceTriangles: parsed.positions.length / 9,
      displayTriangles: positions.length / 9,
    };
  } catch (error) {
    return {
      path,
      error: error instanceof Error ? error.message : String(error),
    };
  }
}

/**
 * Answer one worker message, transferring the parsed positions' ownership.
 * Exported so the exact transfer can be checked without a browser worker.
 */
export async function RespondToMeshRequest(request, postMessage, options = {}) {
  const result = await LoadMeshAsset(request, options);
  if (result.error) {
    postMessage(result);
    return result;
  }
  postMessage(result, [result.positions.buffer]);
  return result;
}

if (
  typeof DedicatedWorkerGlobalScope !== 'undefined' &&
  globalThis instanceof DedicatedWorkerGlobalScope
) {
  globalThis.addEventListener('message', (event) => {
    void RespondToMeshRequest(event.data, (message, transfer) =>
      globalThis.postMessage(message, transfer),
    );
  });
}
