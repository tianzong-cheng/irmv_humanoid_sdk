import assert from 'node:assert/strict';
import test from 'node:test';

import { ParseMesh, TransformMesh } from '../src/mesh_geometry.js';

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

function near(actual, expected, tolerance = 1e-6) {
  assert.ok(
    Math.abs(actual - expected) <= tolerance,
    `${actual} != ${expected}`,
  );
}

test('parses binary STL triangles', () => {
  const parsed = ParseMesh(
    'meshes/base.stl',
    binaryStl([
      [
        [1, 2, 3],
        [4, 5, 6],
        [0, 0, 1],
      ],
    ]),
  );
  assert.equal(parsed.ok, true);
  assert.equal(parsed.triangles.length, 1);
  near(parsed.triangles[0][0][0], 1);
  near(parsed.triangles[0][2][2], 1);
});

test('parses ASCII STL triangles', () => {
  const parsed = ParseMesh(
    'meshes/base.STL',
    `solid s
facet normal 0 0 1
  outer loop
    vertex 1 0 0
    vertex 0 1 0
    vertex 0 0 1
  endloop
endfacet
endsolid s
`,
  );
  assert.equal(parsed.ok, true);
  assert.equal(parsed.triangles.length, 1);
  near(parsed.triangles[0][1][1], 1);
});

test('parses OBJ faces and triangulates polygons', () => {
  const parsed = ParseMesh(
    'meshes/base.obj',
    `v 0 0 0
v 1 0 0
v 1 1 0
v 0 1 0
f 1 2 3 4
`,
  );
  assert.equal(parsed.ok, true);
  assert.equal(parsed.triangles.length, 2);
  near(parsed.triangles[1][2][0], 0);
});

test('parses whitespace-delimited OBJ vertices and faces', () => {
  const parsed = ParseMesh(
    'meshes/base.obj',
    'v\t0\t0\t0\nv\t1\t0\t0\nv\t0\t1\t0\nf\t1\t2\t3\n',
  );
  assert.equal(parsed.ok, true);
  assert.equal(parsed.triangles.length, 1);
  near(parsed.triangles[0][1][0], 1);
});

test('rejects an unsupported mesh format instead of substituting a box', () => {
  const parsed = ParseMesh('meshes/base.dae', '<mesh/>');
  assert.equal(parsed.ok, false);
  assert.match(parsed.error, /unsupported/i);
});

test('rejects a malformed binary STL length', () => {
  const parsed = ParseMesh('meshes/base.stl', new ArrayBuffer(90));
  assert.equal(parsed.ok, false);
  assert.match(parsed.error, /STL/);
});

test('transforms mesh vertices by the URDF visual rotation and origin', () => {
  const triangle = [
    [
      [1, 0, 0],
      [0, 1, 0],
      [0, 0, 1],
    ],
  ];
  const rotation = [
    [0, 0, 1],
    [0, 1, 0],
    [-1, 0, 0],
  ];
  const transformed = TransformMesh(triangle, rotation, [0, 0, 2]);
  near(transformed[0][0][0], 0);
  near(transformed[0][0][2], 1);
  near(transformed[0][1][2], 2);
  const scaled = TransformMesh(
    triangle,
    [
      [1, 0, 0],
      [0, 1, 0],
      [0, 0, 1],
    ],
    [0, 0, 0],
    [2, 1, 1],
  );
  near(scaled[0][0][0], 2);
});
