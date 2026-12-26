import assert from 'node:assert/strict';
import test from 'node:test';
import {
  planePosesInFrame, readCollisionShape, toMarker, toMarkerArray, toMesh, toPath, toPlane,
  toPointStamped, toPolygonStamped, toPoseArray, toPoseStamped,
  toSolidPrimitive, toTFMessage, toTransformStamped,
} from '../dist/index.js';

const frame = { frameId: 'map', stamp: { sec: 5, nanosec: 20 } };
const options = { namespace: 'station' };
const plane = { kind: 'plane', origin: [1, 2, 3], normal: [0, 0, 1], direction: [1, 0, 0] };
const contour = { kind: 'polyline', closed: true, points: [[0, 0, 3], [2, 0, 3], [2, 1, 3]] };
const mesh = {
  kind: 'mesh',
  positions: Float32Array.of(0, 0, 0, 1, 0, 0, 1, 1, 0, 0, 1, 0),
  indices: Uint16Array.of(0, 1, 2, 0, 2, 3),
};

test('converts public geometry into standard Jazzy message fields', () => {
  const header = { frame_id: 'map', stamp: frame.stamp };
  assert.deepEqual(toPointStamped(plane.origin, frame), { header, point: { x: 1, y: 2, z: 3 } });
  assert.deepEqual(toPoseStamped(plane, frame), {
    header,
    pose: { position: { x: 1, y: 2, z: 3 }, orientation: { x: 0, y: 0, z: 0, w: 1 } },
  });
  assert.deepEqual(toPlane(plane).coef, [0, 0, 1, -3]);
  assert.deepEqual(toPolygonStamped({ ...contour, points: [...contour.points, contour.points[0]] }, frame), {
    header,
    polygon: { points: [{ x: 0, y: 0, z: 3 }, { x: 2, y: 0, z: 3 }, { x: 2, y: 1, z: 3 }] },
  });
  const cone = { kind: 'primitive', shape: 'cone', radius: 2, height: 4 };
  const solid = toSolidPrimitive(cone);
  assert.deepEqual(solid, {
    type: 4, dimensions: [4, 2], polygon: { points: [] },
  });
  assert.deepEqual(readCollisionShape({ kind: 'primitive', value: solid }), cone);
  const rosMesh = toMesh(mesh);
  assert.deepEqual(rosMesh.triangles, [{ vertex_indices: [0, 1, 2] }, { vertex_indices: [0, 2, 3] }]);
  assert.deepEqual(toMesh(readCollisionShape({ kind: 'mesh', value: rosMesh })), rosMesh);
  assert.deepEqual(toPlane(readCollisionShape({ kind: 'plane', value: { coef: [0, 0, 2, -6] } })).coef, [0, 0, 1, -3]);
  for (const scale of [1e-200, 1e200]) {
    const decoded = readCollisionShape({ kind: 'plane', value: { coef: [0, 0, scale, -3 * scale] } });
    assert.deepEqual(toPlane(decoded).coef, [0, 0, 1, -3]);
    assert.deepEqual(toPlane({ ...plane, normal: [0, 0, scale], direction: [scale, 0, 0] }).coef, [0, 0, 1, -3]);
  }
  const smallest = readCollisionShape({ kind: 'plane', value: { coef: [Number.MIN_VALUE, Number.MIN_VALUE, 0, Number.MIN_VALUE] } });
  assert.ok(Math.abs(toPlane(smallest).coef[3] - Math.SQRT1_2) < 1e-12);
});

test('uses stable marker identities, composes group poses and expands triangle indices', () => {
  const group = {
    id: 'arm/group',
    pose: { position: [10, 0, 0], orientation: [0, 0, Math.SQRT1_2, Math.SQRT1_2] },
    geometry: {
      kind: 'group',
      members: [
        { id: 'polyline', geometry: contour, pose: { position: [2, 0, 0], orientation: [0, 0, 0, 1] } },
        { id: 'mesh', geometry: mesh },
      ],
    },
  };
  const { markers: [line, triangles] } = toMarkerArray([group], frame, options);
  assert.equal(line.ns, 'station/arm%2Fgroup/polyline');
  assert.equal(line.id, 0);
  assert.equal(line.pose.position.x, 10);
  assert.ok(Math.abs(line.pose.position.y - 2) < 1e-12);
  assert.deepEqual(line.points.at(-1), line.points[0]);
  assert.equal(triangles.type, 11);
  assert.deepEqual(triangles.points[5], { x: 0, y: 1, z: 0 });
  assert.throws(() => toMarker(group, frame, options), /MarkerArray/);
});

test('reports invalid planes, contours, meshes and duplicate marker identities', () => {
  assert.throws(() => toPoseStamped({ ...plane, direction: plane.normal }, frame), /plane axes/);
  assert.throws(() => toPolygonStamped({ ...contour, points: [...contour.points, [1, 2, 4]] }, frame), /planar/);
  assert.throws(() => toMesh({ ...mesh, indices: [0, 1, 7] }), /out of range/);
  assert.throws(() => toMesh({ ...mesh, indices: [0, 0, 1] }), /degenerate/);
  assert.throws(() => readCollisionShape({ kind: 'mesh', value: {
    ...toMesh(mesh), triangles: [{ vertex_indices: [0, 1, -1] }],
  } }), /invalid vertex indices/);
  assert.throws(() => readCollisionShape({ kind: 'mesh', value: {
    ...toMesh(mesh), triangles: [{ vertex_indices: [0, 0, 1] }],
  } }), /degenerate/);
  const cone = { kind: 'primitive', shape: 'cone', radius: -1, height: 2, mesh };
  assert.throws(() => toMarker({ id: 'cone', geometry: cone }, frame, options), /Radius must be positive/);
  const item = { id: 'repeated', geometry: plane };
  assert.throws(() => toMarkerArray([item, item], frame, options), /Duplicate marker identity/);
});

test('preserves frame placement and order across geometry, pose arrays, paths and TF', () => {
  const placement = { position: [10, 0, 0], orientation: [0, 0, 1, 0] };
  assert.deepEqual(toPolygonStamped(contour, frame, placement).polygon.points[1], { x: 8, y: 0, z: 3 });

  const poses = planePosesInFrame([
    { id: 'a', geometry: plane },
    { id: 'b', geometry: plane, pose: placement },
  ]);
  assert.deepEqual(toPath(poses, frame).poses.map(({ pose }) => pose.position.x), [1, 9]);
  const moved = toPoseArray(poses, frame, placement).poses;
  assert.deepEqual(moved.map(({ position }) => position.x), [9, 1]);
  assert.deepEqual(toPath(poses, frame, placement).poses.map(({ pose }) => pose), moved);
  assert.deepEqual(toPoseArray(planePosesInFrame([]), frame).poses, []);
  assert.deepEqual(toPath(planePosesInFrame([]), frame).poses, []);
  const transform = toTransformStamped(plane, frame, 'tool', placement);
  assert.equal(transform.child_frame_id, 'tool');
  assert.deepEqual(transform.header, { frame_id: 'map', stamp: frame.stamp });
  assert.deepEqual(transform.transform.translation, moved[0].position);
  assert.deepEqual(transform.transform.rotation, moved[0].orientation);
  assert.deepEqual(toTFMessage([transform]), { transforms: [transform] });
  assert.throws(() => toTransformStamped(plane, frame, 'map'), /distinct Child Frame/);
});
