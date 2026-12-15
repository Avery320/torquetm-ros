import assert from 'node:assert/strict';
import test from 'node:test';
import {
  planePosesInFrame, toGoals, toMarker, toMarkerArray, toMesh, toOccupancyGrid, toPath, toPlane,
  toPointStamped, toPolygonInstanceStamped, toPolygonStamped, toPose2D, toPoseStamped, toPoseWithCovariance,
  toSolidPrimitive, toTransformStamped, toVector3,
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
  assert.deepEqual(toSolidPrimitive({ kind: 'primitive', shape: 'cone', radius: 2, height: 4 }), {
    type: 4, dimensions: [4, 2], polygon: { points: [] },
  });
  assert.deepEqual(toMesh(mesh).triangles, [{ vertex_indices: [0, 1, 2] }, { vertex_indices: [0, 2, 3] }]);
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
  const item = { id: 'repeated', geometry: plane };
  assert.throws(() => toMarkerArray([item, item], frame, options), /Duplicate marker identity/);
});

test('keeps vector rotation, identified contours, path order and grid cells in their ROS fields', () => {
  const placement = { position: [10, 0, 0], orientation: [0, 0, 1, 0] };
  assert.deepEqual(toVector3([2, 0, 0], placement), { x: -2, y: 0, z: 0 });
  assert.deepEqual(toMesh(mesh, placement).vertices[1], { x: 9, y: 0, z: 0 });
  const stamped = toPolygonInstanceStamped(contour, frame, 12, placement);
  assert.equal(stamped.polygon.id, 12);
  assert.deepEqual(stamped.polygon.polygon.points[1], { x: 8, y: 0, z: 3 });
  assert.throws(() => toPolygonInstanceStamped(contour, frame, 0.5), /safe integer/);

  const poses = planePosesInFrame([
    { id: 'a', geometry: plane },
    { id: 'b', geometry: plane, pose: placement },
  ]);
  assert.deepEqual(toPath(poses, frame).poses.map(({ pose }) => pose.position.x), [1, 9]);
  assert.equal(toGoals(poses, frame).goals[1].header.frame_id, 'map');
  assert.throws(() => toPose2D(plane), /reference XY plane/);
  assert.throws(() => toPoseWithCovariance(plane, [0]), /36 covariance values/);
  assert.throws(() => toTransformStamped(plane, frame, 'map'), /distinct Child Frame/);

  const grid = { loadTime: frame.stamp, resolution: 0.25, width: 2, height: 1, origin: poses[0] };
  assert.deepEqual(toOccupancyGrid(grid, [-1, 100], frame).data, [-1, 100]);
  assert.throws(() => toOccupancyGrid(grid, [0], frame), /grid dimensions/);
  assert.throws(() => toOccupancyGrid(grid, [0, 128], frame), /int8/);
  assert.deepEqual(toSolidPrimitive({
    kind: 'primitive', shape: 'prism', height: 2, base: [[-1, -1, 0], [0, 1, 0], [1, -1, 0]],
  }), {
    type: 5, dimensions: [2],
    polygon: { points: [{ x: 1, y: -1, z: 0 }, { x: 0, y: 1, z: 0 }, { x: -1, y: -1, z: 0 }] },
  });
});
