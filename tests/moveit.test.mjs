import assert from 'node:assert/strict';
import test from 'node:test';
import { toCollisionObject, toPlanningSceneDiff } from '../dist/index.js';

const frame = { frameId: 'world', stamp: { sec: 0, nanosec: 0 } };
const at = (x, y, z) => ({ position: [x, y, z], orientation: [0, 0, 0, 1] });
const fixture = {
  id: 'station/fixture',
  pose: at(0, 2, 3),
  geometry: { kind: 'group', members: [
    { id: 'box', pose: at(1, 0, 0), geometry: { kind: 'primitive', shape: 'box', size: [2, 4, 6] } },
    { id: 'nested', pose: at(0, 1, 0), geometry: { kind: 'group', members: [
      { id: 'plate', pose: at(0, 2, 0), geometry: { kind: 'mesh', positions: [0, 0, 0, 1, 0, 0, 0, 1, 0] } },
    ] } },
  ] },
};

test('builds a world diff with frame, object and shape poses at their respective levels', () => {
  const diff = toPlanningSceneDiff({ add: { items: [fixture], frame }, remove: ['station/old'] });
  const [add, remove] = diff.world.collision_objects;
  assert.equal(diff.is_diff, true);
  assert.equal(diff.robot_state.is_diff, true);
  assert.equal(add.operation, 0);
  assert.equal(add.header.frame_id, 'world');
  assert.deepEqual(add.pose.position, { x: 0, y: 2, z: 3 });
  assert.deepEqual(add.primitives[0].dimensions, [2, 4, 6]);
  assert.deepEqual(add.primitive_poses[0].position, { x: 1, y: 0, z: 0 });
  assert.deepEqual(add.mesh_poses[0].position, { x: 0, y: 3, z: 0 });
  assert.deepEqual(add.meshes[0].triangles[0].vertex_indices, [0, 1, 2]);
  assert.equal(remove.operation, 1);
  assert.equal(remove.id, 'station/old');
  assert.deepEqual(remove.meshes, []);
});

test('requires scoped removal and explicit collision geometry', () => {
  const plane = { id: 'base', geometry: { kind: 'plane', origin: [0, 0, 2], direction: [1, 0, 0], normal: [0, 0, 1] } };
  assert.throws(() => toPlanningSceneDiff({ remove: [' '] }), /object ID/);
  assert.throws(() => toPlanningSceneDiff({ remove: ['match', 'match'] }), /object ID once/);
  assert.throws(() => toCollisionObject(plane, frame), /Infinite collision planes/);
  assert.deepEqual(toCollisionObject(plane, frame, true).planes[0].coef, [0, 0, 1, -2]);
  assert.throws(() => toCollisionObject({ id: 'point', geometry: { kind: 'point', position: [0, 0, 2] } }, frame), /explicit collision shape/);
});
