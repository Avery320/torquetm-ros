import assert from 'node:assert/strict';
import test from 'node:test';
import { readPointCloud2, readRosBytes, toPointCloud2 } from '../dist/index.js';

const cloud = {
  header: { frame_id: 'lidar' }, width: 2, height: 2, point_step: 24, row_step: 52, is_bigendian: true,
  fields: ['z', 'x', 'y'].map((name) => ({ name, datatype: 8, count: 1, offset: 'xyz'.indexOf(name) * 8 })),
};

test('packs points in the cloud frame and rejects non-point members', () => {
  const frame = { frameId: 'map', stamp: { sec: 1, nanosec: 0 } };
  const members = [
    { id: 'a', geometry: { kind: 'point', position: [0, 1, 2] } },
    { id: 'b', geometry: { kind: 'point', position: [3, 4, 5] } },
  ];
  const group = {
    id: 'points', geometry: { kind: 'group', members },
    pose: { position: [1, 0, 0], orientation: [0, 0, 1, 0] },
  };
  const message = toPointCloud2([group], frame);
  assert.deepEqual(message.header, { frame_id: 'map', stamp: frame.stamp });
  assert.deepEqual([...readPointCloud2(message).positions], [1, -1, 2, -2, -4, 5]);
  members.push({ id: 'line', geometry: { kind: 'polyline', points: [[0, 0, 0], [1, 0, 0]], closed: false } });
  assert.throws(() => toPointCloud2([group], frame), /only Points/);
});

test('decodes organized big-endian rows with padding and omits invalid XYZ samples', () => {
  const bytes = Buffer.alloc(104);
  const values = [[1, 2, 3], [NaN, 1, 2], [4, 5, 6], [-7, 8, 9]];
  values.forEach((point, index) => {
    const offset = Math.floor(index / 2) * cloud.row_step + (index % 2) * cloud.point_step;
    point.forEach((value, axis) => bytes.writeDoubleBE(value, offset + axis * 8));
  });
  for (const data of [bytes, bytes.toString('base64'), [...bytes]]) {
    const decoded = readPointCloud2({ ...cloud, data });
    assert.equal(decoded.frameId, 'lidar');
    assert.deepEqual([...decoded.positions], [1, 2, 3, 4, 5, 6, -7, 8, 9]);
  }
  assert.deepEqual([...readRosBytes(new DataView(Uint8Array.of(0, 1, 2, 3).buffer, 1, 2))], [1, 2]);
});

test('rejects truncated rows and fields outside one record, and allows an empty frame', () => {
  assert.throws(() => readPointCloud2({ ...cloud, data: Buffer.alloc(103) }), /strides/);
  assert.throws(() => readPointCloud2({ ...cloud, data: Buffer.alloc(105) }), /strides/);
  for (const value of [-1, 256, 1.5, '3', NaN]) {
    assert.throws(() => readRosBytes([value]), /Invalid ROS byte array/);
  }
  const fields = [...cloud.fields, { name: 'unused', offset: 0, count: 1, datatype: 2 }];
  fields[0] = { ...fields[0], offset: 24 };
  assert.throws(() => readPointCloud2({ ...cloud, fields, data: Buffer.alloc(104) }), /z field/);
  assert.deepEqual([...readPointCloud2({ ...cloud, width: 0, data: [] }).positions], []);
});
