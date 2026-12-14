export const ROS_POINT_CLOUD_TYPE = 'sensor_msgs/msg/PointCloud2';

export interface RosPointField {
  readonly name: string;
  readonly offset: number;
  readonly datatype: number;
  readonly count: number;
}

export interface RosPointCloud2 {
  readonly header: { readonly frame_id: string };
  readonly height: number;
  readonly width: number;
  readonly fields: readonly RosPointField[];
  readonly is_bigendian: boolean;
  readonly point_step: number;
  readonly row_step: number;
  readonly data: Uint8Array | readonly number[] | string;
}

export interface TorRosPointCloud {
  readonly frameId: string;
  /** Packed XYZ positions in metres, relative to frameId. */
  readonly positions: Float32Array;
}

const FIELD_TYPES = {
  1: ['getInt8', 1],
  2: ['getUint8', 1],
  3: ['getInt16', 2],
  4: ['getUint16', 2],
  5: ['getInt32', 4],
  6: ['getUint32', 4],
  7: ['getFloat32', 4],
  8: ['getFloat64', 8],
} as const;

function readBytes(data: RosPointCloud2['data']): Uint8Array {
  // Foxglove decodes uint8[] to a buffer. rosbridge may send it as base64 JSON.
  if (typeof data === 'string') return Uint8Array.from(atob(data), (char) => char.charCodeAt(0));
  return data instanceof Uint8Array ? data : Uint8Array.from(data);
}

export function readPointCloud2(message: RosPointCloud2): TorRosPointCloud {
  const { fields, height, width, point_step: pointStep, row_step: rowStep } = message;
  const frameId = message.header.frame_id.trim();
  if (!frameId) throw new Error('PointCloud2 needs a reference frame.');
  if (![height, width, pointStep, rowStep].every((value) => Number.isSafeInteger(value) && value >= 0)) {
    throw new Error('Invalid PointCloud2 dimensions or strides.');
  }
  if (!height || !width) return { frameId, positions: new Float32Array() };

  const bytes = readBytes(message.data);
  const size = rowStep * height;
  if (!pointStep || rowStep < width * pointStep || !Number.isSafeInteger(size) || size > bytes.byteLength) {
    throw new Error('PointCloud2 data does not match its row and point strides.');
  }
  const view = new DataView(bytes.buffer, bytes.byteOffset, bytes.byteLength);
  const littleEndian = !message.is_bigendian;
  const [readX, readY, readZ] = ['x', 'y', 'z'].map((axis) => {
    const field = fields.find(({ name }) => name === axis);
    const format = field && FIELD_TYPES[field.datatype as keyof typeof FIELD_TYPES];
    if (!field || !format || field.count !== 1 || !Number.isInteger(field.offset)
      || field.offset < 0 || field.offset + format[1] > pointStep) {
      throw new Error(`Invalid PointCloud2 ${axis} field.`);
    }
    return (point: number) => Math.fround(view[format[0]](point + field.offset, littleEndian));
  });

  const positions = new Float32Array(width * height * 3);
  let cursor = 0;
  // Iterate rows independently to preserve padding in organized point clouds.
  for (let row = 0; row < height; row++) {
    for (let col = 0; col < width; col++) {
      const offset = row * rowStep + col * pointStep;
      const x = readX(offset);
      const y = readY(offset);
      const z = readZ(offset);
      if (!Number.isFinite(x) || !Number.isFinite(y) || !Number.isFinite(z)) continue;
      positions[cursor++] = x;
      positions[cursor++] = y;
      positions[cursor++] = z;
    }
  }
  return { frameId, positions: positions.subarray(0, cursor) };
}
