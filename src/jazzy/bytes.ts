/** ROSBridge can encode uint8[] as base64, while CDR readers return binary buffers. */
export function readRosBytes(data: unknown): Uint8Array {
  if (data instanceof Uint8Array) return data;
  if (data instanceof ArrayBuffer) return new Uint8Array(data);
  if (ArrayBuffer.isView(data)) return new Uint8Array(data.buffer, data.byteOffset, data.byteLength);
  if (Array.isArray(data)) return Uint8Array.from(data, (value) => {
    if (!Number.isInteger(value) || value < 0 || value > 255) throw new Error('Invalid ROS byte array.');
    return value;
  });
  if (typeof data === 'string') return Uint8Array.from(atob(data), (value) => value.charCodeAt(0));
  throw new Error('Invalid ROS byte array.');
}
