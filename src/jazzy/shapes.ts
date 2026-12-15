import { Matrix4, Plane, Quaternion, ShapeUtils, Triangle, Vector2, Vector3 } from 'three';
import type {
  TorRosFrame,
  TorRosGeometryItem,
  TorRosMesh,
  TorRosPlane,
  TorRosPoint,
  TorRosPolyline,
  TorRosPose,
  TorRosPrimitive,
  TorRosRotation,
} from '../geometry-spec.js';

export interface RosPoint {
  readonly x: number;
  readonly y: number;
  readonly z: number;
}

export interface RosPose {
  readonly position: RosPoint;
  readonly orientation: RosPoint & { readonly w: number };
}

export interface RosMesh {
  readonly vertices: readonly RosPoint[];
  readonly triangles: readonly { readonly vertex_indices: readonly [number, number, number] }[];
}

const IDENTITY_POSE: TorRosPose = { position: [0, 0, 0], orientation: [0, 0, 0, 1] };
const ROS_PRIMITIVES = { box: 1, sphere: 2, cylinder: 3, cone: 4, prism: 5 } as const;

export function finite(value: number, label: string): number {
  if (!Number.isFinite(value)) throw new Error(`${label} must be finite.`);
  return value;
}

export function positive(value: number, label: string): number {
  if (finite(value, label) <= 0) throw new Error(`${label} must be positive.`);
  return value;
}

export function rosTime(stamp: TorRosFrame['stamp']): TorRosFrame['stamp'] {
  if (!Number.isInteger(stamp.sec) || stamp.sec < -2147483648 || stamp.sec > 2147483647
    || !Number.isInteger(stamp.nanosec) || stamp.nanosec < 0 || stamp.nanosec >= 1_000_000_000) {
    throw new Error('Invalid ROS timestamp.');
  }
  return { ...stamp };
}

export function rosHeader({ frameId, stamp }: TorRosFrame) {
  const frame_id = frameId.trim();
  if (!frame_id) throw new Error('A ROS reference frame is required.');
  return { frame_id, stamp: rosTime(stamp) };
}

export function rosPoint([x, y, z]: TorRosPoint): RosPoint {
  return { x: finite(x, 'X'), y: finite(y, 'Y'), z: finite(z, 'Z') };
}

function quaternion(value: TorRosRotation): Quaternion {
  const rotation = new Quaternion(...value);
  const length = rotation.length();
  if (!Number.isFinite(length) || length === 0) throw new Error('Invalid orientation.');
  return rotation.normalize();
}

export function toQuaternion(rotation: TorRosRotation): RosPose['orientation'] {
  const { x, y, z, w } = quaternion(rotation);
  return { x, y, z, w };
}

export function rosPose(pose: TorRosPose = IDENTITY_POSE): RosPose {
  return { position: rosPoint(pose.position), orientation: toQuaternion(pose.orientation) };
}

/** Compose the child-to-parent pose with the parent's placement in the reference frame. */
export function composePoses(parent?: TorRosPose, child?: TorRosPose): TorRosPose | undefined {
  if (!parent || !child) return parent ?? child;
  const parentRotation = quaternion(parent.orientation);
  const position = new Vector3(...child.position).applyQuaternion(parentRotation)
    .add(new Vector3(...parent.position)).toArray();
  const { x, y, z, w } = parentRotation.multiply(quaternion(child.orientation));
  return {
    position,
    orientation: [x, y, z, w],
  };
}

/** Visit the geometry with each pose relative to the root's parent. */
export function* placedGeometry(
  items: readonly TorRosGeometryItem[],
  parent?: TorRosPose,
  path: readonly string[] = [],
): Generator<TorRosGeometryItem & { readonly path: readonly string[] }> {
  for (const { id, geometry, pose } of items) {
    const placement = composePoses(parent, pose);
    const itemPath = [...path, id];
    yield { id, geometry, pose: placement, path: itemPath };
    if (geometry.kind === 'group') yield* placedGeometry(geometry.members, placement, itemPath);
  }
}

export function planePose(plane: TorRosPlane): TorRosPose {
  // Use the normal as local Z and rebuild the other axes as a right-handed basis.
  const normal = new Vector3(...plane.normal).normalize();
  const y = new Vector3().crossVectors(normal, new Vector3(...plane.direction)).normalize();
  if (!Number.isFinite(y.lengthSq()) || y.lengthSq() === 0) throw new Error('Invalid plane axes.');
  const x = new Vector3().crossVectors(y, normal);
  const rotation = new Quaternion().setFromRotationMatrix(new Matrix4().makeBasis(x, y, normal));
  return {
    position: plane.origin,
    orientation: [rotation.x, rotation.y, rotation.z, rotation.w],
  };
}

export function toPoint(point: TorRosPoint, pose?: TorRosPose): RosPoint {
  const position = composePoses(pose, { position: point, orientation: IDENTITY_POSE.orientation })!.position;
  return rosPoint(position);
}

export function point32({ x, y, z }: RosPoint): RosPoint {
  return rosPoint([Math.fround(x), Math.fround(y), Math.fround(z)]);
}

export function toPoint32(point: TorRosPoint, pose?: TorRosPose): RosPoint {
  return point32(toPoint(point, pose));
}

export function toPointStamped(point: TorRosPoint, frame: TorRosFrame, pose?: TorRosPose) {
  return { header: rosHeader(frame), point: toPoint(point, pose) };
}

export function pointsInFrame(items: readonly TorRosGeometryItem[]): RosPoint[] {
  const points: RosPoint[] = [];
  for (const { geometry, pose } of placedGeometry(items)) {
    if (geometry.kind === 'group') continue;
    if (geometry.kind !== 'point') throw new Error('Select only Points.');
    points.push(toPoint(geometry.position, pose));
  }
  if (!points.length) throw new Error('Select at least one Point.');
  return points;
}

export function toVector3(vector: TorRosPoint, pose?: TorRosPose): RosPoint {
  const result = new Vector3(...vector);
  if (pose) result.applyQuaternion(quaternion(pose.orientation));
  return rosPoint(result.toArray());
}

export function toVector3Stamped(vector: TorRosPoint, frame: TorRosFrame, pose?: TorRosPose) {
  return { header: rosHeader(frame), vector: toVector3(vector, pose) };
}

export function lineVector({ points, closed }: TorRosPolyline): TorRosPoint {
  const [start, end] = points;
  if (closed || points.length !== 2 || !start || !end) throw new Error('Select one straight line segment.');
  return new Vector3(...end).sub(new Vector3(...start)).toArray();
}

export function polylinePoints({ points, closed }: TorRosPolyline): RosPoint[] {
  const result = points.map(rosPoint);
  const first = result[0];
  const last = result.at(-1);
  if (closed && first && last && first.x === last.x && first.y === last.y && first.z === last.z) result.pop();
  if (result.length < (closed ? 3 : 2)) throw new Error('Polyline has too few points.');
  return result;
}

function pointMatrix(pose: TorRosPose): Matrix4 {
  return new Matrix4().makeRotationFromQuaternion(quaternion(pose.orientation)).setPosition(...pose.position);
}

export function toPolygon(contour: TorRosPolyline, pose?: TorRosPose) {
  if (!contour.closed) throw new Error('Polygon requires a closed planar contour.');
  const points = polylinePoints(contour);
  // Measure planarity relative to the contour origin and extent.
  const [origin, ...offsets] = points.map(({ x, y, z }) => new Vector3(x, y, z));
  offsets.forEach((offset) => offset.sub(origin!));
  const size = offsets.reduce((largest, offset) => Math.max(largest, offset.length()), 1);
  const direction = offsets.find((offset) => offset.lengthSq() > 0);
  const normal = new Vector3();
  if (!direction || !offsets.some((offset) => normal.crossVectors(direction, offset).lengthSq() > 0)) {
    throw new Error('Polygon requires non-collinear points.');
  }
  const plane = new Plane(normal.normalize(), 0);
  if (offsets.some((offset) => Math.abs(plane.distanceToPoint(offset)) > size * 1e-9)) {
    throw new Error('Polygon requires a planar contour.');
  }
  const matrix = pose ? pointMatrix(pose) : null;
  const point = new Vector3();
  return { points: points.map((value) => matrix
    ? point32(point.set(value.x, value.y, value.z).applyMatrix4(matrix))
    : point32(value)) };
}

export function toPolygonStamped(contour: TorRosPolyline, frame: TorRosFrame, pose?: TorRosPose) {
  return { header: rosHeader(frame), polygon: toPolygon(contour, pose) };
}

export function toPolygonInstance(contour: TorRosPolyline, id: number, pose?: TorRosPose) {
  if (!Number.isSafeInteger(id)) throw new Error('Polygon Instance ID must be a safe integer.');
  return { polygon: toPolygon(contour, pose), id };
}

export function toPolygonInstanceStamped(contour: TorRosPolyline, frame: TorRosFrame, id: number, pose?: TorRosPose) {
  return { header: rosHeader(frame), polygon: toPolygonInstance(contour, id, pose) };
}

export function toPlane(plane: TorRosPlane, pose?: TorRosPose): { coef: [number, number, number, number] } {
  const placement = composePoses(pose, planePose(plane))!;
  const normal = new Vector3(0, 0, 1).applyQuaternion(quaternion(placement.orientation));
  const origin = new Vector3(...placement.position);
  // The origin lies on the plane, so d = −normal · origin in ax + by + cz + d = 0.
  return { coef: [...normal.toArray(), finite(-normal.dot(origin), 'Plane coefficient')] };
}

export function toSolidPrimitive(primitive: TorRosPrimitive) {
  const type = ROS_PRIMITIVES[primitive.shape];
  if (primitive.shape === 'box') return { type, dimensions: primitive.size.map((v) => positive(v, 'Box size')), polygon: { points: [] } };
  if (primitive.shape === 'prism') {
    if (primitive.base.some((point) => point[2] !== 0)) throw new Error('A prism base must be in its local XY plane.');
    const polygon = toPolygon({ kind: 'polyline', points: primitive.base, closed: true });
    const area = ShapeUtils.area(polygon.points.map(({ x, y }) => new Vector2(x, y)));
    if (!area) throw new Error('A prism needs a nonzero base area.');
    if (area < 0) polygon.points.reverse();
    return { type, dimensions: [positive(primitive.height, 'Height')], polygon };
  }
  const radius = positive(primitive.radius, 'Radius');
  // Jazzy stores cylinder and cone dimensions in height, radius order.
  const dimensions = primitive.shape === 'sphere' ? [radius] : [positive(primitive.height, 'Height'), radius];
  return { type, dimensions, polygon: { points: [] } };
}

export function toMesh({ positions, indices }: TorRosMesh, pose?: TorRosPose): RosMesh {
  if (positions.length < 9 || positions.length % 3 !== 0) throw new Error('Mesh positions must contain complete vertices.');
  const vertexCount = positions.length / 3;
  const indexCount = indices?.length ?? vertexCount;
  if (indexCount < 3 || indexCount % 3 !== 0) throw new Error('Mesh must contain complete triangles.');
  const matrix = pose ? pointMatrix(pose) : null;
  const position = new Vector3();
  const vertices = Array.from({ length: vertexCount }, (_, index) => {
    position.fromArray(positions, index * 3);
    if (matrix) position.applyMatrix4(matrix);
    return rosPoint(position.toArray());
  });
  const triangles: RosMesh['triangles'][number][] = [];
  const triangle = new Triangle();
  for (let offset = 0; offset < indexCount; offset += 3) {
    const a = indices ? indices[offset]! : offset;
    const b = indices ? indices[offset + 1]! : offset + 1;
    const c = indices ? indices[offset + 2]! : offset + 2;
    if (![a, b, c].every((index) => Number.isInteger(index) && index >= 0 && index < vertexCount && index <= 0xffffffff)) {
      throw new Error('Mesh triangle index is out of range.');
    }
    triangle.a.fromArray(positions, a * 3);
    triangle.b.fromArray(positions, b * 3);
    triangle.c.fromArray(positions, c * 3);
    const area = triangle.getArea();
    if (!Number.isFinite(area) || area === 0) throw new Error('Mesh contains a degenerate triangle.');
    triangles.push({ vertex_indices: [a, b, c] });
  }
  return { vertices, triangles };
}
