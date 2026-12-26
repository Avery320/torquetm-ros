import { Matrix4, Plane, Quaternion, Triangle, Vector3 } from 'three';
import type {
  TorRosCollisionGeometry,
  TorRosFrame,
  TorRosGeometryItem,
  TorRosLeafGeometry,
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

export interface RosMesh extends RosMeshInput {
  readonly triangles: readonly { readonly vertex_indices: readonly [number, number, number] }[];
}

export interface RosSolidPrimitive {
  readonly type: number;
  readonly dimensions: ArrayLike<number>;
}

export interface RosMeshInput {
  readonly vertices: readonly RosPoint[];
  readonly triangles: readonly { readonly vertex_indices: ArrayLike<number> }[];
}

export interface RosPlane { readonly coef: ArrayLike<number>; }

export type RosCollisionShape =
  | { readonly kind: 'primitive'; readonly value: RosSolidPrimitive }
  | { readonly kind: 'mesh'; readonly value: RosMeshInput }
  | { readonly kind: 'plane'; readonly value: RosPlane };

const IDENTITY_POSE: TorRosPose = { position: [0, 0, 0], orientation: [0, 0, 0, 1] };
export const ROS_SOLID_PRIMITIVE_TYPES = { box: 1, sphere: 2, cylinder: 3, cone: 4 } as const;

export function finite(value: number, label: string): number {
  if (!Number.isFinite(value)) throw new Error(`${label} must be finite.`);
  return value;
}

export function positive(value: number, label: string): number {
  if (finite(value, label) <= 0) throw new Error(`${label} must be positive.`);
  return value;
}

/** ROS Time and Duration share int32 seconds and normalized uint32 nanoseconds. */
export function validRosTime({ sec, nanosec }: TorRosFrame['stamp'], minSeconds = -0x80000000): boolean {
  return Number.isInteger(sec) && sec >= minSeconds && sec <= 0x7fffffff
    && Number.isInteger(nanosec) && nanosec >= 0 && nanosec < 1_000_000_000;
}

export function rosHeader({ frameId, stamp }: TorRosFrame) {
  const frame_id = frameId.trim();
  if (!frame_id) throw new Error('A ROS reference frame is required.');
  if (!validRosTime(stamp)) throw new Error('Invalid ROS timestamp.');
  return { frame_id, stamp: { ...stamp } };
}

export function toPoint(point: TorRosPoint, pose?: TorRosPose): RosPoint {
  const [x, y, z] = pose ? new Vector3(...point).applyMatrix4(pointMatrix(pose)).toArray() : point;
  return { x: finite(x, 'X'), y: finite(y, 'Y'), z: finite(z, 'Z') };
}

export function readPoint({ x, y, z }: RosPoint): TorRosPoint {
  return [finite(x, 'X'), finite(y, 'Y'), finite(z, 'Z')];
}

function quaternion(value: TorRosRotation): Quaternion {
  const rotation = new Quaternion(...value);
  const length = rotation.length();
  if (!Number.isFinite(length) || length === 0) throw new Error('Invalid orientation.');
  return rotation.normalize();
}

export function rosPose(pose: TorRosPose = IDENTITY_POSE): RosPose {
  const { x, y, z, w } = quaternion(pose.orientation);
  return { position: toPoint(pose.position), orientation: { x, y, z, w } };
}

export function readPose({ position, orientation }: RosPose): TorRosPose {
  const { x, y, z, w } = quaternion([orientation.x, orientation.y, orientation.z, orientation.w]);
  return { position: readPoint(position), orientation: [x, y, z, w] };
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

/** Flatten groups once, preserving each leaf's identity and pose in the root frame. */
export function* placedGeometry(
  items: readonly TorRosGeometryItem[],
  parent?: TorRosPose,
  path: readonly string[] = [],
): Generator<TorRosGeometryItem & { readonly geometry: TorRosLeafGeometry; readonly path: readonly string[] }> {
  for (const { id, geometry, pose } of items) {
    const placement = composePoses(parent, pose);
    const itemPath = [...path, id];
    if (geometry.kind === 'group') yield* placedGeometry(geometry.members, placement, itemPath);
    else yield { id, geometry, pose: placement, path: itemPath };
  }
}

function scaledPlaneAxis([x, y, z]: TorRosPoint) {
  const scale = Math.max(Math.abs(x), Math.abs(y), Math.abs(z));
  if (!scale || !Number.isFinite(scale)) throw new Error('Invalid plane axes.');
  return { vector: new Vector3(x / scale, y / scale, z / scale), scale };
}

export function planePoseInFrame(plane: TorRosPlane, placement?: TorRosPose): TorRosPose {
  // Use the normal as local Z and rebuild the other axes as a right-handed basis.
  const normal = scaledPlaneAxis(plane.normal).vector.normalize();
  const direction = scaledPlaneAxis(plane.direction).vector.normalize();
  const y = scaledPlaneAxis(new Vector3().crossVectors(normal, direction).toArray()).vector.normalize();
  const x = new Vector3().crossVectors(y, normal);
  const rotation = new Quaternion().setFromRotationMatrix(new Matrix4().makeBasis(x, y, normal));
  return composePoses(placement, {
    position: plane.origin,
    orientation: [rotation.x, rotation.y, rotation.z, rotation.w],
  })!;
}

export function point32({ x, y, z }: RosPoint): RosPoint {
  return toPoint([Math.fround(x), Math.fround(y), Math.fround(z)]);
}

export function toPointStamped(point: TorRosPoint, frame: TorRosFrame, pose?: TorRosPose) {
  return { header: rosHeader(frame), point: toPoint(point, pose) };
}

export function polylinePoints({ points, closed }: TorRosPolyline): RosPoint[] {
  const result = points.map((point) => toPoint(point));
  const first = result[0];
  const last = result.at(-1);
  if (closed && first && last && first.x === last.x && first.y === last.y && first.z === last.z) result.pop();
  if (result.length < (closed ? 3 : 2)) throw new Error('Polyline has too few points.');
  return result;
}

function pointMatrix(pose: TorRosPose): Matrix4 {
  return new Matrix4().makeRotationFromQuaternion(quaternion(pose.orientation)).setPosition(...pose.position);
}

export function toPolygonStamped(contour: TorRosPolyline, frame: TorRosFrame, pose?: TorRosPose) {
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
  return {
    header: rosHeader(frame),
    polygon: { points: points.map((value) => matrix
      ? point32(point.set(value.x, value.y, value.z).applyMatrix4(matrix))
      : point32(value)) },
  };
}

export function toPlane(plane: TorRosPlane, pose?: TorRosPose): { coef: [number, number, number, number] } {
  const placement = planePoseInFrame(plane, pose);
  const normal = new Vector3(0, 0, 1).applyQuaternion(quaternion(placement.orientation));
  const origin = new Vector3(...placement.position);
  // The origin lies on the plane, so d = −normal · origin in ax + by + cz + d = 0.
  return { coef: [...normal.toArray(), finite(-normal.dot(origin), 'Plane coefficient')] };
}

/** Validate native primitive dimensions once for all ROS geometry encoders. */
export function primitiveDimensions(primitive: TorRosPrimitive): number[] {
  if (primitive.shape === 'box') return primitive.size.map((value) => positive(value, 'Box size'));
  const radius = positive(primitive.radius, 'Radius');
  // Jazzy stores cylinder and cone dimensions in height, radius order.
  return primitive.shape === 'sphere' ? [radius] : [positive(primitive.height, 'Height'), radius];
}

export function toSolidPrimitive(primitive: TorRosPrimitive) {
  return { type: ROS_SOLID_PRIMITIVE_TYPES[primitive.shape], dimensions: primitiveDimensions(primitive), polygon: { points: [] } };
}

function validMeshIndex(index: number, vertexCount: number): boolean {
  return Number.isInteger(index) && index >= 0 && index < vertexCount && index <= 0xffffffff;
}

function meshTriangle(positions: ArrayLike<number>, corners: ArrayLike<number>, triangle: Triangle): [number, number, number] {
  const a = corners[0]!, b = corners[1]!, c = corners[2]!;
  if (corners.length !== 3 || ![a, b, c].every((index) => validMeshIndex(index, positions.length / 3))) {
    throw new Error('Mesh triangle has invalid vertex indices (out of range).');
  }
  triangle.a.fromArray(positions, a * 3);
  triangle.b.fromArray(positions, b * 3);
  triangle.c.fromArray(positions, c * 3);
  const area = triangle.getArea();
  if (!Number.isFinite(area) || area === 0) throw new Error('Mesh contains a degenerate triangle.');
  return [a, b, c];
}

/** Decode standard collision shapes into the same geometry contract used for publishing. */
export function readCollisionShape(shape: RosCollisionShape): TorRosCollisionGeometry {
  if (shape.kind === 'primitive') {
    const { type, dimensions } = shape.value;
    const kind = (Object.keys(ROS_SOLID_PRIMITIVE_TYPES) as TorRosPrimitive['shape'][])
      .find((name) => ROS_SOLID_PRIMITIVE_TYPES[name] === type);
    if (!kind) throw new Error(`Unsupported SolidPrimitive type ${type}; supported: BOX, SPHERE, CYLINDER, CONE.`);
    const count = kind === 'box' ? 3 : kind === 'sphere' ? 1 : 2;
    if (dimensions.length !== count) throw new Error('Invalid SolidPrimitive dimensions.');
    const [a, b, c] = Array.from(dimensions, (value) => positive(value, 'SolidPrimitive dimension'));
    if (kind === 'box') return { kind: 'primitive', shape: kind, size: [a!, b!, c!] };
    if (kind === 'sphere') return { kind: 'primitive', shape: kind, radius: a! };
    return { kind: 'primitive', shape: kind, height: a!, radius: b! };
  }
  if (shape.kind === 'mesh') {
    const { vertices, triangles } = shape.value;
    if (!vertices.length || !triangles.length) throw new Error('Mesh requires vertices and triangles.');
    const positions = new Float64Array(vertices.length * 3);
    const indices = new Uint32Array(triangles.length * 3);
    const triangle = new Triangle();
    vertices.forEach((vertex, index) => positions.set(readPoint(vertex), index * 3));
    triangles.forEach(({ vertex_indices }, index) => {
      indices.set(meshTriangle(positions, vertex_indices, triangle), index * 3);
    });
    return { kind: 'mesh', positions, indices };
  }
  const coefficients = Array.from(shape.value.coef);
  if (coefficients.length !== 4 || !coefficients.every(Number.isFinite)
    || !Math.hypot(coefficients[0]!, coefficients[1]!, coefficients[2]!)) {
    throw new Error('Plane requires four finite coefficients and a non-zero normal.');
  }
  const { vector, scale } = scaledPlaneAxis([coefficients[0]!, coefficients[1]!, coefficients[2]!]);
  const length = vector.length();
  const constant = coefficients[3]! / scale;
  const normalized = Number.isFinite(constant) ? constant / length : (coefficients[3]! / length) / scale;
  const plane = new Plane(vector.normalize(), finite(normalized, 'Plane coefficient'));
  const origin = plane.coplanarPoint(new Vector3());
  const direction = new Vector3(1, 0, 0).applyQuaternion(
    new Quaternion().setFromUnitVectors(new Vector3(0, 0, 1), plane.normal),
  );
  return { kind: 'plane', origin: origin.toArray(), normal: plane.normal.toArray(), direction: direction.toArray() };
}

/** Shared validated mesh data for indexed and expanded ROS triangle messages. */
export function meshFaces({ positions, indices }: TorRosMesh) {
  if (positions.length < 9 || positions.length % 3 !== 0) throw new Error('Mesh positions must contain complete vertices.');
  const vertexCount = positions.length / 3;
  const indexCount = indices?.length ?? vertexCount;
  if (indexCount < 3 || indexCount % 3 !== 0) throw new Error('Mesh must contain complete triangles.');
  const vertices = Array.from({ length: vertexCount }, (_, index) => {
    const offset = index * 3;
    return toPoint([positions[offset]!, positions[offset + 1]!, positions[offset + 2]!]);
  });
  const triangles: [number, number, number][] = [];
  const triangle = new Triangle();
  for (let offset = 0; offset < indexCount; offset += 3) {
    const a = indices ? indices[offset]! : offset;
    const b = indices ? indices[offset + 1]! : offset + 1;
    const c = indices ? indices[offset + 2]! : offset + 2;
    triangles.push(meshTriangle(positions, [a, b, c], triangle));
  }
  return { vertices, triangles };
}

export function toMesh(mesh: TorRosMesh): RosMesh {
  const { vertices, triangles } = meshFaces(mesh);
  return { vertices, triangles: triangles.map((vertex_indices) => ({ vertex_indices })) };
}
