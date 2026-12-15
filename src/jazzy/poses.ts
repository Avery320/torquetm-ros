import type { TorRosFrame, TorRosGeometryItem, TorRosPlane, TorRosPose } from '../geometry-spec.js';
import { composePoses, finite, placedGeometry, planePose, rosHeader, rosPose, toVector3 } from './shapes.js';

export function planePoseInFrame(plane: TorRosPlane, placement?: TorRosPose): TorRosPose {
  return composePoses(placement, planePose(plane))!;
}

export function planePosesInFrame(items: readonly TorRosGeometryItem[]): TorRosPose[] {
  const poses: TorRosPose[] = [];
  for (const { geometry, pose } of placedGeometry(items)) {
    if (geometry.kind === 'group') continue;
    if (geometry.kind !== 'plane') throw new Error('Select only Planes.');
    poses.push(planePoseInFrame(geometry, pose));
  }
  if (!poses.length) throw new Error('Select at least one Plane.');
  return poses;
}

export function toPose(plane: TorRosPlane, placement?: TorRosPose) {
  return rosPose(planePoseInFrame(plane, placement));
}

export function toPoseStamped(plane: TorRosPlane, frame: TorRosFrame, placement?: TorRosPose) {
  return { header: rosHeader(frame), pose: toPose(plane, placement) };
}

export function toPoseArray(poses: readonly TorRosPose[], frame: TorRosFrame) {
  if (!poses.length) throw new Error('Select at least one pose.');
  return { header: rosHeader(frame), poses: poses.map(rosPose) };
}

/** Pose2D can represent a plane whose origin and axes already lie in the reference XY plane. */
export function toPose2D(plane: TorRosPlane, placement?: TorRosPose) {
  const pose = planePoseInFrame(plane, placement);
  const { x, y, z } = rosPose(pose).position;
  const normal = toVector3([0, 0, 1], pose);
  if (Math.abs(z) > 1e-9 || Math.hypot(normal.x, normal.y) > 1e-9 || normal.z <= 0) {
    throw new Error('Pose2D needs a Plane aligned with the reference XY plane.');
  }
  const direction = toVector3([1, 0, 0], pose);
  return { x, y, theta: Math.atan2(direction.y, direction.x) };
}

export function toPoseWithCovariance(plane: TorRosPlane, covariance: readonly number[], placement?: TorRosPose) {
  if (covariance.length !== 36) throw new Error('Enter 36 covariance values in row-major order.');
  return { pose: toPose(plane, placement), covariance: Array.from(covariance, (value) => finite(value, 'Covariance')) };
}

export function toPoseWithCovarianceStamped(
  plane: TorRosPlane, frame: TorRosFrame, covariance: readonly number[], placement?: TorRosPose,
) {
  return { header: rosHeader(frame), pose: toPoseWithCovariance(plane, covariance, placement) };
}

export function toQuaternionStamped(plane: TorRosPlane, frame: TorRosFrame, placement?: TorRosPose) {
  return { header: rosHeader(frame), quaternion: toPose(plane, placement).orientation };
}

export function toTransform(plane: TorRosPlane, placement?: TorRosPose) {
  const { position, orientation } = toPose(plane, placement);
  return { translation: position, rotation: orientation };
}

export function toTransformStamped(plane: TorRosPlane, frame: TorRosFrame, childFrameId: string, placement?: TorRosPose) {
  const header = rosHeader(frame);
  const child_frame_id = childFrameId.trim();
  if (!child_frame_id || child_frame_id === header.frame_id || /^\/|\s/.test(child_frame_id)
    || /^\/|\s/.test(header.frame_id)) {
    throw new Error('Enter a distinct Child Frame and use TF frame IDs without leading slashes or whitespace.');
  }
  return { header, child_frame_id, transform: toTransform(plane, placement) };
}

export function toTFMessage(transforms: readonly ReturnType<typeof toTransformStamped>[]) {
  return { transforms: [...transforms] };
}
