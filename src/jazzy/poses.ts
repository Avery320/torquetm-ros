import type { TorRosFrame, TorRosGeometryItem, TorRosPlane, TorRosPose } from '../geometry-spec.js';
import { composePoses, placedGeometry, planePoseInFrame, rosHeader, rosPose } from './shapes.js';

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

function toPose(plane: TorRosPlane, placement?: TorRosPose) {
  return rosPose(planePoseInFrame(plane, placement));
}

export function toPoseStamped(plane: TorRosPlane, frame: TorRosFrame, placement?: TorRosPose) {
  return { header: rosHeader(frame), pose: toPose(plane, placement) };
}

export function toPoseArray(poses: readonly TorRosPose[], frame: TorRosFrame, placement?: TorRosPose) {
  if (!poses.length) throw new Error('Select at least one pose.');
  return { header: rosHeader(frame), poses: poses.map((pose) => rosPose(composePoses(placement, pose))) };
}

export function toPath(poses: readonly TorRosPose[], frame: TorRosFrame, placement?: TorRosPose) {
  const message = toPoseArray(poses, frame, placement);
  return { header: message.header, poses: message.poses.map((pose) => ({ header: message.header, pose })) };
}

export function toTransformStamped(plane: TorRosPlane, frame: TorRosFrame, childFrameId: string, placement?: TorRosPose) {
  const header = rosHeader(frame);
  const child_frame_id = childFrameId.trim();
  if (!child_frame_id || child_frame_id === header.frame_id || /^\/|\s/.test(child_frame_id)
    || /^\/|\s/.test(header.frame_id)) {
    throw new Error('Enter a distinct Child Frame and use TF frame IDs without leading slashes or whitespace.');
  }
  const { position, orientation } = toPose(plane, placement);
  return { header, child_frame_id, transform: { translation: position, rotation: orientation } };
}

export function toTFMessage(transforms: readonly ReturnType<typeof toTransformStamped>[]) {
  return { transforms: [...transforms] };
}
