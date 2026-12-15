import type { TorRosFrame, TorRosGeometryItem, TorRosPose } from '../geometry-spec.js';
import { placedGeometry, rosHeader, rosPose, toMesh, toPlane, toSolidPrimitive, type RosMesh, type RosPose } from './shapes.js';

export const ROS_APPLY_PLANNING_SCENE_TYPE = 'moveit_msgs/srv/ApplyPlanningScene';

export interface RosCollisionObject {
  readonly header: ReturnType<typeof rosHeader>;
  readonly pose: RosPose;
  readonly id: string;
  readonly type: { readonly key: string; readonly db: string };
  readonly primitives: ReturnType<typeof toSolidPrimitive>[];
  readonly primitive_poses: RosPose[];
  readonly meshes: RosMesh[];
  readonly mesh_poses: RosPose[];
  readonly planes: ReturnType<typeof toPlane>[];
  readonly plane_poses: RosPose[];
  readonly subframe_names: readonly string[];
  readonly subframe_poses: readonly RosPose[];
  readonly operation: 0 | 1;
}

export interface RosPlanningSceneDiff {
  readonly is_diff: true;
  readonly robot_state: { readonly is_diff: true };
  readonly world: { readonly collision_objects: readonly RosCollisionObject[] };
}

export interface TorRosSceneChanges {
  readonly add?: {
    readonly items: readonly TorRosGeometryItem[];
    readonly frame: TorRosFrame;
    readonly allowInfinitePlanes?: boolean;
  };
  readonly remove?: readonly string[];
}

function collisionObject(
  id: string,
  operation: RosCollisionObject['operation'],
  header = { frame_id: '', stamp: { sec: 0, nanosec: 0 } },
  pose?: TorRosPose,
): RosCollisionObject {
  // An empty REMOVE ID tells MoveIt to clear the world.
  const identity = id.trim();
  if (!identity) throw new Error('A collision object ID is required.');
  return {
    id: identity, operation, header, pose: rosPose(pose),
    primitives: [], primitive_poses: [], meshes: [], mesh_poses: [], planes: [], plane_poses: [],
    type: { key: '', db: '' }, subframe_names: [], subframe_poses: [],
  };
}

export function toCollisionObject(
  item: TorRosGeometryItem,
  frame: TorRosFrame,
  allowInfinitePlanes = false,
): RosCollisionObject {
  const object = collisionObject(item.id, 0, rosHeader(frame), item.pose);
  // Keep the root pose on the object and place each shape relative to that root.
  const members = item.geometry.kind === 'group' ? item.geometry.members : [{ id: item.id, geometry: item.geometry }];
  for (const { geometry, pose } of placedGeometry(members)) {
    switch (geometry.kind) {
      case 'group':
        break;
      case 'primitive':
        object.primitives.push(toSolidPrimitive(geometry));
        object.primitive_poses.push(rosPose(pose));
        break;
      case 'mesh':
        object.meshes.push(toMesh(geometry));
        object.mesh_poses.push(rosPose(pose));
        break;
      case 'plane':
        if (!allowInfinitePlanes) throw new Error('Infinite collision planes require an explicit option.');
        object.planes.push(toPlane(geometry));
        object.plane_poses.push(rosPose(pose));
        break;
      case 'point':
      case 'polyline':
        throw new Error('Points and curves require an explicit collision shape.');
    }
  }

  if (!object.primitives.length && !object.meshes.length && !object.planes.length) {
    throw new Error('A collision object needs at least one shape.');
  }
  return object;
}

/** Construct a world-only diff. The caller selects the service and sends the request. */
export function toPlanningSceneDiff({ add, remove = [] }: TorRosSceneChanges): RosPlanningSceneDiff {
  const collision_objects = add?.items.map((item) => {
    try { return toCollisionObject(item, add.frame, add.allowInfinitePlanes); }
    catch (error) {
      throw new Error(`${item.id}: ${error instanceof Error ? error.message : String(error)}`, { cause: error });
    }
  }) ?? [];
  for (const id of remove) collision_objects.push(collisionObject(id, 1));
  if (!collision_objects.length) throw new Error('No collision object changes.');
  if (new Set(collision_objects.map(({ id }) => id)).size !== collision_objects.length) {
    throw new Error('A scene update must use each collision object ID once.');
  }
  return { is_diff: true, robot_state: { is_diff: true }, world: { collision_objects } };
}
