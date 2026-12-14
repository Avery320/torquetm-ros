import type { TorRosFrame, TorRosGeometry, TorRosGeometryItem, TorRosPose } from '../geometry-spec.js';
import { composePoses, rosHeader, rosPose, toMesh, toPlane, toSolidPrimitive, type RosMesh, type RosPose } from './shapes.js';

export const ROS_APPLY_PLANNING_SCENE_TYPE = 'moveit_msgs/srv/ApplyPlanningScene';

interface CollisionShapes {
  primitives: ReturnType<typeof toSolidPrimitive>[];
  primitive_poses: RosPose[];
  meshes: RosMesh[];
  mesh_poses: RosPose[];
  planes: ReturnType<typeof toPlane>[];
  plane_poses: RosPose[];
}

export interface RosCollisionObject extends Readonly<CollisionShapes> {
  readonly header: ReturnType<typeof rosHeader>;
  readonly pose: RosPose;
  readonly id: string;
  readonly type: { readonly key: string; readonly db: string };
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

function emptyShapes(): CollisionShapes {
  return { primitives: [], primitive_poses: [], meshes: [], mesh_poses: [], planes: [], plane_poses: [] };
}

function objectIdentity(id: string): string {
  const identity = id.trim();
  // An empty REMOVE ID tells MoveIt to clear the world.
  if (!identity) throw new Error('A collision object ID is required.');
  return identity;
}

export function toCollisionObject(
  item: TorRosGeometryItem,
  frame: TorRosFrame,
  allowInfinitePlanes = false,
): RosCollisionObject {
  const shapes = emptyShapes();
  function append(geometry: TorRosGeometry, local?: TorRosPose): void {
    switch (geometry.kind) {
      case 'group':
        for (const member of geometry.members) append(member.geometry, composePoses(local, member.pose));
        return;
      case 'primitive':
        shapes.primitives.push(toSolidPrimitive(geometry));
        shapes.primitive_poses.push(rosPose(local));
        return;
      case 'mesh':
        shapes.meshes.push(toMesh(geometry));
        shapes.mesh_poses.push(rosPose(local));
        return;
      case 'plane':
        if (!allowInfinitePlanes) throw new Error('Infinite collision planes require an explicit option.');
        shapes.planes.push(toPlane(geometry));
        shapes.plane_poses.push(rosPose(local));
        return;
      case 'point':
      case 'polyline':
        throw new Error('Points and curves require an explicit collision shape.');
    }
  }

  // Keep the root pose relative to the ROS frame and the shape poses relative to the object.
  append(item.geometry);
  if (!shapes.primitives.length && !shapes.meshes.length && !shapes.planes.length) {
    throw new Error('A collision object needs at least one shape.');
  }
  return {
    ...shapes, id: objectIdentity(item.id), header: rosHeader(frame), pose: rosPose(item.pose),
    type: { key: '', db: '' }, subframe_names: [], subframe_poses: [], operation: 0,
  };
}

/** Construct a world-only diff. The caller selects the service and sends the request. */
export function toPlanningSceneDiff({ add, remove = [] }: TorRosSceneChanges): RosPlanningSceneDiff {
  const collision_objects = add?.items.map((item) => {
    try { return toCollisionObject(item, add.frame, add.allowInfinitePlanes); }
    catch (error) {
      throw new Error(`${item.id}: ${error instanceof Error ? error.message : String(error)}`, { cause: error });
    }
  }) ?? [];
  for (const id of remove) {
    collision_objects.push({
      ...emptyShapes(), id: objectIdentity(id), header: { frame_id: '', stamp: { sec: 0, nanosec: 0 } },
      pose: rosPose(), type: { key: '', db: '' }, subframe_names: [], subframe_poses: [], operation: 1,
    });
  }
  if (!collision_objects.length) throw new Error('No collision object changes.');
  if (new Set(collision_objects.map(({ id }) => id)).size !== collision_objects.length) {
    throw new Error('A scene update must use each collision object ID once.');
  }
  return { is_diff: true, robot_state: { is_diff: true }, world: { collision_objects } };
}
