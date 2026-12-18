import type {
  TorRosFrame,
  TorRosLeafGeometry,
  TorRosGeometryItem,
  TorRosMesh,
  TorRosPoint,
  TorRosPose,
  TorRosPrimitive,
} from '../geometry-spec.js';
import {
  composePoses,
  finite,
  placedGeometry,
  planePoseInFrame,
  polylinePoints,
  positive,
  rosHeader,
  toPoint,
  rosPose,
  toMesh,
  toSolidPrimitive,
  type RosPoint,
  type RosPose,
} from './shapes.js';

export const ROS_MARKER_TYPE = 'visualization_msgs/msg/Marker';
export const ROS_MARKER_ARRAY_TYPE = 'visualization_msgs/msg/MarkerArray';

export const ROS_MARKER_TYPES = {
  ARROW: 0,
  CUBE: 1,
  SPHERE: 2,
  CYLINDER: 3,
  LINE_STRIP: 4,
  LINE_LIST: 5,
  CUBE_LIST: 6,
  SPHERE_LIST: 7,
  POINTS: 8,
  TEXT_VIEW_FACING: 9,
  MESH_RESOURCE: 10,
  TRIANGLE_LIST: 11,
  ARROW_STRIP: 12,
} as const;
const UNIT: TorRosPoint = [1, 1, 1];
// Use Jazzy's empty asset fields in both Foxglove CDR and rosbridge JSON.
const NO_MARKER_ASSETS = {
  texture_resource: '',
  texture: { header: { stamp: { sec: 0, nanosec: 0 }, frame_id: '' }, format: '', data: [] },
  uv_coordinates: [],
  text: '',
  mesh_resource: '',
  mesh_file: { filename: '', data: [] },
  mesh_use_embedded_materials: false,
} as const;

export interface RosColor {
  readonly r: number;
  readonly g: number;
  readonly b: number;
  readonly a: number;
}

export interface TorRosMarkerOptions {
  readonly namespace: string;
  readonly color?: RosColor;
  readonly pointSize?: number;
  readonly lineWidth?: number;
  readonly planeAxisLength?: number;
  readonly lifetime?: TorRosFrame['stamp'];
}

export interface RosMarker extends Readonly<typeof NO_MARKER_ASSETS> {
  readonly header: ReturnType<typeof rosHeader>;
  readonly ns: string;
  readonly id: number;
  readonly action: 0 | 2;
  readonly type: number;
  readonly pose: RosPose;
  readonly scale: RosPoint;
  readonly color: RosColor;
  readonly points: readonly RosPoint[];
  readonly colors: readonly RosColor[];
  readonly lifetime: TorRosFrame['stamp'];
  readonly frame_locked: boolean;
}

export interface RosMarkerArray { readonly markers: readonly RosMarker[] }

type MarkerGeometry = {
  readonly type: number;
  readonly scale: TorRosPoint;
  readonly points?: readonly RosPoint[];
  readonly colors?: readonly RosColor[];
  readonly pose?: TorRosPose;
};

function meshMarker(mesh: TorRosMesh): MarkerGeometry {
  // TRIANGLE_LIST consumes three explicit vertices per face in the source winding.
  const { vertices, triangles } = toMesh(mesh);
  return { type: ROS_MARKER_TYPES.TRIANGLE_LIST, scale: UNIT, points: triangles.flatMap(({ vertex_indices }) => vertex_indices.map((index) => vertices[index]!)) };
}

function primitiveMarker(primitive: TorRosPrimitive): MarkerGeometry {
  if (primitive.shape === 'cone') {
    if (!primitive.mesh) throw new Error('A cone needs its existing mesh for RViz.');
    return meshMarker(primitive.mesh);
  }
  const { dimensions } = toSolidPrimitive(primitive);
  if (primitive.shape === 'box') return { type: ROS_MARKER_TYPES.CUBE, scale: primitive.size };
  if (primitive.shape === 'sphere') {
    const diameter = dimensions[0]! * 2;
    return { type: ROS_MARKER_TYPES.SPHERE, scale: [diameter, diameter, diameter] };
  }
  const diameter = dimensions[1]! * 2;
  return { type: ROS_MARKER_TYPES.CYLINDER, scale: [diameter, diameter, dimensions[0]!] };
}

function markerGeometry(
  geometry: TorRosLeafGeometry,
  pointSize: number,
  lineWidth: number,
  planeAxisLength: number,
): MarkerGeometry {
  const lineScale: TorRosPoint = [lineWidth, 1, 1];
  switch (geometry.kind) {
    case 'point':
      return { type: ROS_MARKER_TYPES.POINTS, scale: [pointSize, pointSize, 1], points: [toPoint(geometry.position)] };
    case 'polyline': {
      const points = polylinePoints(geometry);
      if (geometry.closed) points.push(points[0]!);
      return { type: points.length === 2 ? ROS_MARKER_TYPES.LINE_LIST : ROS_MARKER_TYPES.LINE_STRIP, scale: lineScale, points };
    }
    case 'plane': {
      const origin = toPoint([0, 0, 0]);
      const length = planeAxisLength;
      const red = { r: 1, g: 0, b: 0, a: 1 };
      const green = { r: 0, g: 1, b: 0, a: 1 };
      const blue = { r: 0, g: 0, b: 1, a: 1 };
      return {
        type: ROS_MARKER_TYPES.LINE_LIST,
        scale: lineScale,
        pose: planePoseInFrame(geometry),
        points: [origin, toPoint([length, 0, 0]), origin, toPoint([0, length, 0]), origin, toPoint([0, 0, length])],
        colors: [red, red, green, green, blue, blue],
      };
    }
    case 'mesh':
      return meshMarker(geometry);
    case 'primitive':
      return primitiveMarker(geometry);
  }
}

export function toMarkerArray(
  items: readonly TorRosGeometryItem[],
  frame: TorRosFrame,
  options: TorRosMarkerOptions,
): RosMarkerArray {
  const header = rosHeader(frame);
  if (!options.namespace.trim()) throw new Error('A marker namespace is required.');
  const color = options.color ?? { r: 0.34, g: 0.66, b: 0.94, a: 1 };
  if ([color.r, color.g, color.b, color.a].some((value) => finite(value, 'Marker color') < 0 || value > 1)) {
    throw new Error('Each marker color channel must be between 0 and 1.');
  }
  const pointSize = positive(options.pointSize ?? 0.01, 'Point size');
  const lineWidth = positive(options.lineWidth ?? 0.002, 'Line width');
  const planeAxisLength = positive(options.planeAxisLength ?? 0.1, 'Plane axis length');
  const lifetime = options.lifetime ?? { sec: 0, nanosec: 0 };
  if (!Number.isInteger(lifetime.sec) || lifetime.sec < 0 || lifetime.sec > 0x7fffffff
    || !Number.isInteger(lifetime.nanosec) || lifetime.nanosec < 0 || lifetime.nanosec >= 1_000_000_000) {
    throw new Error('Invalid Marker lifetime.');
  }
  const markers: RosMarker[] = [];
  const identities = new Set<string>();

  for (const { id, geometry, pose, path } of placedGeometry(items)) {
    if (path.some((segment) => !segment.trim())) throw new Error('Marker items require stable IDs.');
    // RViz keys markers by namespace and ID. Escape each path segment so it uniquely identifies a leaf.
    const ns = [options.namespace, ...path].map(encodeURIComponent).join('/');
    if (identities.has(ns)) throw new Error(`Duplicate marker identity ${id}.`);
    identities.add(ns);
    let data: MarkerGeometry;
    try {
      data = markerGeometry(geometry, pointSize, lineWidth, planeAxisLength);
    } catch (error) {
      throw new Error(`${path.join(' / ')}: ${error instanceof Error ? error.message : String(error)}`, { cause: error });
    }
    markers.push({
      ...NO_MARKER_ASSETS,
      header, ns, id: 0, type: data.type, action: 0,
      pose: rosPose(composePoses(pose, data.pose)),
      scale: toPoint(data.scale),
      color, points: data.points ?? [], colors: data.colors ?? [],
      lifetime, frame_locked: false,
    });
  }

  if (!markers.length) throw new Error('No geometry to publish.');
  return { markers };
}

export function toMarker(item: TorRosGeometryItem, frame: TorRosFrame, options: TorRosMarkerOptions): RosMarker {
  const { markers } = toMarkerArray([item], frame, options);
  if (markers.length !== 1) throw new Error('This geometry requires a MarkerArray.');
  return markers[0]!;
}

/** ROS Marker DELETE addresses one previously published namespace and ID. */
export function toMarkerDelete(marker: RosMarker): RosMarker {
  return { ...marker, action: 2, points: [], colors: [], lifetime: { sec: 0, nanosec: 0 } };
}
