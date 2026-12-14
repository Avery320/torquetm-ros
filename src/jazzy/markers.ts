import type {
  TorRosFrame,
  TorRosGeometry,
  TorRosGeometryItem,
  TorRosMesh,
  TorRosPoint,
  TorRosPose,
  TorRosPrimitive,
} from '../geometry-spec.js';
import {
  composePoses,
  finite,
  planePose,
  polylinePoints,
  positive,
  rosHeader,
  rosPoint,
  rosPose,
  toMesh,
  toSolidPrimitive,
  type RosPoint,
  type RosPose,
} from './shapes.js';

export const ROS_MARKER_TYPE = 'visualization_msgs/msg/Marker';
export const ROS_MARKER_ARRAY_TYPE = 'visualization_msgs/msg/MarkerArray';

const TYPE = { cube: 1, sphere: 2, cylinder: 3, lineStrip: 4, lineList: 5, points: 8, triangles: 11 } as const;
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
}

export interface RosMarker extends Readonly<typeof NO_MARKER_ASSETS> {
  readonly header: ReturnType<typeof rosHeader>;
  readonly ns: string;
  readonly id: number;
  readonly action: 0;
  readonly type: number;
  readonly pose: RosPose;
  readonly scale: RosPoint;
  readonly color: RosColor;
  readonly points: readonly RosPoint[];
  readonly colors: readonly RosColor[];
  readonly lifetime: { readonly sec: 0; readonly nanosec: 0 };
  readonly frame_locked: boolean;
}

export interface RosMarkerArray { readonly markers: readonly RosMarker[] }

type Leaf = Exclude<TorRosGeometry, { kind: 'group' }>;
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
  return { type: TYPE.triangles, scale: UNIT, points: triangles.flatMap(({ vertex_indices }) => vertex_indices.map((index) => vertices[index]!)) };
}

function primitiveMarker(primitive: TorRosPrimitive): MarkerGeometry {
  if (primitive.shape === 'cone') {
    if (!primitive.mesh) throw new Error('A cone needs its existing mesh for RViz.');
    return meshMarker(primitive.mesh);
  }
  const { dimensions } = toSolidPrimitive(primitive);
  if (primitive.shape === 'box') return { type: TYPE.cube, scale: primitive.size };
  if (primitive.shape === 'sphere') {
    const diameter = dimensions[0]! * 2;
    return { type: TYPE.sphere, scale: [diameter, diameter, diameter] };
  }
  const diameter = dimensions[1]! * 2;
  return { type: TYPE.cylinder, scale: [diameter, diameter, dimensions[0]!] };
}

function markerGeometry(
  geometry: Leaf,
  pointSize: number,
  lineWidth: number,
  planeAxisLength: number,
): MarkerGeometry {
  const lineScale: TorRosPoint = [lineWidth, 1, 1];
  switch (geometry.kind) {
    case 'point':
      return { type: TYPE.points, scale: [pointSize, pointSize, 1], points: [rosPoint(geometry.position)] };
    case 'polyline': {
      const points = polylinePoints(geometry);
      if (geometry.closed) points.push(points[0]!);
      return { type: points.length === 2 ? TYPE.lineList : TYPE.lineStrip, scale: lineScale, points };
    }
    case 'plane': {
      const origin = rosPoint([0, 0, 0]);
      const length = planeAxisLength;
      const red = { r: 1, g: 0, b: 0, a: 1 };
      const green = { r: 0, g: 1, b: 0, a: 1 };
      const blue = { r: 0, g: 0, b: 1, a: 1 };
      return {
        type: TYPE.lineList,
        scale: lineScale,
        pose: planePose(geometry),
        points: [origin, rosPoint([length, 0, 0]), origin, rosPoint([0, length, 0]), origin, rosPoint([0, 0, length])],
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
  const markers: RosMarker[] = [];
  const identities = new Set<string>();

  function append(item: TorRosGeometryItem, path: readonly string[], parent?: TorRosPose): void {
    if (!item.id.trim()) throw new Error('Marker items require stable IDs.');
    const nextPath = [...path, item.id];
    const pose = composePoses(parent, item.pose);
    const geometry = item.geometry;
    if (geometry.kind === 'group') {
      for (const child of geometry.members) append(child, nextPath, pose);
      return;
    }
    // RViz keys markers by namespace and ID. Escape each path segment so it uniquely identifies a leaf.
    const ns = nextPath.map(encodeURIComponent).join('/');
    if (identities.has(ns)) throw new Error(`Duplicate marker identity ${item.id}.`);
    identities.add(ns);
    let data: MarkerGeometry;
    try {
      data = markerGeometry(geometry, pointSize, lineWidth, planeAxisLength);
    } catch (error) {
      throw new Error(`${nextPath.slice(1).join(' / ')}: ${error instanceof Error ? error.message : String(error)}`, { cause: error });
    }
    markers.push({
      ...NO_MARKER_ASSETS,
      header, ns, id: 0, type: data.type, action: 0,
      pose: rosPose(composePoses(pose, data.pose)),
      scale: rosPoint(data.scale),
      color, points: data.points ?? [], colors: data.colors ?? [],
      lifetime: { sec: 0, nanosec: 0 }, frame_locked: false,
    });
  }

  for (const item of items) append(item, [options.namespace]);
  if (!markers.length) throw new Error('No geometry to publish.');
  return { markers };
}

export function toMarker(item: TorRosGeometryItem, frame: TorRosFrame, options: TorRosMarkerOptions): RosMarker {
  const { markers } = toMarkerArray([item], frame, options);
  if (markers.length !== 1) throw new Error('This geometry requires a MarkerArray.');
  return markers[0]!;
}
