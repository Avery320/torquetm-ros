/** Evaluated geometry in metres, independent of any CAD kernel or ROS transport. */
export type TorRosPoint = readonly [x: number, y: number, z: number];
export type TorRosRotation = readonly [x: number, y: number, z: number, w: number];

export interface TorRosPose {
  readonly position: TorRosPoint;
  readonly orientation: TorRosRotation;
}

export interface TorRosFrame {
  readonly frameId: string;
  readonly stamp: { readonly sec: number; readonly nanosec: number };
}

export interface TorRosPolyline {
  readonly kind: 'polyline';
  readonly points: readonly TorRosPoint[];
  readonly closed: boolean;
}

export interface TorRosPlane {
  readonly kind: 'plane';
  readonly origin: TorRosPoint;
  readonly normal: TorRosPoint;
  readonly direction: TorRosPoint;
}

export interface TorRosMesh {
  readonly kind: 'mesh';
  readonly positions: ArrayLike<number>;
  readonly indices?: ArrayLike<number>;
}

export type TorRosPrimitive = { readonly kind: 'primitive' } & (
  | { readonly shape: 'box'; readonly size: TorRosPoint }
  | { readonly shape: 'sphere'; readonly radius: number }
  | { readonly shape: 'cylinder'; readonly radius: number; readonly height: number }
  | {
    readonly shape: 'cone';
    readonly radius: number;
    readonly height: number;
    /** Existing tessellation in the centred primitive coordinates for RViz. */
    readonly mesh?: TorRosMesh;
  }
  | {
    readonly shape: 'prism';
    readonly height: number;
    /** Polygon in the local XY plane, centered on the shape's XY bounds. */
    readonly base: readonly TorRosPoint[];
    readonly mesh?: TorRosMesh;
  }
);

export type TorRosGeometry =
  | { readonly kind: 'point'; readonly position: TorRosPoint }
  | TorRosPolyline
  | TorRosPlane
  | TorRosMesh
  | TorRosPrimitive
  | { readonly kind: 'group'; readonly members: readonly TorRosGeometryItem[] };

export interface TorRosGeometryItem {
  readonly id: string;
  readonly geometry: TorRosGeometry;
  /** Rigid placement relative to the parent group or the message frame. */
  readonly pose?: TorRosPose;
}
