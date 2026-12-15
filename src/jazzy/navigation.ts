import type { TorRosFrame, TorRosGeometryItem, TorRosPose } from '../geometry-spec.js';
import { toPoseArray } from './poses.js';
import { composePoses, pointsInFrame, positive, rosHeader, rosPose, rosTime } from './shapes.js';

function stampedPoses(poses: readonly TorRosPose[], frame: TorRosFrame) {
  const message = toPoseArray(poses, frame);
  return { header: message.header, poses: message.poses.map((pose) => ({ header: message.header, pose })) };
}

export function toPath(poses: readonly TorRosPose[], frame: TorRosFrame, placement?: TorRosPose) {
  return stampedPoses(placement ? poses.map((pose) => composePoses(placement, pose)!) : poses, frame);
}

export function toGoals(poses: readonly TorRosPose[], frame: TorRosFrame) {
  const { header, poses: goals } = stampedPoses(poses, frame);
  return { header, goals };
}

export function toGridCells(items: readonly TorRosGeometryItem[], frame: TorRosFrame, width: number, height: number) {
  return {
    header: rosHeader(frame),
    cell_width: positive(Math.fround(width), 'Cell width'),
    cell_height: positive(Math.fround(height), 'Cell height'),
    cells: pointsInFrame(items),
  };
}

export interface TorRosMapGrid {
  readonly loadTime: TorRosFrame['stamp'];
  readonly resolution: number;
  readonly width: number;
  readonly height: number;
  /** Pose of the lower-left corner of the first cell in the message frame. */
  readonly origin: TorRosPose;
}

export function toMapMetaData(grid: TorRosMapGrid) {
  const { width, height } = grid;
  if (![width, height].every((value) => Number.isInteger(value) && value > 0 && value <= 0xffffffff)) {
    throw new Error('Grid width and height must be positive uint32 dimensions.');
  }
  return {
    map_load_time: rosTime(grid.loadTime),
    resolution: positive(Math.fround(grid.resolution), 'Grid resolution'),
    width, height, origin: rosPose(grid.origin),
  };
}

export function toOccupancyGrid(grid: TorRosMapGrid, data: ArrayLike<number>, frame: TorRosFrame) {
  const info = toMapMetaData(grid);
  if (data.length !== info.width * info.height) throw new Error('Occupancy values must match the grid dimensions.');
  return {
    header: rosHeader(frame), info,
    data: Array.from(data, (value) => {
      if (!Number.isInteger(value) || value < -128 || value > 127) throw new Error('Occupancy values must be int8.');
      return value;
    }),
  };
}
