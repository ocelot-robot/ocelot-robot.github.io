/**
 * Shared data formats for the OCELOT playground.
 *
 * Conventions
 * - World frame: robot base at the origin, +x along the table away from the robot, +z up, metres.
 * - Quaternions are MuJoCo order [w, x, y, z].
 * - Camera frame (for predictions): OpenCV convention, +x right, +y down, +z forward, metres.
 */

export type Vec3 = [number, number, number];
export type Quat = [number, number, number, number];

export interface Pose {
  pos: Vec3;
  quat: Quat;
}

/** Initial configuration of a tabletop scene (public/playground/scenes/*.json). */
export interface SceneConfig {
  format: 'ocelot-scene/1';
  id: string;
  /** MuJoCo binary model, relative to public/playground/. */
  model: string;
  /** Visual mesh pack(s) (*.json + *.bin), relative to public/playground/. */
  visual: string | string[];
  /** Name of the MuJoCo camera that plays the robot's observation camera (used when `observation` is absent). */
  observationCamera: string;
  /** Explicit observation camera (e.g. the real robot's calibrated front camera). Overrides `observationCamera`. */
  observation?: { width: number; height: number; K: CameraCalibration['K']; T_world_cam: number[]; source?: string };
  /** Rendering style: 'basic' (v1 look) or 'realistic' (HDRI, PBR, scanned objects). Default 'basic'. */
  render?: 'basic' | 'realistic';
  /** Realistic look only: 'none' (plain background), 'blur' (blurred HDRI room), 'room' (HDRI projected onto a ground plane). */
  backdrop?: 'none' | 'blur' | 'room';
  robot: {
    name: string;
    joints: string[];
    home: number[];
    homeCtrl: number[];
  };
  /** Objects removed from this layout: parked out of sight on the floor and not rendered. */
  hidden?: string[];
  /** Initial poses of free-floating objects, keyed by body / free-joint name. */
  objects: Record<string, Pose>;
}

/** Pinhole calibration of the camera an observation was rendered from. */
export interface CameraCalibration {
  width: number;
  height: number;
  /** Intrinsics K = [[fx, 0, cx], [0, fy, cy], [0, 0, 1]], row-major. */
  K: [number, number, number, number, number, number, number, number, number];
  /** Camera-to-world transform, row-major 4x4, OpenCV camera axes. */
  T_world_cam: number[];
}

/**
 * Where a prediction came from. The UI always shows this; synthetic or edited
 * trajectories must never be presented as OCELOT output.
 */
export interface Provenance {
  source: 'ocelot-cached' | 'ocelot-live' | 'synthetic' | 'edited';
  /** Model checkpoint identifier, required for ocelot-* sources. */
  checkpoint?: string;
  /** Hash of the SceneConfig the observation was rendered from. */
  sceneHash?: string;
  createdAt: string;
  note?: string;
}

/** OCELOT output: P task-relevant points, each with a metric 3D path of N knots. */
export interface Prediction {
  format: 'ocelot-prediction/1';
  provenance: Provenance;
  sceneId: string;
  instruction: string;
  camera: CameraCalibration;
  /** Frame the points are expressed in. OCELOT predicts in the camera frame. */
  frame: 'camera' | 'world';
  numPoints: number;
  numKnots: number;
  /** points[p][k] = xyz of point p at knot k (knot 0 = current location). */
  points: Vec3[][];
  /** Name of the object the points were assigned to, if known. */
  object?: string;
}

/** Object SE(3) trajectory estimated from a Prediction (Kabsch per knot). */
export interface ObjectTrajectory {
  object: string;
  provenance: Provenance;
  /** World-frame object pose at each knot. */
  poses: Pose[];
  /** RMS point residual of the rigid fit at each knot, metres. */
  residuals: number[];
}
