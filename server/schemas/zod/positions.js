import { z } from 'zod';
import {
  ARM_STATE as ARM,
  FLIGHT_PHASE as PHASE,
  FLIGHT_MODE as MODE,
  VTOL_STATE as VTOL,
  MISSION_EXEC_STATE as MISSION_EXEC,
} from '../../config/status.js';

export const ARM_STATE = z.enum(Object.values(ARM));
export const FLIGHT_PHASE = z.enum(Object.values(PHASE));
export const FLIGHT_MODE = z.enum(Object.values(MODE));
export const VTOL_STATE = z.enum(Object.values(VTOL));
export const MISSION_EXEC_STATE = z.enum(Object.values(MISSION_EXEC));
export const ALARM_STATE = z.enum(['None', 'threat', 'confirm', 'UNDEFINED']);

export const GimbalSchema = z.object({
  x: z.number(),
  y: z.number(),
  z: z.number(),
});

export const ObstacleInfoSchema = z.object({
  down: z.number().nullable(),
  front: z.number().nullable(),
  right: z.number().nullable(),
  back: z.number().nullable(),
  left: z.number().nullable(),
  up: z.number().nullable(),
});

const NO_DATA = [null, null, null, null, null, null];

export const TRAJECTORY_MAX_POINTS = 100;
export const PlannedTrajectorySchema = z.object({
  frame: z.string(), // the frame the robot publishes it in; points are not converted
  points: z.array(z.tuple([z.number(), z.number(), z.number()])).max(TRAJECTORY_MAX_POINTS + 1),
});

export const PositionAttributesSchema = z.object({
  batteryLevel: z.number().nullable().default(null),
  gimbal: z.array(z.number().nullable()).nullable().default(null),
  obstacle_info: z.array(z.number().nullable()).default(NO_DATA),
  obstacleAt: z.array(z.number().nullable()).default(NO_DATA), // server ms of each reading
  batteryAt: z.number().optional(),
  trajectory: PlannedTrajectorySchema.extend({ at: z.number() }).optional(),
  takeoff_height: z.number().default(400),
  wp_reached: z.number().nullable().default(null),
  armState: ARM_STATE.default(ARM.UNKNOWN),
  flightPhase: FLIGHT_PHASE.default(PHASE.UNKNOWN),
  flightMode: FLIGHT_MODE.default(MODE.UNKNOWN),
  vtolState: VTOL_STATE.optional(),
  failsafe: z.boolean().optional(),
  missionExecState: MISSION_EXEC_STATE.optional(),
  alarm: ALARM_STATE.default('UNDEFINED'),
  home: z.array(z.number()).optional(),
  localOrigin: z.array(z.number()).optional(),
  MIC_1: z.number().optional(),
  MIC_2: z.number().optional(),
  MIC_3: z.number().optional(),
  Metano: z.number().optional(),
  Alcohol: z.number().optional(),
  CO: z.number().optional(),
});

export const PositionSchema = z.object({
  deviceId: z.number(),
  latitude: z.number().optional(),
  longitude: z.number().optional(),
  altitude: z.number().optional(),
  accuracy: z.number().default(0.0),
  speed: z.number().default(0.0),
  course: z.number().default(0.0),
  deviceTime: z.date().optional(),
  receivedAt: z.number().nullable().default(null), // server ms of the last telemetry
  ageMs: z.number().nullable().optional(), // only in GET /positions
  attributes: PositionAttributesSchema,
});

export const CameraSchema = z.object({
  deviceId: z.number(),
  type: z.string(),
  source: z.string(),
  resolution: z
    .object({
      width: z.number(),
      height: z.number(),
    })
    .optional(),
  fps: z.number().optional(),
});
