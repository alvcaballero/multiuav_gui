import { z } from 'zod';
import { FIRMWARE, VEHICLE_TYPE } from '../../config/status.js';

// Shape of ONE device model file (config/devices/device_models/<key>.yaml): WHAT a vehicle is, apart
// from how the GCS talks to it (its interface). Strict like the interfaces: a typo is an error.

const key = z.string().regex(/^[A-Za-z0-9_]+$/);
const positive = z.number().positive();

// Field names are Smart-Flies-MUAVPlanner's (files/devices.yaml, modules/uav.py): it is the planner
// that consumes them (energy model of a rotorcraft).
const physics = z
  .object({
    mass: positive.optional(), // kg
    number_of_rotors: z.number().int().positive().optional(),
    rotor_blades: z.number().int().positive().optional(),
    rotor_radius: positive.optional(), // m
    blade_chord: positive.optional(), // m, at 0.7 R
    lift_coefficient: z.number().optional(),
    draft_coefficient: z.number().optional(), // (sic) drag coefficient, Smart-Flies' name
    induced_power_factor: z.number().optional(),
    energy_efficiency: z.number().optional(),
    P0_numerical_constant: z.number().optional(),
    equivalent_flat_plate_area: positive.optional(), // m²
  })
  .strict();

const battery = z
  .object({
    number: z.number().int().positive().optional(),
    capacity: positive.optional(), // mAh
    number_of_cells: z.number().int().positive().optional(),
    voltage_per_cell: positive.optional(), // V
    // min: nominal flight time on a full battery, what a planner budgets each flight with (its own reserve and the
    // battery of the moment come on top). Absent = the planner's default.
    flight_time_min: positive.optional(),
  })
  .strict();

// m/s. `mission`: cruise as it flies its missions (a multicopter's, or a VTOL on its rotors);
// `fixed_wing`: cruise on the wing (a fixed wing, or a VTOL after its transition).
// m/s. `max`: the most it is flown at (an operating limit, not necessarily the manufacturer's). `navigation`: between
// targets and to/from the base (transit; the GCS's reach check, flightBudget.js). `mission`: a DEFAULT inspection
// speed only: how fast an inspection goes depends more on the inspection than on the vehicle, so a request's own
// cruise speed wins. Neither may exceed `max`.
const speeds = z
  .object({
    max: positive.optional(),
    mission: positive.optional(),
    navigation: positive.optional(),
    fixed_wing: positive.optional(),
  })
  .strict()
  .superRefine((s, ctx) => {
    if (s.max === undefined) return;
    for (const key of ['mission', 'navigation']) {
      if (s[key] !== undefined && s[key] > s.max)
        ctx.addIssue({ code: 'custom', path: [key], message: `${key} (${s[key]} m/s) is above max (${s.max} m/s)` });
    }
  });

// What a planner must respect, and what the mission validator warns about (missionValidator.js
// geometry: estimates, never a refusal).
const limits = z
  .object({
    min_turn_radius: positive.optional(), // m, on the wing
    min_fixed_wing_altitude: positive.optional(), // m over the takeoff, while on the wing
  })
  .strict();

// A VTOL's transitions (PX4 VT_* parameters): how much room switching between rotors and wing takes.
const vtol = z
  .object({
    transition_airspeed: positive.optional(), // m/s: the transition to the wing ends here (VT_ARSP_TRANS)
    front_transition_duration: positive.optional(), // s (VT_F_TRANS_DUR)
    back_transition_deceleration: positive.optional(), // m/s² braking back to the rotors (VT_B_DEC_MSS)
  })
  .strict();

// Range of each obstacle sensor, [min, max] in metres.
const range = z.tuple([z.number().min(0), z.number().positive()]);
const obstacleSensor = z.record(z.enum(['down', 'front', 'right', 'back', 'left', 'up']), range);

// Inspection / gimbal camera optics (used by the 3D ghost frustum & Gimbal POV).
// Absent = client defaults (72° HFOV, 4:3, 24 mm 35mm-equiv focal length).
const camera = z
  .object({
    hfov_deg: z.number().gt(5).lt(175).optional(), // horizontal FOV in degrees at base focal length
    aspect: z.number().gt(0.2).lt(5).optional(), // width / height (e.g. 1.333 for 4:3, 1.5 for 3:2, 1.778 for 16:9)
    focal_mm: positive.optional(), // 35mm-equivalent base focal length in mm (reference for `zoom_camera`)
  })
  .strict();

export const deviceModelSchema = z
  .object({
    extends: key.optional(),
    abstract: z.boolean().optional(),
    vehicleType: z.enum(Object.values(VEHICLE_TYPE)).optional(),
    // The firmwares this airframe runs. Not declared = not known: compatible with any interface of
    // its vehicle type (the generic models, and a vehicle whose autopilot nobody wrote down).
    firmware: z
      .array(z.enum(Object.values(FIRMWARE)))
      .min(1)
      .refine((list) => new Set(list).size === list.length, 'repeated firmware')
      .optional(),
    // The interfaces (categories) a device of this model can use, written out: the device form offers
    // exactly these. Each one is checked at boot against the compatibility rule (vehicle type +
    // firmware), so a hand-written list cannot name one that cannot drive it. [] = none yet.
    interfaces: z
      .array(key)
      .refine((list) => new Set(list).size === list.length, 'repeated interface')
      .optional(),
    // What the vehicle can do (config/devices/capabilities.yaml): `standard` it always has, `optional`
    // only when the device enables it (hardware fitted on that unit: RTK, a gimbal). `'*'` = every
    // capability its interface implements (the generic models: a vehicle nobody described).
    capabilities: z.union([z.literal('*'), z.record(key, z.enum(['standard', 'optional']))]).optional(),
    label: z.string().min(1).optional(),
    icon: key.optional(), // client map icon (preloadImages.js mapIcons)
    model3d: key.optional(), // another model whose folder holds the GLB, or a client key (ModelLoader.jsx); a folder's own file needs none
    physics: physics.optional(),
    battery: battery.optional(),
    speeds: speeds.optional(),
    limits: limits.optional(),
    // m: how close to a waypoint counts as reaching it (the GCS's own tracking, missionWpTracking). A fixed wing
    // cannot pass within the default (WP_ACCEPTANCE_RADIUS_M). Not part of what a planner is told.
    wp_acceptance_radius: positive.optional(),
    // %: the lowest battery the GCS lets a task take off with (missionValidator.batteryProblems). Not part of what a
    // planner is told. Absent = BATTERY_MIN_TAKEOFF_PERCENT.
    min_takeoff_battery: z.number().min(0).max(100).optional(),
    // %: threshold below which `positionReducers` raises `battery_low` (and the dispatcher contains the active task).
    // Absent = BATTERY_LOW_PERCENT.
    low_battery: z.number().min(0).max(100).optional(),
    vtol: vtol.optional(),
    obstacle_sensor: obstacleSensor.optional(),
    camera: camera.optional(),
  })
  .strict();

export function deviceModelShapeProblems(def) {
  const result = deviceModelSchema.safeParse(def ?? {});
  if (result.success) return [];
  return result.error.issues.map(({ path, message }) => ({ path, message }));
}
