// Shared lightweight refs & scene object names connecting R3FWaypointGhost (inside Canvas),
// CameraControls, R3DMarkers, R3FMission, and Scene3DWaypointReadout (HTML overlay).

export const GHOST_OBJECT_NAME = 'mission-waypoint-ghost';
export const MISSION_OVERLAY_NAME = 'scene3d-mission-overlay';

// True while the operator is picking a 3D surface point to aim the selected waypoint's camera.
export const aimModeActiveRef = { current: false };

// Direct DOM reference to the 4:3 Gimbal Camera POV viewfinder slot (null when collapsed/hidden).
export const povViewportElRef = { current: null };
