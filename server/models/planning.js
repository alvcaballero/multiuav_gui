import { readDataFile, writeDataFile, getRandomInt } from '../common/utils.js';
import { missionsConfigData } from '../config/config.js';
import { markersModel } from './markers/markers.js';
import { assignmentsModel } from './markers/assignments.js';
import { basesModel } from './markers/bases.js';

const configPlanning = readDataFile('../config/planning/config.yaml');
var initPlanning = readDataFile(missionsConfigData);
import { missionLogger as logger } from '../common/logger.js';
import { deviceModelsModel } from './deviceModels/deviceModels.js';
import { requirementProblems } from './planningRequirements.js';

// Each mission type says which vehicle types and capabilities can fly it (decodeMissionRequest
// filters on them).
const planningProblems = requirementProblems(configPlanning, Object.keys(deviceModelsModel.getCapabilities()));
if (planningProblems.length) {
  logger.warn(`planning/config.yaml: ${planningProblems.join('; ')}`);
}

const firstplanning = {
  id: 1234,
  name: 'no mission',
  objetivo: { id: 1 },
  loc: [],
  meteo: [],
  settings: {},
  markersbase: [],
  elements: [],
  assignments: [],
};

if (Object.keys(initPlanning).length === 0) {
  logger.warn('init planning is empty, using default');
  initPlanning = firstplanning;
}

export class planningModel {
  static getTypes() {
    logger.debug('Mission types map');
    return configPlanning.missionTypes.map((mission) => ({
      id: mission.id,
      name: mission.name,
      type: mission.type,
      case: mission.case,
      description: mission.description,
    }));
  }
  static getParam(id) {
    logger.debug(`Mission params id=${id}`);
    // missionTypes ids are NOT guaranteed to match their array position (e.g.
    // id:3 sits at index 3 but has case:1, same as the id:1 entry) — look up
    // by real id instead of indexing the array by position.
    return configPlanning.missionTypes.find((m) => m.id === Number(id))?.data;
  }
  static getMissionTypes() {
    logger.debug('Mission types all');
    return configPlanning.missionTypes;
  }
  /** A mission type by its real id (`{ id, name, type, case, data… }`), undefined if there is none. */
  static getMissionType(id) {
    return configPlanning.missionTypes.find((m) => m.id === Number(id));
  }
  // markersbase/elements/assignments now live in SQL (ElementGroup/ElementItem/
  // Base/Assignment) — this rebuilds the same legacy blob the client/planner
  // expect, sourcing that portion from SQL and the rest (objetivo/loc/meteo/id)
  // from the residual YAML.
  static async getDefault() {
    const { markersbase, elements } = await markersModel.getMarkers({ withJoints: true });
    const assignments = await markersModel.getAssignments();
    return {
      ...initPlanning,
      id: getRandomInt(100000000),
      markersbase,
      elements,
      assignments,
    };
  }
  static getPlanning() {
    //console.log('Get default planing ');
    return {
      name: initPlanning.name,
      objetivo: initPlanning.objetivo,
      loc: initPlanning.loc,
      meteo: initPlanning.meteo,
      bases: initPlanning.bases,
      settings: initPlanning.settings,
    };
  }
  static async getBasesSettings() {
    logger.debug('Get bases settings (from assignments)');
    return await assignmentsModel.getBasesSettings();
  }

  static async getBases() {
    logger.debug('get bases (landing sites)');
    return await basesModel.getAll();
  }

  // `value` is the full legacy-shaped payload the client sends (objetivo/loc/
  // meteo/id plus markersbase/elements/assignments). The SQL portion is
  // upserted into the tables; the rest keeps being persisted to the residual
  // YAML, same as before.
  static async setDefault(value) {
    const { markersbase, elements, assignments, ...residual } = value;
    const savedMarkers = await markersModel.setMarkers({ markersbase, elements, assignments });
    initPlanning = { ...initPlanning, ...residual };
    let response = await writeDataFile(missionsConfigData, initPlanning);
    const savedAssignments = await markersModel.getAssignments();
    return {
      result: response,
      markersbase: savedMarkers.markersbase,
      elements: savedMarkers.elements,
      assignments: savedAssignments,
    };
  }
}
