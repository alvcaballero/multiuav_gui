import * as turf from '@turf/turf';
import { terrainProvider } from './terrain/terrainProvider.js';
import {
  pointsBetween,
  takeoffsInOrder,
  terrainSampleSpacing,
  DEFAULT_TERRAIN_CLEARANCE_M,
} from './mission/missionSafety.js';
import { topologicalOrder, ALTITUDE_REF } from './mission/taskGraph.js';
import { logger } from '../common/logger.js';

export class mapModel {
  /**
   * Obtiene la elevación del terreno del proveedor configurado (models/terrain/terrainProvider.js).
   * Un punto sin dato queda en `null` (nunca 0) y el status avisa ('warning'), con el motivo en `reason`. Lo usa la
   * exportación de la escena 3D; el perfil del editor es `calcElevation`.
   * @param {Array} locationList - Lista de coordenadas [lat, lng]
   * @returns {Object} Respuesta con status, reason (texto o null) y results
   */
  static async ApiElevation(locationList) {
    if (!locationList || locationList.length === 0) {
      return { status: 'ok', results: [] };
    }

    logger.info(`Fetching elevation data for ${locationList.length} points`);
    const points = locationList.map(([lat, lng]) => ({ lat, lng }));
    const { elevations, reason } = await terrainProvider().elevations(points);
    if (reason) logger.warn(`Elevation data incomplete: ${reason}`);

    return {
      status: elevations.some((e) => e === null) ? 'warning' : 'ok',
      reason,
      results: points.map((location, i) => ({ location, elevation: elevations[i] ?? null })),
    };
  }

  /**
   * Calcula la distancia entre dos waypoints usando turf.js
   * @param {Array} wp1 - Primer waypoint [lat, lng, alt]
   * @param {Array} wp2 - Segundo waypoint [lat, lng, alt]
   * @returns {number} Distancia en metros
   */
  static calculateDistanceBetweenWaypoints(wp1, wp2) {
    // Convertir de [lat, lng, alt] a [lng, lat] para turf.js (formato GeoJSON)
    const point1 = [wp1[1], wp1[0]];
    const point2 = [wp2[1], wp2[0]];
    const line = turf.lineString([point1, point2]);
    return turf.length(line, { units: 'meters' });
  }

  /**
   * Calcula la longitud acumulada de una ruta hasta un punto dado
   * @param {Array} waypoints - Lista de waypoints acumulados [lat, lng, alt]
   * @returns {number} Longitud total en metros
   */
  static calculateAccumulatedLength(waypoints) {
    if (waypoints.length < 2) return 0;
    // Convertir de [lat, lng, alt] a [lng, lat] para turf.js (formato GeoJSON)
    const geoJsonCoords = waypoints.map((wp) => [wp[1], wp[0]]);
    const line = turf.lineString(geoJsonCoords);
    return turf.length(line, { units: 'meters' });
  }

  /**
   * Los puntos intermedios de un segmento (ninguno si es más corto que `spacing`), los mismos que mira el validador
   * @param {Array} previousWp - Waypoint anterior
   * @param {Array} currentWp - Waypoint actual
   * @param {number} distance - Distancia entre waypoints
   * @param {number} lastAccumulatedDistance - Distancia acumulada hasta el punto anterior
   * @param {number} spacing - Distancia entre muestras de terreno, en metros
   * @param {number} seg - Índice del waypoint donde empieza el segmento
   * @returns {Object} Objeto con puntos para la lista de waypoints y datos de altitud
   */
  static interpolateSegment(previousWp, currentWp, distance, lastAccumulatedDistance, spacing, seg) {
    const waypointCoords = [];
    const altitudeData = [];

    for (const { f, lat, lng } of pointsBetween(previousWp, currentWp, spacing)) {
      waypointCoords.push([lat, lng]);
      // `seg` + `f` dicen entre qué waypoints cae el punto: con ellos el cliente recalcula `h` si cambia una altura
      altitudeData.push({
        length: Number((lastAccumulatedDistance + distance * f).toFixed(1)),
        uav: null, // Puntos interpolados no tienen altitud de UAV definida
        h: previousWp[2] + (currentWp[2] - previousWp[2]) * f, // la altura que dice la ruta en este punto
        seg,
        f,
      });
    }

    return { waypointCoords, altitudeData };
  }

  /**
   * Procesa una ruta individual extrayendo waypoints y calculando distancias
   * @param {Array} route - Lista de waypoints de la ruta [lat, lng, alt]
   * @param {number} spacing - Distancia entre muestras de terreno, en metros
   * @returns {Object} Objeto con coordenadas y datos de altitud
   */
  static processRoute(route, spacing) {
    const waypointCoords = [];
    const altitudeData = [];
    const accumulatedWaypoints = [];
    let lastWaypointIndex = 0;
    let lastAccumulatedDistance = 0;

    for (let index = 0; index < route.length; index++) {
      const waypoint = route[index];
      const altitude = waypoint[2];
      accumulatedWaypoints.push(waypoint);

      let currentLength = 0;

      if (index > 0) {
        currentLength = this.calculateAccumulatedLength(accumulatedWaypoints);
        const previousWaypoint = route[lastWaypointIndex];
        const segmentDistance = this.calculateDistanceBetweenWaypoints(previousWaypoint, waypoint);

        const between = this.interpolateSegment(
          previousWaypoint,
          waypoint,
          segmentDistance,
          lastAccumulatedDistance,
          spacing,
          lastWaypointIndex
        );
        waypointCoords.push(...between.waypointCoords);
        altitudeData.push(...between.altitudeData);
      }

      // Añadir el waypoint actual
      waypointCoords.push([waypoint[0], waypoint[1]]);
      altitudeData.push({
        length: Number(currentLength.toFixed(1)),
        uav: altitude,
        h: altitude,
      });

      lastWaypointIndex = index;
      lastAccumulatedDistance = Number(currentLength.toFixed(1));
    }

    return { waypointCoords, altitudeData };
  }

  /**
   * Enriquece los datos de altitud con información de elevación del terreno
   * Un dato que el proveedor no tiene queda en `null` (nunca 0): sin el suelo no hay terreno que dibujar y, si la
   * altura es relativa, tampoco la altura absoluta del UAV.
   * @param {Array} altitudeDataByRoute - Datos de altitud organizados por ruta
   * @param {Array<{lat: number, lng: number}>} points - Coordenadas pedidas, en el orden de las rutas
   * @param {(number|null)[]} elevations - Elevación de cada punto
   * @param {Array<{ homeElevation: number|null, altitudeRef: string }>} routeInfo - Por ruta: el suelo de su despegue y
   *   qué significa su altura
   * @param {Array<{ altitudeRef: string, homeElevation: number|null }>} [summaries] - Se llena, por ruta, con el
   *   suelo de su despegue y su `altitude_ref`
   * @returns {Array} Datos enriquecidos con elevación
   */
  static enrichWithElevationData(altitudeDataByRoute, points, elevations, routeInfo, summaries = []) {
    if (elevations.length !== points.length) {
      logger.error(`Elevation data does not match the points (${elevations.length} of ${points.length})`);
      throw new Error('No elevation data available');
    }

    let elevationIndex = 0;

    for (let routeIndex = 0; routeIndex < altitudeDataByRoute.length; routeIndex++) {
      const routeData = altitudeDataByRoute[routeIndex];
      const { homeElevation, altitudeRef } = routeInfo[routeIndex];
      // con esto y `h` de cada punto el cliente rehace la altura absoluta sin volver a pedir el terreno
      summaries.push({ altitudeRef, homeElevation: homeElevation === null ? null : Number(Number(homeElevation).toFixed(1)) });
      let waypointCounter = 0;

      for (let pointIndex = 0; pointIndex < routeData.length; pointIndex++) {
        const point = routeData[pointIndex];
        const ground = elevations[elevationIndex] ?? null;

        // Añadir datos de elevación del terreno
        point.terrain_elevation = ground === null ? null : Number(Number(ground).toFixed(1));
        point.lat = Number(points[elevationIndex].lat);
        point.lng = Number(points[elevationIndex].lng);
        point.rt = routeIndex;

        // Si es un waypoint real (no interpolado), calcular altura absoluta del UAV
        if (point.uav !== null) {
          point.wp = waypointCounter;
          if (altitudeRef === ALTITUDE_REF.AMSL) {
            point.uavheight = Number(point.uav).toFixed(1);
          } else {
            // relativa: sobre el suelo del punto de despegue
            point.uavheight = homeElevation === null ? null : (Number(point.uav) + homeElevation).toFixed(1);
          }
          waypointCounter++;
        }

        elevationIndex++;
      }
    }

    return altitudeDataByRoute;
  }

  /**
   * Para cada ruta, el lugar de su despegue, con la misma regla que el validador (`takeoffsInOrder`): el primer
   * waypoint o, si el device ya voló otra antes, donde esa lo dejó. Sin `device` cada ruta parte de su propio punto.
   * @param {Array} routes - Lista de rutas, cada una con waypoints [lat, lng, alt]
   * @param {Array<{task_id?: string, depends_on?: string[], device?: string, mode_landing?: number}>} meta
   * @returns {({lat: number, lng: number}|undefined)[]} undefined en una ruta sin waypoints
   */
  static takeoffPlaces(routes, meta) {
    const tasks = routes.map((route, i) => ({
      task_id: meta[i]?.task_id,
      depends_on: meta[i]?.depends_on ?? [],
      device: meta[i]?.device ?? i,
      params: { mode_landing: meta[i]?.mode_landing },
      wp: route.map((pos) => ({ pos })),
    }));
    let order = tasks;
    if (tasks.every((t) => typeof t.task_id === 'string') && new Set(tasks.map((t) => t.task_id)).size === tasks.length) {
      try {
        const ids = topologicalOrder(tasks);
        // con un ciclo o una dependencia desconocida el orden queda corto: el del arreglo
        if (ids.length === tasks.length) order = ids.map((id) => tasks.find((t) => t.task_id === id));
      } catch {
        order = tasks;
      }
    }
    const takeoffs = takeoffsInOrder(order);
    return tasks.map((task) => takeoffs.get(task));
  }

  /**
   * Calcula el perfil de elevación para un conjunto de rutas
   * Mide el terreno como el validador de misiones (missionSafety.js): una muestra cada `terrainSampleSpacing`, la
   * altura relativa sobre el suelo del despegue de la tarea y `altitude_ref` respetado. El despegue sale del plan
   * (`takeoffPlaces`), nunca de donde está el vehículo ahora: un plan da siempre el mismo perfil (el desnivel con el
   * vehículo real lo mira el preflight). Lo que el proveedor no sabe queda en `null` y se avisa en `warning`, nunca se
   * dibuja a 0 m.
   * @param {Array} routes - Lista de rutas, cada una con waypoints [lat, lng, alt]
   * @param {Array<{task_id?: string, depends_on?: string[], device?: string, altitude_ref?: string,
   *   mode_landing?: number}>} [meta] - Por ruta (mismo orden): lo que hace falta para elegir su
   *   punto de despegue y leer su altura. Sin él: relativa y propio
   * @returns {Object} Objeto con elevation (datos de elevación), status (éxito/fallo) y warning (texto o null)
   */
  static async calcElevation(routes, meta = []) {
    if (!routes || routes.length === 0) {
      return { elevation: [], routes: [], minClearance: DEFAULT_TERRAIN_CLEARANCE_M, status: true, warning: null };
    }

    logger.info(`Calculating elevation profile for ${routes.length} route(s)`);
    const info = Array.isArray(meta) ? meta : [];

    // Paso 1: Procesar todas las rutas y extraer waypoints
    const totalLength = routes.reduce((sum, route) => sum + this.calculateAccumulatedLength(route), 0);
    const spacing = terrainSampleSpacing(totalLength);
    const allWaypointCoords = [];
    const altitudeDataByRoute = [];

    for (const route of routes) {
      const { waypointCoords, altitudeData } = this.processRoute(route, spacing);
      allWaypointCoords.push(...waypointCoords);
      altitudeDataByRoute.push(altitudeData);
    }

    logger.debug(`Total waypoint coords: ${allWaypointCoords.length}, Routes processed: ${altitudeDataByRoute.length}`);

    // Paso 2: Obtener elevación del terreno para todos los puntos
    const points = allWaypointCoords.map(([lat, lng]) => ({ lat, lng }));
    let elevations;
    let reason = null;
    try {
      ({ elevations, reason } = await terrainProvider().elevations(points));
    } catch (error) {
      logger.error(`Elevation provider failed: ${error.message}`);
      elevations = points.map(() => null);
      reason = error.message;
    }
    const unknown = elevations.filter((e) => e === null || e === undefined).length;
    const warning =
      unknown === 0 ? null : `terrain data missing for ${unknown} of ${points.length} points${reason ? `: ${reason}` : ''}`;
    if (warning) logger.warn(`Elevation data incomplete: ${warning}`);

    // Paso 3: Enriquecer datos con elevación del terreno
    try {
      // un despegue es siempre un waypoint de alguna ruta: su suelo ya se pidió
      const keyOf = ({ lat, lng }) => `${lat},${lng}`;
      const groundAt = new Map(points.map((point, i) => [keyOf(point), elevations[i] ?? null]));
      const routeInfo = this.takeoffPlaces(routes, info).map((takeoff, i) => ({
        homeElevation: takeoff ? (groundAt.get(keyOf(takeoff)) ?? null) : null,
        altitudeRef: info[i]?.altitude_ref ?? ALTITUDE_REF.RELATIVE,
      }));
      const summaries = [];
      const enrichedData = this.enrichWithElevationData(altitudeDataByRoute, points, elevations, routeInfo, summaries);
      logger.info(`Elevation calculation successful, returning ${enrichedData.length} routes`);
      // `routes` and `minClearance` let the client mark the legs the validator would refuse (flight height - ground
      // under `minClearance`) and redo them when a waypoint height changes, with no new terrain request
      return { elevation: enrichedData, routes: summaries, minClearance: DEFAULT_TERRAIN_CLEARANCE_M, status: true, warning };
    } catch (error) {
      logger.error(`Error processing elevation profile: ${error.message}`);
      return { elevation: [], status: false, warning: null };
    }
  }
}
