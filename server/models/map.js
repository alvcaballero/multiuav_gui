import * as turf from '@turf/turf';
import { terrainProvider } from './terrain/terrainProvider.js';
import { terrainSampleSpacing, DEFAULT_TERRAIN_CLEARANCE_M } from './mission/missionSafety.js';
import { topologicalOrder, ALTITUDE_REF } from './mission/taskGraph.js';
import { logger } from '../common/logger.js';

export class mapModel {
  /**
   * Obtiene la elevación del terreno del proveedor configurado (models/terrain/terrainProvider.js).
   * Para el perfil del mapa un punto sin dato se dibuja a 0 m, pero el status avisa ('warning'): quien necesite
   * saber si el dato existe (el validador de misiones) usa el proveedor directamente.
   * @param {Array} locationList - Lista de coordenadas [lat, lng]
   * @returns {Object} Respuesta con status y results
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
      results: points.map((location, i) => ({ location, elevation: elevations[i] ?? 0 })),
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
   * Procesa un segmento largo interpolando puntos intermedios
   * @param {Array} previousWp - Waypoint anterior
   * @param {Array} currentWp - Waypoint actual
   * @param {number} distance - Distancia entre waypoints
   * @param {number} lastAccumulatedDistance - Distancia acumulada hasta el punto anterior
   * @param {number} spacing - Distancia entre muestras de terreno, en metros
   * @param {number} seg - Índice del waypoint donde empieza el segmento
   * @returns {Object} Objeto con puntos para la lista de waypoints y datos de altitud
   */
  static interpolateLongSegment(previousWp, currentWp, distance, lastAccumulatedDistance, spacing, seg) {
    const steps = Math.floor(distance / spacing) + 1;
    const interpolatedPoints = this.interpolatePointsAlongLine([previousWp, currentWp], steps, distance);

    const waypointCoords = [];
    const altitudeData = [];

    for (const point of interpolatedPoints) {
      waypointCoords.push([point.lat, point.lon]);
      const accumulatedDist = Number((lastAccumulatedDistance + point.dist).toFixed(1));
      // `seg` + `f` dicen entre qué waypoints cae el punto: con ellos el cliente recalcula `h` si cambia una altura
      const f = point.dist / distance;
      altitudeData.push({
        length: accumulatedDist,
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

        // Una muestra de terreno cada `spacing` metros, la misma que mira el validador
        if (segmentDistance >= spacing) {
          const { waypointCoords: interpolatedCoords, altitudeData: interpolatedAltitudes } =
            this.interpolateLongSegment(
              previousWaypoint,
              waypoint,
              segmentDistance,
              lastAccumulatedDistance,
              spacing,
              lastWaypointIndex
            );
          waypointCoords.push(...interpolatedCoords);
          altitudeData.push(...interpolatedAltitudes);
        }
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
   * @param {Array<{ homeRoute: number, altitudeRef: string }>} routeInfo - Por ruta: la ruta cuyo primer punto es su
   *   punto de despegue, y qué significa su altura
   * @param {Array<{ altitudeRef: string, homeElevation: number|null }>} [summaries] - Se llena, por ruta, con el
   *   suelo de su despegue y su `altitude_ref`
   * @returns {Array} Datos enriquecidos con elevación
   */
  static enrichWithElevationData(altitudeDataByRoute, points, elevations, routeInfo, summaries = []) {
    if (elevations.length !== points.length) {
      logger.error(`Elevation data does not match the points (${elevations.length} of ${points.length})`);
      throw new Error('No elevation data available');
    }

    // Donde empieza cada ruta en la lista plana de puntos
    const starts = [];
    let offset = 0;
    for (const routeData of altitudeDataByRoute) {
      starts.push(offset);
      offset += routeData.length;
    }

    let elevationIndex = 0;

    for (let routeIndex = 0; routeIndex < altitudeDataByRoute.length; routeIndex++) {
      const routeData = altitudeDataByRoute[routeIndex];
      const { homeRoute, altitudeRef, homeElevationOverride } = routeInfo[routeIndex];
      const homeElevation =
        homeElevationOverride !== undefined ? homeElevationOverride : (elevations[starts[homeRoute]] ?? null);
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
   * Para cada ruta, la ruta cuyo primer punto es su despegue. Las rutas de un mismo device comparten el del
   * primero en el orden del grafo de tareas (igual que el validador); sin `device` cada ruta parte de su propio punto.
   * @param {number} count - Cantidad de rutas
   * @param {Array<{task_id?: string, depends_on?: string[], device?: string}>} meta
   * @returns {number[]}
   */
  static homeRoutes(count, meta) {
    const natural = [...Array(count).keys()];
    let order = natural;
    const tasks = natural.map((i) => ({ task_id: meta[i]?.task_id, depends_on: meta[i]?.depends_on ?? [] }));
    if (tasks.every((t) => typeof t.task_id === 'string') && new Set(tasks.map((t) => t.task_id)).size === count) {
      try {
        const ids = topologicalOrder(tasks);
        // con un ciclo o una dependencia desconocida el orden queda corto: el del arreglo
        if (ids.length === count) order = ids.map((id) => tasks.findIndex((t) => t.task_id === id));
      } catch {
        order = natural;
      }
    }

    const byDevice = new Map();
    const homes = [...natural];
    for (const i of order) {
      const device = meta[i]?.device;
      if (device === undefined || device === null) continue;
      if (!byDevice.has(device)) byDevice.set(device, i);
      homes[i] = byDevice.get(device);
    }
    return homes;
  }

  /**
   * Calcula el perfil de elevación para un conjunto de rutas
   * Mide el terreno como el validador de misiones (missionSafety.js): una muestra cada `terrainSampleSpacing`, la
   * altura relativa sobre el suelo del despegue del device y `altitude_ref` respetado. Lo que el proveedor no sabe
   * queda en `null` y se avisa en `warning`, nunca se dibuja a 0 m.
   * @param {Array} routes - Lista de rutas, cada una con waypoints [lat, lng, alt]
   * @param {Array<{task_id?: string, depends_on?: string[], device?: string, altitude_ref?: string}>} [meta] - Por ruta
   *   (mismo orden): lo que hace falta para elegir su punto de despegue y leer su altura. Sin él: relativa y propio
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

    // Paso 2: Obtener elevación del terreno para todos los puntos (más los homePos de vehículos asignados si los hay)
    const routePoints = allWaypointCoords.map(([lat, lng]) => ({ lat, lng }));
    const extraHomePoints = [];
    const extraHomeIndexByRoute = new Map();
    for (let i = 0; i < routes.length; i++) {
      const hp = info[i]?.homePos;
      if (Array.isArray(hp) && Number.isFinite(hp[0]) && Number.isFinite(hp[1])) {
        extraHomeIndexByRoute.set(i, routePoints.length + extraHomePoints.length);
        extraHomePoints.push({ lat: hp[0], lng: hp[1] });
      }
    }
    const allQueryPoints = [...routePoints, ...extraHomePoints];
    let allElevations;
    let reason = null;
    try {
      ({ elevations: allElevations, reason } = await terrainProvider().elevations(allQueryPoints));
    } catch (error) {
      logger.error(`Elevation provider failed: ${error.message}`);
      allElevations = allQueryPoints.map(() => null);
      reason = error.message;
    }
    const elevations = allElevations.slice(0, routePoints.length);
    const unknown = elevations.filter((e) => e === null || e === undefined).length;
    const warning =
      unknown === 0 ? null : `terrain data missing for ${unknown} of ${routePoints.length} points${reason ? `: ${reason}` : ''}`;
    if (warning) logger.warn(`Elevation data incomplete: ${warning}`);

    // Paso 3: Enriquecer datos con elevación del terreno
    try {
      const homes = this.homeRoutes(routes.length, info);
      const routeInfo = routes.map((_, i) => {
        const extraIdx = extraHomeIndexByRoute.get(i);
        const homeElevationOverride = extraIdx !== undefined ? (allElevations[extraIdx] ?? null) : undefined;
        return {
          homeRoute: altitudeDataByRoute[homes[i]]?.length > 0 ? homes[i] : i,
          altitudeRef: info[i]?.altitude_ref ?? ALTITUDE_REF.RELATIVE,
          ...(homeElevationOverride !== undefined ? { homeElevationOverride } : {}),
        };
      });
      const summaries = [];
      const enrichedData = this.enrichWithElevationData(altitudeDataByRoute, routePoints, elevations, routeInfo, summaries);
      logger.info(`Elevation calculation successful, returning ${enrichedData.length} routes`);
      // `routes` and `minClearance` let the client mark the legs the validator would refuse (flight height - ground
      // under `minClearance`) and redo them when a waypoint height changes, with no new terrain request
      return { elevation: enrichedData, routes: summaries, minClearance: DEFAULT_TERRAIN_CLEARANCE_M, status: true, warning };
    } catch (error) {
      logger.error(`Error processing elevation profile: ${error.message}`);
      return { elevation: [], status: false, warning: null };
    }
  }

  /**
   * Interpola puntos a lo largo de una línea entre dos waypoints
   * Genera puntos intermedios equidistantes (excluyendo inicio y fin)
   * @param {Array} line - Array de dos puntos [inicio, fin], cada uno [lat, lng, ...]
   * @param {number} steps - Número de segmentos en los que dividir la línea
   * @param {number} totalDistance - Distancia total de la línea en metros
   * @returns {Array} Lista de puntos interpolados con {lat, lon, dist}
   */
  static interpolatePointsAlongLine(line, steps, totalDistance) {
    const startPoint = line[0];
    const endPoint = line[1];

    const latStep = (endPoint[0] - startPoint[0]) / steps;
    const lngStep = (endPoint[1] - startPoint[1]) / steps;
    const distStep = totalDistance / steps;

    const interpolatedPoints = [];

    // Generar puntos intermedios (excluyendo el punto inicial y final)
    for (let i = 1; i < steps; i++) {
      interpolatedPoints.push({
        lat: startPoint[0] + i * latStep,
        lon: startPoint[1] + i * lngStep,
        dist: i * distStep,
      });
    }

    return interpolatedPoints;
  }
}
