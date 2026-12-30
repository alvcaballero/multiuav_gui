// Raises an Event when a device enters or leaves a geofence. It only TELLS the operator: nothing is sent to the
// vehicle. Every geofence is watched, the ones hidden on the map too.
import { eventBus, EVENTS } from '../common/eventBus.js';
import { logger } from '../common/logger.js';
import { shapeOf } from './geofenceShape.js';

/** A device inside counts as out only this far from the border: GPS noise on it is not a string of alerts. */
export const EXIT_MARGIN_M = 5;

class GeofenceMonitor {
  constructor() {
    this._zones = [];
    /** deviceId → ids of the geofences it is in */
    this._inside = new Map();
  }

  /** Dependencies are injected from server.js. */
  async start({ getGeofences, getPosition, getDevice, addEvent }) {
    Object.assign(this, { _getGeofences: getGeofences, _getPosition: getPosition, _getDevice: getDevice });
    this._addEvent = addEvent;
    eventBus.onSafe(EVENTS.GEOFENCES_CHANGED, () => this.reload());
    eventBus.onSafe(EVENTS.POSITION_RECEIVED, ({ deviceId }) => this.check(deviceId));
    await this.reload();
  }

  async reload() {
    const geofences = await this._getGeofences();
    this._zones = geofences.flatMap(({ id, name, area }) => {
      const distance = shapeOf(area);
      return distance ? [{ id, name, distance }] : [];
    });
    // a deleted geofence is not "left"
    const ids = new Set(this._zones.map((zone) => zone.id));
    for (const inside of this._inside.values()) {
      for (const id of inside) if (!ids.has(id)) inside.delete(id);
    }
  }

  /**
   * The state changes before anything is awaited, so two positions in a row do not raise the same alert.
   * @returns {Promise<void>}
   */
  async check(deviceId) {
    const { latitude, longitude } = this._getPosition(deviceId) ?? {};
    // 0,0 is a receiver without a fix
    if (!Number.isFinite(latitude) || !Number.isFinite(longitude) || (latitude === 0 && longitude === 0)) return;

    const inside = this._inside.get(deviceId) ?? new Set();
    this._inside.set(deviceId, inside);

    const changes = [];
    for (const zone of this._zones) {
      const meters = zone.distance(latitude, longitude);
      if (!inside.has(zone.id) && meters <= 0) {
        inside.add(zone.id);
        changes.push({ zone, entered: true });
      } else if (inside.has(zone.id) && meters > EXIT_MARGIN_M) {
        inside.delete(zone.id);
        changes.push({ zone, entered: false });
      }
    }
    if (!changes.length) return;

    try {
      const device = await this._getDevice(deviceId);
      const who = device?.name ?? `Device ${deviceId}`;
      for (const { zone, entered } of changes) {
        await this._addEvent({
          type: entered ? 'error' : 'info',
          deviceId,
          attributes: {
            action: 'Geofence',
            geofenceId: zone.id,
            transition: entered ? 'enter' : 'exit',
            message: `${who} ${entered ? 'entered' : 'left'} no-fly zone "${zone.name}"`,
          },
        });
      }
    } catch (error) {
      logger.error(`Geofence alert for device ${deviceId} failed: ${error.message}`);
    }
  }
}

export const geofenceMonitor = new GeofenceMonitor();
