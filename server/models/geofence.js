import sequelize from '../common/sequelize.js';
import { eventBus, EVENTS } from '../common/eventBus.js';

const changed = (result) => {
  eventBus.emitSafe(EVENTS.GEOFENCES_CHANGED);
  return result;
};

export const geofenceModel = {
  async getAll() {
    return await sequelize.models.Geofence.findAll();
  },

  async getById(id) {
    return await sequelize.models.Geofence.findOne({ where: { id: id } });
  },

  async create(geofence) {
    const { attributes, name, description, area } = geofence;

    return changed(
      await sequelize.models.Geofence.create({
        attributes: attributes || {},
        name,
        description: description || '',
        area,
      })
    );
  },

  async update(id, geofence) {
    const { attributes, name, description, area } = geofence;
    let myGeofence = await sequelize.models.Geofence.findOne({ where: { id: id } });
    if (!myGeofence) {
      return null;
    }
    if (name) myGeofence.name = name;
    if (area) myGeofence.area = area;
    // '' is a value: the operator cleared it
    if (description !== undefined) myGeofence.description = description;
    if (attributes) myGeofence.attributes = attributes;
    await myGeofence.save();
    return changed(myGeofence);
  },

  async delete(id) {
    return changed(await sequelize.models.Geofence.destroy({ where: { id: id } }));
  },
};
