import { Model, DataTypes } from 'sequelize';

const Geofence_TABLE = 'Geofence';

const GeofenceSchema = {
  id: {
    allowNull: false,
    autoIncrement: true,
    primaryKey: true,
    type: DataTypes.INTEGER,
  },
  name: {
    allowNull: false,
    type: DataTypes.STRING,
  },
  description: {
    type: DataTypes.STRING,
    defaultValue: '',
  },
  area: {
    // WKT: a polygon of a few vertices is already over VARCHAR(255)
    type: DataTypes.TEXT,
  },
  attributes: {
    type: DataTypes.JSON,
    defaultValue: {},
  },
};

class Geofence extends Model {
  static associate() {
    // associate
  }

  static config(sequelize) {
    return {
      sequelize,
      tableName: Geofence_TABLE,
      modelName: 'Geofence',
      timestamps: false,
    };
  }
}

export { Geofence_TABLE, GeofenceSchema, Geofence };
