import { Model, DataTypes, Sequelize } from 'sequelize';
import { MissionPlan } from './missionPlan.model.js';

const Mission_TABLE = 'Mission';

// One execution of a MissionPlan: its state and results. Flying the same plan twice is two missions.
const MissionSchema = {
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
  // The plan it flies, always: what was asked is one step further, in MissionPlan.requestId.
  planId: {
    allowNull: false,
    type: DataTypes.INTEGER,
    references: {
      model: MissionPlan,
      key: 'id',
    },
  },
  trigger: {
    type: DataTypes.STRING,
    defaultValue: 'automatic',
  },
  // The mission this one continues, and how ('relief': it flies what that one left undone).
  parentMissionId: {
    type: DataTypes.INTEGER,
    allowNull: true,
    references: {
      model: Mission_TABLE,
      key: 'id',
    },
  },
  relation: {
    type: DataTypes.STRING,
    allowNull: true,
  },
  uav: {
    type: DataTypes.JSON,
  },
  status: {
    allowNull: false,
    type: DataTypes.STRING,
    defaultValue: 'init',
  },
  initTime: {
    allowNull: false,
    type: DataTypes.DATE,
    defaultValue: Sequelize.NOW,
  },
  endTime: {
    type: DataTypes.DATE,
  },
  results: {
    type: DataTypes.JSON,
  },
  errorMessage: {
    type: DataTypes.STRING,
    allowNull: true,
  },
  // A loaded mission (init) waits for its command until then; null once commanded, or when it never expires.
  expiresAt: {
    type: DataTypes.DATE,
    allowNull: true,
  },
  // CONTROL_STATE (config/status.js) of an order on the whole mission; nothing new takes off while it is set.
  controlState: {
    type: DataTypes.STRING,
    allowNull: true,
  },
  controlMessage: {
    type: DataTypes.STRING,
    allowNull: true,
  },
  // The operator's "take off anyway" given when it was loaded: the command's preflight respects it.
  allowLowBattery: {
    type: DataTypes.BOOLEAN,
    allowNull: false,
    defaultValue: false,
  },
};

class Mission extends Model {
  static associate() {
    // associate
  }

  static config(sequelize) {
    return {
      sequelize,
      tableName: Mission_TABLE,
      modelName: 'Mission',
      timestamps: false,
      indexes: [{ name: 'mission_parent', fields: ['parentMissionId'] }],
    };
  }
}

export { Mission_TABLE, MissionSchema, Mission };
