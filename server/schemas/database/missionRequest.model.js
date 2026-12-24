import { Model, DataTypes, Sequelize } from 'sequelize';

const MissionRequest_TABLE = 'MissionRequest';

// What was ASKED (inspect these places), before anybody decides how. A planner answers it with a MissionPlan
// (`MissionPlan.requestId`); flying that plan is a Mission. A request that gets no plan ends here: no mission exists.
const MissionRequestSchema = {
  id: {
    allowNull: false,
    autoIncrement: true,
    primaryKey: true,
    type: DataTypes.INTEGER,
  },
  // The id whoever asked gave its request: how a re-send is recognised and, for the external system, how the mission is
  // addressed back to it. Not unique: a re-send after a failure is a new attempt.
  externalId: {
    type: DataTypes.INTEGER,
    allowNull: true,
  },
  // REQUESTED_BY (config/status.js). Null = unknown, a request from before this was kept.
  requestedBy: {
    type: DataTypes.STRING,
    allowNull: true,
  },
  name: {
    type: DataTypes.STRING,
  },
  // Id of the mission type (config/planning/config.yaml), as received: a refused request may name one that does not exist.
  objective: {
    type: DataTypes.STRING,
  },
  locations: {
    type: DataTypes.JSON,
  },
  // The device ↔ base pairs it came with. Null = the saved ones were used.
  assignments: {
    type: DataTypes.JSON,
    allowNull: true,
  },
  // Id of the planner it went to (planners.yaml). Null when none could be chosen.
  planner: {
    type: DataTypes.STRING,
    allowNull: true,
  },
  // The devices offered to the planner, as they were sent (settings, base, battery).
  devices: {
    type: DataTypes.JSON,
    allowNull: true,
  },
  // REQUEST_STATUS (config/status.js)
  status: {
    allowNull: false,
    type: DataTypes.STRING,
    defaultValue: 'planning',
  },
  errorMessage: {
    type: DataTypes.STRING,
    allowNull: true,
  },
  createdAt: {
    allowNull: false,
    type: DataTypes.DATE,
    defaultValue: Sequelize.NOW,
  },
};

class MissionRequest extends Model {
  static associate() {}
  static config(sequelize) {
    return {
      sequelize,
      tableName: MissionRequest_TABLE,
      modelName: 'MissionRequest',
      timestamps: false,
    };
  }
}

export { MissionRequest_TABLE, MissionRequestSchema, MissionRequest };
