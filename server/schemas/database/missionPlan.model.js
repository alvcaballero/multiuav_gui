import { Model, DataTypes, Sequelize } from 'sequelize';
import { MissionRequest } from './missionRequest.model.js';

const MissionPlan_TABLE = 'MissionPlan';

// HOW it will be done: the task graph. Never edited once saved; a Mission is one flight of it.
const MissionPlanSchema = {
  id: {
    allowNull: false,
    autoIncrement: true,
    primaryKey: true,
    type: DataTypes.INTEGER,
  },
  name: {
    type: DataTypes.STRING,
  },
  // The request it answers. Null for a plan drawn by hand or saved by a chat agent.
  requestId: {
    type: DataTypes.INTEGER,
    allowNull: true,
    references: {
      model: MissionRequest,
      key: 'id',
    },
  },
  missionData: {
    allowNull: false,
    type: DataTypes.JSON,
  },
  source: {
    allowNull: false,
    type: DataTypes.STRING,
    defaultValue: 'manual',
  },
  provenance: {
    type: DataTypes.JSON,
    allowNull: true,
    comment:
      'Who produced it when an LLM did: { chatId, turnId, agent, promptHash } (the ChatUsage row of that request). ' +
      'A Mission reaches it through planId. Null for a plan nobody generated',
  },
  warnings: {
    type: DataTypes.JSON,
    allowNull: true,
    comment: 'What its planner warned about, as it said it (string[]). Null when it said nothing or nobody planned it',
  },
  createdAt: {
    allowNull: false,
    type: DataTypes.DATE,
    defaultValue: Sequelize.NOW,
  },
};

class MissionPlan extends Model {
  static associate() {}
  static config(sequelize) {
    return {
      sequelize,
      tableName: MissionPlan_TABLE,
      modelName: 'MissionPlan',
      timestamps: false,
    };
  }
}

export { MissionPlan_TABLE, MissionPlanSchema, MissionPlan };
