import { Model, DataTypes, Sequelize } from 'sequelize';

const MissionDecision_TABLE = 'MissionDecision';

// One row per failed task (models/mission/missionFailure.js): what its `on_failure` asked, what was answered, and the
// relief proposed or launched for it. No foreign keys: it is a record, it never blocks deleting what it names.
const MissionDecisionSchema = {
  id: { allowNull: false, autoIncrement: true, primaryKey: true, type: DataTypes.INTEGER },
  missionId: { allowNull: false, type: DataTypes.INTEGER },
  // Unique: a task raises its failure once.
  taskId: { allowNull: false, type: DataTypes.INTEGER, unique: true },
  deviceId: { allowNull: true, type: DataTypes.INTEGER },
  // ON_FAILURE that applied; null for a relief the operator asked for on its own.
  policy: { allowNull: true, type: DataTypes.STRING },
  reason: { allowNull: true, type: DataTypes.STRING },
  status: { allowNull: false, type: DataTypes.STRING, defaultValue: 'pending' },
  choice: { allowNull: true, type: DataTypes.STRING },
  resolvedBy: { allowNull: true, type: DataTypes.STRING },
  createdAt: { allowNull: false, type: DataTypes.DATE, defaultValue: Sequelize.NOW },
  // Only `ask` expires.
  expiresAt: { allowNull: true, type: DataTypes.DATE },
  resolvedAt: { allowNull: true, type: DataTypes.DATE },
  // The last relief proposal: its stored plan is what a launch is approved for.
  proposal: { allowNull: true, type: DataTypes.JSON },
  reliefMissionId: { allowNull: true, type: DataTypes.INTEGER },
};

class MissionDecision extends Model {
  static associate() {}

  static config(sequelize) {
    return { sequelize, tableName: MissionDecision_TABLE, modelName: 'MissionDecision', timestamps: false };
  }
}

export { MissionDecision_TABLE, MissionDecisionSchema, MissionDecision };
