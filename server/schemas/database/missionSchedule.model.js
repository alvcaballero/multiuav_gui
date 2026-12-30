import { Model, DataTypes, Sequelize } from 'sequelize';

const MissionSchedule_TABLE = 'MissionSchedule';

// A takeoff still to happen (models/mission/missionScheduler.js). With `scheduledAt` it belongs to the schedule; without
// it, it is a request's plan waiting for a person's approval.
const MissionScheduleSchema = {
  id: {
    allowNull: false,
    autoIncrement: true,
    primaryKey: true,
    type: DataTypes.INTEGER,
  },
  name: { type: DataTypes.STRING },
  // Null while the first plan of a request is being computed.
  planId: { type: DataTypes.INTEGER, allowNull: true },
  requestId: { type: DataTypes.INTEGER, allowNull: true },
  // SCHEDULE_TRIGGER (config/status.js)
  trigger: { type: DataTypes.STRING, allowNull: false, defaultValue: 'scheduled' },
  scheduledAt: { type: DataTypes.DATE, allowNull: true },
  toleranceS: { type: DataTypes.INTEGER, allowNull: false, defaultValue: 300 },
  autoLaunch: { type: DataTypes.BOOLEAN, allowNull: false, defaultValue: false },
  replan: { type: DataTypes.BOOLEAN, allowNull: false, defaultValue: false },
  // When the replan before `scheduledAt` was started: once per date.
  replannedAt: { type: DataTypes.DATE, allowNull: true },
  // The plan is the one BEFORE a replan that failed: only a person can make it fly.
  replanFailed: { type: DataTypes.BOOLEAN, allowNull: false, defaultValue: false },
  // SCHEDULE_STATUS (config/status.js)
  status: { type: DataTypes.STRING, allowNull: false },
  // Why a person is asked.
  reason: { type: DataTypes.STRING, allowNull: true },
  // Set only when a PERSON confirmed it.
  confirmedAt: { type: DataTypes.DATE, allowNull: true },
  // Until when an approval waits.
  expiresAt: { type: DataTypes.DATE, allowNull: true },
  missionId: { type: DataTypes.INTEGER, allowNull: true },
  // What the last preflight said.
  problems: { type: DataTypes.JSON, allowNull: true },
  errorMessage: { type: DataTypes.STRING, allowNull: true },
  createdAt: { type: DataTypes.DATE, allowNull: false, defaultValue: Sequelize.NOW },
};

class MissionSchedule extends Model {
  static associate() {}
  static config(sequelize) {
    return {
      sequelize,
      tableName: MissionSchedule_TABLE,
      modelName: 'MissionSchedule',
      timestamps: false,
    };
  }
}

export { MissionSchedule_TABLE, MissionScheduleSchema, MissionSchedule };
