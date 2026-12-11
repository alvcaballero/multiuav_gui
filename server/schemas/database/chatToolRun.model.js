import { Model, DataTypes, Sequelize } from 'sequelize';

const ChatToolRun_TABLE = 'ChatToolRun';

/**
 * One row per tool call the legacy orchestrator DISPATCHED (what the model asked for, how long it
 * took and how it ended). `ChatUsage` is per LLM request; this is per tool, same `turnId`, so a slow
 * turn can be told apart: the provider or the tool.
 *
 * `status`: `ok` · `error` (the tool or the link failed) · `denied` (the approval gate refused it, it
 * never ran) · `cancelled` (Stop or the turn deadline).
 */
const ChatToolRunSchema = {
  id: {
    allowNull: false,
    autoIncrement: true,
    primaryKey: true,
    type: DataTypes.INTEGER,
  },
  chatId: { allowNull: false, type: DataTypes.STRING },
  turnId: { allowNull: true, type: DataTypes.STRING },
  callId: { allowNull: true, type: DataTypes.STRING },
  toolName: { allowNull: false, type: DataTypes.STRING },
  status: { allowNull: false, type: DataTypes.STRING },
  durationMs: { allowNull: true, type: DataTypes.INTEGER },
  errorType: {
    allowNull: true,
    type: DataTypes.STRING,
    comment: "'connection' | 'timeout' | 'tool' | 'denied' | 'cancelled' — what kind of failure, for counting them",
  },
  errorMessage: { allowNull: true, type: DataTypes.TEXT },
  timestamp: {
    allowNull: false,
    type: DataTypes.DATE,
    defaultValue: Sequelize.NOW,
  },
};

class ChatToolRun extends Model {
  static associate() {}

  static config(sequelize) {
    return {
      sequelize,
      tableName: ChatToolRun_TABLE,
      modelName: 'ChatToolRun',
      timestamps: false,
      indexes: [{ fields: ['chatId'] }, { fields: ['chatId', 'turnId'] }, { fields: ['toolName'] }],
    };
  }
}

export { ChatToolRun_TABLE, ChatToolRunSchema, ChatToolRun };
