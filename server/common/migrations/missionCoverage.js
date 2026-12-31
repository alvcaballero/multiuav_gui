import { DataTypes } from 'sequelize';

// Columns of the relief link and of the waypoint times. Must run BEFORE sequelize.sync(): sync() adds the index of
// Mission.parentMissionId to an existing table, and fails without the column. Idempotent.
const COLUMNS = [
  [
    'Mission',
    'parentMissionId',
    { type: DataTypes.INTEGER, allowNull: true, references: { model: 'Mission', key: 'id' } },
  ],
  ['Mission', 'relation', { type: DataTypes.STRING, allowNull: true }],
  ['MissionTask', 'wpReachedAt', { type: DataTypes.JSON, allowNull: true }],
];

export async function migrateMissionCoverage(sequelize, logger) {
  const qi = sequelize.getQueryInterface();
  const tables = (await qi.showAllTables()).map((t) => (typeof t === 'string' ? t : t.tableName));
  for (const [table, column, definition] of COLUMNS) {
    if (!tables.includes(table) || (await qi.describeTable(table))[column]) continue;
    await qi.addColumn(table, column, definition);
    logger.info(`Added column ${table}.${column}`);
  }
}
