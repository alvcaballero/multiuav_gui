import { Model, DataTypes } from 'sequelize';

const ElementType_TABLE = 'ElementTypes';

const ElementTypeSchema = {
  id: {
    allowNull: false,
    autoIncrement: true,
    primaryKey: true,
    type: DataTypes.INTEGER,
  },
  key: {
    allowNull: false,
    unique: true,
    type: DataTypes.STRING,
  },
  name: {
    allowNull: false,
    unique: true,
    type: DataTypes.STRING,
  },
  description: {
    type: DataTypes.STRING,
    defaultValue: '',
  },
  icon: {
    type: DataTypes.STRING,
    allowNull: true,
  },
  model3d: {
    type: DataTypes.STRING,
    allowNull: true,
  },
  definitionYaml: {
    type: DataTypes.STRING,
    allowNull: true,
  },
  color: {
    type: DataTypes.STRING,
    allowNull: true,
  },
  isCustom: {
    type: DataTypes.BOOLEAN,
    defaultValue: false,
  },
  attributes: {
    type: DataTypes.JSON,
    allowNull: true,
  },
};

class ElementType extends Model {
  static associate() {
    // associate
  }

  static config(sequelize) {
    return {
      sequelize,
      tableName: ElementType_TABLE,
      modelName: 'ElementType',
      timestamps: false,
    };
  }
}

export { ElementType_TABLE, ElementTypeSchema, ElementType };
