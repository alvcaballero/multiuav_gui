import { User, UserSchema } from './user.model.js';
import { Device, DeviceSchema } from './device.model.js';
import { Mission, MissionSchema } from './mission.model.js';
import { MissionTask, MissionTaskSchema } from './missionTask.model.js';
import { File, FileSchema } from './file.model.js';
import { Event, EventSchema } from './event.model.js';
import { Geofence, GeofenceSchema } from './geofence.model.js';
import { Chat, ChatSchema } from './chat.model.js';
import { ChatMessage, ChatMessageSchema } from './chatMessage.model.js';
import { ChatUsage, ChatUsageSchema } from './chatUsage.model.js';
import { ChatToolApproval, ChatToolApprovalSchema } from './chatToolApproval.model.js';
import { ChatToolRun, ChatToolRunSchema } from './chatToolRun.model.js';
import { ChatInputAudit, ChatInputAuditSchema } from './chatInputAudit.model.js';
import { MissionRequest, MissionRequestSchema } from './missionRequest.model.js';
import { MissionPlan, MissionPlanSchema } from './missionPlan.model.js';
import { PositionHistory, PositionHistorySchema } from './positionHistory.model.js';
import { ElementType, ElementTypeSchema } from './elementType.model.js';
import { ElementGroup, ElementGroupSchema } from './elementGroup.model.js';
import { ElementItem, ElementItemSchema } from './elementItem.model.js';
import { Base, BaseSchema } from './base.model.js';
import { Assignment, AssignmentSchema } from './assignment.model.js';

export function setupModels(sequelize) {
  User.init(UserSchema, User.config(sequelize));
  Device.init(DeviceSchema, Device.config(sequelize));
  MissionRequest.init(MissionRequestSchema, MissionRequest.config(sequelize));
  MissionPlan.init(MissionPlanSchema, MissionPlan.config(sequelize));
  Mission.init(MissionSchema, Mission.config(sequelize));
  MissionTask.init(MissionTaskSchema, MissionTask.config(sequelize));
  File.init(FileSchema, File.config(sequelize));
  Event.init(EventSchema, Event.config(sequelize));
  Geofence.init(GeofenceSchema, Geofence.config(sequelize));
  Chat.init(ChatSchema, Chat.config(sequelize));
  ChatMessage.init(ChatMessageSchema, ChatMessage.config(sequelize));
  ChatUsage.init(ChatUsageSchema, ChatUsage.config(sequelize));
  ChatToolApproval.init(ChatToolApprovalSchema, ChatToolApproval.config(sequelize));
  ChatToolRun.init(ChatToolRunSchema, ChatToolRun.config(sequelize));
  ChatInputAudit.init(ChatInputAuditSchema, ChatInputAudit.config(sequelize));
  PositionHistory.init(PositionHistorySchema, PositionHistory.config(sequelize));
  ElementType.init(ElementTypeSchema, ElementType.config(sequelize));
  ElementGroup.init(ElementGroupSchema, ElementGroup.config(sequelize));
  ElementItem.init(ElementItemSchema, ElementItem.config(sequelize));
  Base.init(BaseSchema, Base.config(sequelize));
  Assignment.init(AssignmentSchema, Assignment.config(sequelize));

  // Associations
  MissionPlan.belongsTo(MissionRequest, { foreignKey: 'requestId', as: 'request' });
  MissionRequest.hasMany(MissionPlan, { foreignKey: 'requestId', as: 'plans' });
  Mission.belongsTo(MissionPlan, { foreignKey: 'planId', as: 'plan' });
  MissionPlan.hasMany(Mission, { foreignKey: 'planId', as: 'missions' });
  PositionHistory.belongsTo(Device, { foreignKey: 'deviceId' });
  ElementGroup.belongsTo(ElementType, { foreignKey: 'typeId', as: 'type' });
  ElementItem.belongsTo(ElementGroup, { foreignKey: 'groupId', as: 'group' });
  ElementGroup.hasMany(ElementItem, { foreignKey: 'groupId', as: 'items' });
  Base.belongsTo(ElementType, { foreignKey: 'typeId', as: 'type' });
  Assignment.belongsTo(Base, { foreignKey: 'baseId', as: 'base' });
  Assignment.belongsTo(Device, { foreignKey: 'deviceId', as: 'device' });
}
