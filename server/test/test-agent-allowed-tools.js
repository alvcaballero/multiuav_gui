import { describe, it } from 'node:test';
import assert from 'node:assert/strict';
import { agents } from '../models/chat/agents/index.js';

// Every key of `agents` is selectable: POST /api/chat/chats {agentProfile} accepts any of them, not
// only the ones the UI offers. A profile without `allowedTools` (or with a misspelled key, or `null`)
// gets EVERY tool the MCP server registers, so the omission fails open and in silence.
//
// This filter decides what is OFFERED to the model, it is not a security boundary: the denial of
// direct motion lives in mcp_server and in the supervisor. This test only keeps the profiles from
// advertising it.

// Direct AGV motion and raw ROS: the AGV is moved through the RMF tools (agv_*), which the
// supervisor validates, never by goals/publications sent straight to Nav2.
const FORBIDDEN_FOR_AGV = [
  'move_to_world_pose_agv',
  'move_relative_robot_frame',
  'cancel_agv_action',
  'send_stop_agv',
  'pickup_object_agv',
  'drop_object_agv',
  'pub_ros_topic',
  'ros_service_call',
];

describe('agent profiles declare their tools', () => {
  for (const [key, agent] of Object.entries(agents)) {
    it(`'${key}' has an explicit allowedTools list`, () => {
      assert.ok(Array.isArray(agent.allowedTools), `'${key}' has no allowedTools list (null = every tool)`);
      assert.ok(agent.allowedTools.every((tool) => typeof tool === 'string' && tool.length > 0));
      assert.equal(new Set(agent.allowedTools).size, agent.allowedTools.length, `'${key}' repeats a tool`);
    });
  }

  for (const key of ['agv', 'other']) {
    it(`'${key}' offers no direct AGV motion nor raw ROS`, () => {
      const offered = FORBIDDEN_FOR_AGV.filter((tool) => agents[key].allowedTools?.includes(tool));
      assert.deepEqual(offered, []);
    });
  }

  it("'agv' offers the RMF tools", () => {
    for (const tool of ['agv_list_destinations', 'agv_go_to_place', 'agv_transport_cart', 'agv_transport', 'agv_deliver', 'agv_cancel_task', 'agv_list_tasks']) {
      assert.ok(agents.agv.allowedTools.includes(tool), `agv lacks ${tool}`);
    }
  });
});
