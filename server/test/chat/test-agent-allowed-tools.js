import { describe, it } from 'node:test';
import assert from 'node:assert/strict';
import { agents } from '../../models/chat/agents/index.js';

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
    for (const tool of ['agv_list_destinations', 'agv_nearest_robots', 'agv_go_to_place', 'agv_transport_cart', 'agv_transport', 'agv_deliver', 'agv_cancel_task', 'agv_list_tasks']) {
      assert.ok(agents.agv.allowedTools.includes(tool), `agv lacks ${tool}`);
    }
  });

  it("'agv' offers the manual-control tools of a direct-control session", () => {
    for (const tool of ['agv_take_control', 'agv_move', 'agv_lift_up', 'agv_lift_down', 'agv_stop', 'agv_release_control']) {
      assert.ok(agents.agv.allowedTools.includes(tool), `agv lacks ${tool}`);
    }
  });
});

// Case "direct control by instructions": the prompt must keep the control for the whole session the
// operator opened (not release it after each move) and split moves above the agv_move limits.
describe("'agv' prompt: operator-opened manual session", () => {
  const prompt = agents.agv.systemPrompt;

  it('keeps the control until the operator asks for it back', () => {
    assert.match(prompt, /Operator-opened session/);
    assert.match(prompt, /Do NOT call `agv_release_control` on arrival, after a command/);
    assert.match(prompt, /a command INSIDE the session, not its end/);
    assert.match(prompt, /manual work YOU started/);
  });

  // The position of a place is RMF's: the prompt asks a tool for the distance, it never carries a copy
  // of the coordinates (two sources of truth drift apart).
  it('asks agv_nearest_robots for the nearest robot instead of measuring or listing coordinates', () => {
    assert.match(prompt, /Nearest robot to a place/);
    assert.match(prompt, /`agv_nearest_robots\(\{destination\}\)`/);
    assert.match(prompt, /`nearest_available`/);
    assert.match(prompt, /do not take `bcr_bot_1` just because it is first/);
    assert.doesNotMatch(prompt, /`recogida_\w+` \(-?\d+(\.\d+)?, [−-]\d/, 'the prompt must not list station coordinates');
  });

  it('the line check and the loose boxes use the same tool, with no position of their own', () => {
    assert.match(prompt, /`nearest_available` robot of `agv_nearest_robots\(\{destination\}\)`/);
    assert.match(prompt, /`agv_nearest_robots\(\{destination: "cajas_suelo_almacen"\}\)`/);
    assert.doesNotMatch(prompt, /√|y = −29|x = 23\.9/, 'a position or a distance formula is back in the prompt');
  });

  it('splits moves over the agv_move limits instead of refusing', () => {
    assert.match(prompt, /forward ≤2 m, backward ≤1 m, rotate ±180°/);
    assert.match(prompt, /3 m forward = 2 m \+ 1 m/);
  });

  it('recovers from an expired control and lowers the platform before giving it back', () => {
    assert.match(prompt, /`stale_session`, tell the operator and take control again/);
    assert.match(prompt, /if the platform is up, lower it first/);
  });
});

// The model answered "which pickup point?" without ever calling agv_list_destinations (chat.log
// 2026-11-23): it must look the catalog up before asking, and match compound names as a whole.
describe("'agv' prompt: destination name resolution", () => {
  const prompt = agents.agv.systemPrompt;

  it('lists the destinations BEFORE asking the operator which place they mean', () => {
    assert.match(prompt, /Call `agv_list_destinations` BEFORE asking the operator/);
    assert.match(prompt, /never ask from memory/);
  });

  it('matches the WHOLE name and narrows by pickup / dropoff words', () => {
    assert.match(prompt, /Match the WHOLE name, not each word/);
    assert.match(prompt, /`\*_ensamble_paneles_propulsion`/);
    assert.match(prompt, /"punto de recogida" \/ "pickup"/);
  });
});
