//https://stately.ai/docs/editor-states-and-transitions
// https://dev.to/davidkpiano/you-don-t-need-a-library-for-state-machines-k7h
import { createMachine, fromPromise, assign } from 'xstate';
import { commandsController } from '../../controllers/commands.js';
import { addTime, sleep } from '../../common/utils.js';
import { missionSMModel } from './missionSM.js';
import { missionController } from '../../controllers/mission.js';
import { missionLogger as logger } from '../../common/logger.js';
import { TASK_STATUS, TAKEOFF_WAIT } from '../../config/status.js';
import { eventBus, EVENTS } from '../../common/eventBus.js';
import { FILE_DOWNLOAD_TIMEOUT_MS } from '../../config/config.js';
import { normalizeMission, missionForTask } from './taskGraph.js';
import { CommandType } from '../../config/commandTypes.js';

const LoadMissionSM = async (context) => {
  logger.info('service load mission');
  const plan = await missionController.getPlanOfMission(context.missionId);
  if (!plan) throw new Error(`mission ${context.missionId} has no plan`);
  const task = await missionController.getTask(context.taskId);
  // Only this task goes to the device: ordering between tasks is the GCS's job.
  const taskMission = missionForTask(normalizeMission(plan.missionData), task.taskKey);
  if (!taskMission) throw new Error(`task ${task.taskKey} not found in mission ${context.missionId} plan`);
  logger.debug(`LoadMissionSM task mission: ${JSON.stringify(taskMission)}`);
  // An operator's `allowLowBattery` override (from launchNow / confirm) covers ONLY root tasks of that mission;
  // dependent tasks fly later and are always checked against the battery at dispatch time.
  const mission = await missionController.getMissionById(context.missionId);
  const isRoot = !Array.isArray(task.dependsOn) || task.dependsOn.length === 0;
  const allowLowBattery = Boolean(mission?.allowLowBattery && isRoot);
  let response = await commandsController.sendCommandDevice(
    {
      deviceId: context.uavId,
      type: CommandType.LOAD_MISSION,
      attributes: taskMission,
    },
    { allowLowBattery }
  );

  logger.debug(`LoadMissionSM response: ${JSON.stringify(response)}`);
  if (response.state == 'success') {
    logger.info('LoadMissionSM success');
    await missionController.editTask({ id: context.taskId, status: TASK_STATUS.LOADED });
    return response; // Resolve with the response
  } else {
    throw new Error(response.msg || 'Problem send Mission');
  }
};

const CommandMissionSM = async (context) => {
  logger.info('service command mission');
  sleep(2000);
  // Paused or aborted while it was being loaded: it must not take off. The actor is gone, nothing else to do.
  if (await missionController.holdLaunch(context.taskId)) return { state: 'held' };
  let response = await commandsController.sendCommandDevice({
    deviceId: context.uavId,
    type: CommandType.COMMAND_MISSION,
  });

  logger.debug(`CommandMissionSM response: ${JSON.stringify(response)}`);
  if (response.state == 'success') {
    logger.info('CommandMissionSM success');
    // The launch creates the task in INIT; promote it to COMMANDED so
    // missionWpTracking.checkProgress starts tracking waypoint progress.
    await missionController.editTask({ id: context.taskId, status: TASK_STATUS.COMMANDED });
    return response; // Resolve with the response
  } else {
    throw new Error(response.msg || 'the device refused the command');
  }
};

const CommandDownload = async (context) => {
  logger.info('service download files from Autopilot');
  await missionController.finishTask(context.taskId);
  let mymission = await missionController.getMissionById(context.missionId);

  logger.debug(`CommandDownload mission: ${JSON.stringify(mymission)}`);
  // The download service expects UTC 0 timestamps. `Date.toISOString()` emits
  // UTC ISO 8601 with the trailing `Z` straight from the epoch — do NOT run it
  // through GetLocalTime, which corrupts the epoch to fake a local-as-UTC time.
  let myInitTime = new Date(mymission['initTime']).toISOString();
  let myFinishTime = addTime(new Date(), 10).toISOString();
  logger.debug(`CommandDownload time range: ${myInitTime} --- ${myFinishTime}`);
  let response = await commandsController.sendCommandDevice({
    deviceId: context.uavId,
    type: 'CameraFileDownload',
    attributes: {
      startDate: myInitTime,
      endDate: myFinishTime,
    },
  });
  logger.debug(`CommandDownload response: ${JSON.stringify(response)}`);
  // `goal_sent`: a ROS 2 action, accepted; how it ends arrives later (`downloadFilesGCS` / `downloadFailed`).
  if (response.state !== 'success' && response.state !== 'goal_sent') {
    throw new Error(response.msg ?? 'the device refused the download');
  }
  logger.info(`CommandDownload ${response.state}`);
  return response;
};

const DownloadFailedSM = async ({ taskId, failure }) => {
  await missionController.reportDownloadFailed(taskId, failure);
  await missionController.endTask(taskId);
};

// A task that is not its device's last open one: close it without downloading, the
// device's last task downloads the whole mission time window at once.
const FinishWithoutDownloadSM = async (context) => {
  await missionController.finishTask(context.taskId);
  await missionController.endTask(context.taskId);
};

// A task whose load/command failed never flew: ERROR, so the dispatcher skips its
// dependents instead of leaving it in INIT (where it would be re-dispatched).
// Exception: a task with a battery wait whose takeoff was refused (e.g. arming) goes back to the operator, who is
// there for exactly this; it never retries on its own.
const MarkTaskFailedSM = async (context) => {
  const task = await missionController.getTask(context.taskId);
  if (task?.minBattery != null && context.failure?.startsWith('command:')) {
    await missionController.editTask({
      id: context.taskId,
      status: TASK_STATUS.INIT,
      waitState: TAKEOFF_WAIT.READY,
      takeoffAt: null,
      autoTakeoff: false,
      errorMessage: `Takeoff refused: ${context.failure.slice('command: '.length)}`,
    });
    // Deleted now, not through END: its delayed delete would take the actor of a new "Continue" with it.
    missionSMModel.DeleteActor(context.taskId);
    eventBus.emitSafe(EVENTS.TASK_DEVICE_RELEASED, { deviceId: task.deviceId, taskId: context.taskId });
    return;
  }
  await missionController.editTask({
    id: context.taskId,
    status: TASK_STATUS.ERROR,
    errorMessage: `The task could not be run on the device: ${context.failure ?? 'unknown error'}`,
  });
};

// The vehicle ended the mission itself before its last waypoint (a stop, a preempt, a failed takeoff):
// it will not fly the rest, so the task closes here. A stop asked from outside is CANCELLED, anything
// else ERROR, so the dispatcher skips its dependents either way.
const MarkTaskStoppedSM = async (context) => {
  await missionController.editTask({
    id: context.taskId,
    status: context.stop.cancelled ? TASK_STATUS.CANCELLED : TASK_STATUS.ERROR,
    errorMessage: context.stop.message,
    endTime: new Date(),
  });
};

const DownloadGCS = async (context) => {
  logger.info(`Download files from UAV id ${context.uavId}`);
  await missionController.updateTaskFiles(context.taskId);
  return { state: 'success' };
};

const LoadMissionSMPromise = (context) =>
  new Promise((resolve, reject) => {
    LoadMissionSM(context)
      .then((response) => resolve(response))
      .catch((error) => reject(error));
  });

const CommandMissionSMPromise = (context) =>
  new Promise((resolve, reject) => {
    CommandMissionSM(context)
      .then((response) => resolve(response))
      .catch((error) => reject(error));
  });
const CommandDownloadPromise = (context) =>
  new Promise((resolve, reject) => {
    CommandDownload(context)
      .then((response) => resolve(response))
      .catch((error) => reject(error));
  });

const DownloadGCSPromise = (context) =>
  new Promise((resolve, reject) => {
    DownloadGCS(context)
      .then((response) => resolve(response))
      .catch((error) => reject(error));
  });

// https://stately.ai/docs/invoke
export const deviceSM = createMachine(
  {
    id: 'GCS-UAV',
    context: { uavId: 1, missionId: 1, taskId: 1, failure: null, stop: null },
    initial: 'Initial state',
    states: {
      'Initial state': {
        on: {
          ChangeId: {
            target: 'LoadMission',
            actions: assign(({ event }) => event.value),
          },
          AttachRunning: {
            target: 'RunningMission',
            actions: assign(({ event }) => event.value),
          },
          loadMission: { target: 'LoadMission' },
        },
      },
      LoadMission: {
        invoke: {
          src: fromPromise(({ input }) => LoadMissionSMPromise(input)),
          input: ({ context: { uavId, missionId, taskId } }) => ({ uavId, missionId, taskId }),
          onDone: [{ target: 'Commadmission' }],
          onError: [
            { target: 'resetUAV', actions: assign({ failure: ({ event }) => `load: ${event.error?.message}` }) },
          ],
        },
        on: {
          commandMission: { target: 'Commadmission' },
          'response fail': { target: 'resetUAV' },
        },
      },
      Commadmission: {
        invoke: {
          src: fromPromise(({ input }) => CommandMissionSMPromise(input)),
          input: ({ context: { uavId, missionId, taskId } }) => ({ uavId, missionId, taskId }),
          onDone: [{ target: 'RunningMission' }],
          onError: [
            { target: 'resetUAV', actions: assign({ failure: ({ event }) => `command: ${event.error?.message}` }) },
          ],
        },
        on: {
          'response ok': { target: 'RunningMission' },
          'response fail': { target: 'resetUAV' },
        },
      },
      resetUAV: {
        invoke: {
          src: fromPromise(({ input }) => MarkTaskFailedSM(input)),
          input: ({ context: { taskId, failure } }) => ({ taskId, failure }),
        },
        on: {
          'confirm reset': { target: 'UAVready' },
        },
        after: {
          10000: { target: 'END' },
        },
      },
      RunningMission: {
        on: {
          downloadFilesUAV: { target: 'DecideDownload' },
          cancelMission: { target: 'return2home' },
          stopMission: { target: 'stopMission' },
          deviceStopped: { target: 'DeviceStopped', actions: assign({ stop: ({ event }) => event.value }) },
          contain: { target: 'Containing', actions: assign({ stop: ({ event }) => event.value }) },
        },
      },
      // Given up on (battery, link) while in the air: the task closes now, the device stays busy until it is down.
      Containing: {
        invoke: {
          src: fromPromise(({ input }) => MarkTaskStoppedSM(input)),
          input: ({ context: { taskId, stop } }) => ({ taskId, stop }),
          onDone: [{ target: 'Contained' }],
          onError: [{ target: 'Contained' }],
        },
      },
      Contained: {
        on: {
          released: { target: 'END' },
        },
      },
      // No download: the files of a mission cut short are picked up by the device's next task, or by hand.
      DeviceStopped: {
        invoke: {
          src: fromPromise(({ input }) => MarkTaskStoppedSM(input)),
          input: ({ context: { taskId, stop } }) => ({ taskId, stop }),
          onDone: [{ target: 'END' }],
          onError: [{ target: 'END' }],
        },
      },
      UAVready: {
        on: {
          timer: { target: 'LoadMission' },
        },
      },
      UAVDownloadFiles: {
        invoke: {
          src: fromPromise(({ input }) => CommandDownloadPromise(input)),
          input: ({ context: { uavId, missionId, taskId } }) => ({ uavId, missionId, taskId }),
          onError: { target: 'DownloadFailed', actions: assign({ failure: ({ event }) => event.error?.message }) },
        },
        on: {
          downloadFilesGCS: { target: 'DownloadFilesGCS' },
          downloadFailed: { target: 'DownloadFailed', actions: assign({ failure: ({ event }) => event.message }) },
        },
        // The device holds nothing else while it downloads: one that never answers must not hold it forever.
        after: {
          [FILE_DOWNLOAD_TIMEOUT_MS]: {
            target: 'DownloadFailed',
            actions: assign({ failure: `no answer in ${FILE_DOWNLOAD_TIMEOUT_MS / 1000} s` }),
          },
        },
      },
      // The task flew: it ends well, without its files, and the operator is told.
      DownloadFailed: {
        invoke: {
          src: fromPromise(({ input }) => DownloadFailedSM(input)),
          input: ({ context: { taskId, failure } }) => ({ taskId, failure }),
          onDone: [{ target: 'END' }],
          onError: [{ target: 'END' }],
        },
      },
      // Decided when the task finishes, not when it was dispatched: if a later task of
      // this device got skipped meanwhile, this one is now the last and must download.
      DecideDownload: {
        invoke: {
          src: fromPromise(({ input }) => missionController.shouldDownloadFiles(input.taskId)),
          input: ({ context: { taskId } }) => ({ taskId }),
          onDone: [{ guard: ({ event }) => event.output, target: 'UAVDownloadFiles' }, { target: 'FinishWithoutDownload' }],
          onError: [{ target: 'UAVDownloadFiles' }],
        },
      },
      FinishWithoutDownload: {
        invoke: {
          src: fromPromise(({ input }) => FinishWithoutDownloadSM(input)),
          input: ({ context: { taskId } }) => ({ taskId }),
          onDone: [{ target: 'END' }],
          onError: [{ target: 'END' }],
        },
      },
      // Aborted: the device stays busy until it is down. A cut route downloads nothing, like DeviceStopped.
      return2home: {
        on: {
          landing: { target: 'DeviceStopped', actions: assign({ stop: ({ event }) => event.value }) },
          abortFailed: { target: 'RunningMission' },
        },
      },
      stopMission: {
        on: {
          'resume mission response ok': { target: 'RunningMission' },
          'Event 2': { target: 'return2home' },
        },
      },
      DownloadFilesGCS: {
        invoke: {
          src: fromPromise(({ input }) => DownloadGCSPromise(input)),
          input: ({ context: { uavId, missionId, taskId } }) => ({ uavId, missionId, taskId }),
          onDone: [{ target: 'END' }],
        },
        after: {
          60000: { target: 'END' },
        },
        on: {
          FinishMission: { target: 'END' },
        },
      },
      END: {
        after: {
          6000: {
            actions: ({ context }) => {
              missionSMModel.DeleteActor(context.taskId);
            },
          },
        },
      },
    },
  },
  {
    actions: {
      updateUAV: assign(({ event }) => {
        logger.debug(`action updateUAV: ${JSON.stringify(event)}`);
        return {
          uavId: event.value.uavId,
          missionId: event.value.missionId,
        };
      }),
      DeleteSM: ({ context }, _params) => {
        logger.info(`delete state machine for task ${context.taskId}`);
        missionSMModel.DeleteActor(context.taskId);
      },
    },
    actors: {},
    guards: {},
    delays: {
      TIMEOUT: 1000,
    },
  }
);
