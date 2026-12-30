import { useCallback, useState } from 'react';
import YAML from 'yaml';

import { missionActions, activeMissionsActions } from '../../store';
import { useCatch } from '../../reactHelper';
import { requestMissionNow, requestScheduledMission } from '../../common/util/missionApi';
import { validateUniqueDevices, transformLocationsForAPI } from '../../common/util/planningService';

// The server answers a refusal as `{ error, code }`: show its message, not the JSON.
const readError = async (response) => {
  try {
    const body = await response.json();
    return body.error ?? JSON.stringify(body);
  } catch {
    return `HTTP ${response.status}`;
  }
};

const postJson = async (url, body) => {
  const response = await fetch(url, {
    method: 'POST',
    headers: { 'Content-Type': 'application/json' },
    body: JSON.stringify(body),
  });
  if (!response.ok) throw new Error(await readError(response));
  return response.json();
};

// What the planner server gets from the page: the device ↔ base pairs on screen (saved or not), with their
// settings. The server adds everything about the devices (profile, requirements) itself.
const assignmentsOf = (missionRequest, markers) =>
  (missionRequest.assignments || []).flatMap((assignment) => {
    if (!assignment.device?.id) return [];
    const base = markers.bases.find((b) => b.id === assignment.baseId);
    if (!base) return [];
    return [
      {
        device: { id: assignment.device.id },
        base: { id: base.id, latitude: base.latitude, longitude: base.longitude },
        settings: assignment.settings ?? {},
      },
    ];
  });

const requestBody = (missionRequest, markers, plannerId) => ({
  id: missionRequest.id,
  name: missionRequest.name,
  objetivo: missionRequest.objetivo.id,
  planner: plannerId || undefined, // '' = automatic: the server picks
  locations: transformLocationsForAPI(missionRequest.loc),
  assignments: assignmentsOf(missionRequest, markers),
});

const describeProblems = (problems) =>
  problems.map((p) => `${p.level === 'error' ? '✖' : '⚠'} ${p.message}`).join('\n');

export const usePlanningActions = ({
  missionRequest,
  markers,
  plannerId,
  setNotification,
  dispatch,
}) => {
  // Planning can take as long as the planner's timeout: the buttons say so while it waits.
  const [busy, setBusy] = useState(false);

  // Checks the page before asking: false when there is nothing to plan, with the reason in the notification.
  const readyToPlan = useCallback(() => {
    const validation = validateUniqueDevices(missionRequest.assignments || []);
    if (!validation.isValid) {
      setNotification(validation.errorMsg);
      return false;
    }
    if (missionRequest.loc.length === 0) {
      setNotification('No elements to inspect');
      return false;
    }
    return true;
  }, [missionRequest, setNotification]);

  // Plans it and shows the plan in the editor. Nothing is created and nothing is sent to a device: sending it
  // is a separate step (the editor's own Load / Command).
  const previewPlan = useCatch(async () => {
    setNotification('');
    if (!readyToPlan()) return;
    setBusy(true);
    try {
      const { planner, plan, problems } = await postJson(
        '/api/missions/preview',
        requestBody(missionRequest, markers, plannerId),
      );
      // A planner's plan may carry no name, and the toolbar offers nothing (Load included) for a nameless one.
      const name = plan.name || missionRequest.name || 'automatic';
      dispatch(missionActions.updateMission({ ...plan, name }));
      // The new plan replaces the editor's: drop any active selection.
      dispatch(activeMissionsActions.selectMission(null));
      const tasks = plan.tasks?.length ?? plan.route?.length ?? 0;
      setNotification(
        [`Planned by ${planner}: ${tasks} task${tasks === 1 ? '' : 's'}. Not sent to any device.`]
          .concat(problems.length ? [describeProblems(problems)] : [])
          .join('\n'),
      );
    } finally {
      setBusy(false);
    }
  });

  // The whole flow: the server plans it and flies it. Confirmed by the operator before this is called.
  const sendRequest = useCatch(async () => {
    setNotification('');
    if (!readyToPlan()) return;
    setBusy(true);
    try {
      await requestMissionNow({
        ...requestBody(missionRequest, markers, plannerId),
        requestedBy: 'operator',
      });
      setNotification(
        'Sent: it takes off when the plan arrives, or waits in Schedules if it needs your confirmation.',
      );
    } finally {
      setBusy(false);
    }
  });

  // A request with a date (`scheduleBody`): it is planned and waits in Schedules. A refusal is thrown to the dialog.
  const scheduleRequest = async (when) => {
    setNotification('');
    await requestScheduledMission({
      ...requestBody(missionRequest, markers, plannerId),
      ...when,
      requestedBy: 'operator', // not the external system, which would be told about this mission
    });
    setNotification('Requested with a date: see it in Schedules.');
  };

  const SavePlanning = useCallback((value) => {
    const blob = new Blob([YAML.stringify(value)], { type: 'text/plain' });
    const url = URL.createObjectURL(blob);
    const link = document.createElement('a');
    link.download = `${value.name}.yaml`;
    link.href = url;
    link.click();
  }, []);

  const setDefaultPlanning = useCatch(async (value) => {
    const response = await fetch('api/planning/setDefault', {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify(value),
    });
    if (!response.ok) throw new Error(await response.text());
    return await response.json();
  });

  return {
    previewPlan,
    sendRequest,
    readyToPlan,
    scheduleRequest,
    busy,
    SavePlanning,
    setDefaultPlanning,
  };
};
