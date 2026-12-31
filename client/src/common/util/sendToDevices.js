const sendOne = async (deviceId, type, fetchImpl) => {
  const response = await fetchImpl('/api/commands/send', {
    method: 'POST',
    body: JSON.stringify({ deviceId, type }),
    headers: { 'Content-Type': 'application/json' },
  });
  if (!response.ok) throw new Error((await response.text()) || `HTTP ${response.status}`);
  // A refused command answers 200 with the reason in the body.
  const result = await response.json();
  if (result.state === 'error') throw new Error(result.msg);
};

// Sends one command to every device. All of them are tried; the ones that did not take it are named in the error.
export const sendToDevices = async (devices, type, fetchImpl = fetch) => {
  const list = Object.values(devices);
  const results = await Promise.allSettled(list.map((d) => sendOne(d.id, type, fetchImpl)));
  const failed = results.flatMap((result, index) =>
    result.status === 'rejected' ? [`${list[index].name}: ${result.reason.message}`] : [],
  );
  if (failed.length) throw new Error(`${type} failed. ${failed.join('; ')}`);
};
