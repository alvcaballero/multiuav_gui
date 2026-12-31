import { test, beforeEach } from 'node:test';
import assert from 'node:assert/strict';
import { filesModel, FILE_STATUS } from '../../models/files.js';

// The DB and the servers are fakes: `answers` says what each connection attempt and download gives.
let files;
let log;
let answers;

const file = (id, url = 'sftp://u:p@uav1:22') => ({
  id,
  name: `${id}.jpg`,
  path: 'm/',
  path2: `/r/${id}`,
  source: { url },
});

filesModel.retryDelaysMs = [1, 1];
filesModel.getFiles = async ({ id }) => files.get(id);
filesModel.editFile = async ({ id, status }) => (files.get(id).status = status);
filesModel.processFiles = async () => {};
filesModel.createClient = () => ({
  connect: async ({ host }) => {
    log.push(`connect ${host}`);
    return answers.connect(host);
  },
  downloadFile: async (remote) => {
    log.push(`get ${remote}`);
    return { status: answers.download(remote), data: 'download failed' };
  },
  deleteFile: async (remote) => log.push(`delete ${remote}`),
  disconnect: async () => log.push('disconnect'),
});

beforeEach(() => {
  log = [];
  answers = { connect: () => true, download: () => true };
});

const run = async (...list) => {
  files = new Map(list.map((f) => [f.id, f]));
  list.forEach((f) => filesModel.queueDownload(f.id));
  await filesModel.downloadFiles();
  return list.map((f) => f.status);
};

test('files of one server share a connection, and are deleted only if asked', async () => {
  const removed = file(2);
  removed.source.delete = true;
  assert.deepEqual(await run(file(1), removed), [FILE_STATUS.DOWNLOAD, FILE_STATUS.DOWNLOAD]);
  assert.deepEqual(log, ['connect uav1', 'get /r/1', 'get /r/2', 'delete /r/2', 'disconnect']);
});

test('a dropped link is retried on a new connection and loses no file', async () => {
  let drops = 1;
  answers.download = () => drops-- <= 0;
  assert.deepEqual(await run(file(1), file(2)), [FILE_STATUS.DOWNLOAD, FILE_STATUS.DOWNLOAD]);
  assert.deepEqual(log, [
    'connect uav1',
    'get /r/1',
    'disconnect',
    'connect uav1',
    'get /r/1',
    'get /r/2',
    'disconnect',
  ]);
});

test('a server that never answers fails its files and the others are still fetched', async () => {
  answers.connect = (host) => host !== 'uav1';
  const statuses = await run(file(1), file(2), file(3, 'sftp://u:p@uav2:22'));
  assert.deepEqual(statuses, [FILE_STATUS.FAIL, FILE_STATUS.FAIL, FILE_STATUS.DOWNLOAD]);
  assert.equal(log.filter((line) => line === 'connect uav1').length, 3);
});

test('a file that keeps failing ends FAIL after three tries', async () => {
  answers.download = (remote) => remote !== '/r/1';
  assert.deepEqual(await run(file(1), file(2)), [FILE_STATUS.FAIL, FILE_STATUS.DOWNLOAD]);
  assert.equal(log.filter((line) => line === 'get /r/1').length, 3);
});

test('a malformed url fails that file only', async () => {
  assert.deepEqual(await run(file(1, 'not a url'), file(2)), [FILE_STATUS.FAIL, FILE_STATUS.DOWNLOAD]);
});

test('a second call while downloading starts no second worker', async () => {
  files = new Map([1, 2].map((id) => [id, file(id)]));
  filesModel.queueDownload(1);
  const first = filesModel.downloadFiles();
  filesModel.queueDownload(2);
  await filesModel.downloadFiles();
  await first;
  assert.equal(log.filter((line) => line.startsWith('connect')).length, 1);
  assert.equal(files.get(2).status, FILE_STATUS.DOWNLOAD);
});
