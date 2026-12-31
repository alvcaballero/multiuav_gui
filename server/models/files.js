import * as fs from 'fs';
import { missionFolderStamp } from '../common/utils.js';
import { resolveInside } from '../common/paths.js';
import { SFTPClient } from '../common/SFTPClient.js';
import { FTPClient } from '../common/FTPClient.js';
import { devicesController } from '../controllers/devices.js';
import { missionDataPath } from '../config/config.js';
import { getMetadata, ProcessThermalImage } from './ProcessFile.js';
import { missionController } from '../controllers/mission.js';
import sequelize from '../common/sequelize.js';
import { missionLogger as logger } from '../common/logger.js';

/* files:
/    id
/    taskId
/    missionId
/    deviceId
/    name
/    source : {url, type}
/    path : path in server /mission_id/uav_name/
/    path2 : path in the drone or gcs 
/    status: FILE_STATUS
/    date:
/    attributes: metadata of the file 
*/

export const FILE_STATUS = Object.freeze({
  NO_DOWNLOAD: 0,
  DOWNLOAD: 1,
  PROCESS: 2, // For  thermal images, the processed image is created and metadata read. For other files, this state is skipped.
  FAIL: 3, // Download failed (connection, missing file, etc.) or metadata read failed on a real image. Aligns with TASK_STATUS.ERROR / MISSION_STATUS.ERROR.
  ERROR: 4, // Error Processing the file or reading metadata. Aligns with TASK_STATUS.ERROR / MISSION_STATUS.ERROR.
  // Whole pipeline finished for this file: downloaded, processed and metadata read
  // successfully. Aligns with TASK_STATUS.COMPLETED / MISSION_STATUS.COMPLETED.
  COMPLETED: 5,
  // Downloaded fine but metadata could not (or need not) be read — e.g. a video,
  // which sharp can't parse. NOT an error: the file is intact. Appended at the end
  // so existing numeric statuses already persisted in the DB keep their meaning.
  DOWNLOAD_NO_METADATA: 6,
});

// File-name classification. Every check is CASE-INSENSITIVE: camera vendors emit
// mixed cases (DJI → `.JPG`/`.MP4`/`THRM`, others may differ), so a case-sensitive
// match would silently miss files. Extensions we attempt to read image metadata
// from (sharp + exif); anything else (videos, rosbags, lidar, ...) is downloaded
// but skipped for metadata reading.
const METADATA_IMAGE_EXTS = ['.jpg', '.jpeg', '.png', '.tif', '.tiff', '.webp'];

const extOf = (name) => {
  if (!name) return '';
  const dot = name.lastIndexOf('.');
  return dot === -1 ? '' : name.slice(dot).toLowerCase();
};
const isImageFile = (name) => METADATA_IMAGE_EXTS.includes(extOf(name));
// Thermal images need the extra ProcessThermalImage pass. DJI tags them with a
// `THRM` marker in the name; `.tif/.tiff` are treated as thermal too. Matched
// case-insensitively so `.TIFF` / `thrm` variants are not missed.
const isThermalFile = (name) => {
  const lower = (name ?? '').toLowerCase();
  return lower.includes('thrm') || lower.endsWith('.tif') || lower.endsWith('.tiff');
};

const downloadQueue = []; // manage files to download
const processQueue = []; // manage files to process
let downloading = false;

export class filesModel {
  static retryDelaysMs = [5000, 15000]; // waits before the 2nd and 3rd try of a download

  static async getFiles({ id, deviceId, missionId, taskId }) {
    if (deviceId) {
      return await sequelize.models.File.findAll({ where: { deviceId: deviceId } });
    }
    if (missionId) {
      return await sequelize.models.File.findAll({ where: { missionId: missionId } });
    }
    if (taskId) {
      return await sequelize.models.File.findAll({ where: { taskId: taskId } });
    }
    if (id) {
      return sequelize.models.File.findOne({ where: { id: id } });
    }
    return await sequelize.models.File.findAll();
  }

  static async addFile({
    name,
    taskId,
    missionId,
    deviceId,
    status = FILE_STATUS.NO_DOWNLOAD,
    type,
    path,
    path2,
    source,
    date = new Date(),
    attributes = {},
  }) {
    const newFile = {
      name,
      taskId,
      missionId,
      deviceId,
      status,
      type,
      path,
      path2,
      source,
      date,
      attributes,
    };
    try {
      const myfile = await sequelize.models.File.create(newFile);
      return myfile;
    } catch (error) {
      logger.error(
        `addFile FK constraint failed missionId=${missionId} taskId=${taskId} deviceId=${deviceId}: ${error.message}`
      );
      return null;
    }
  }

  static async editFile({ id, status, attributes, errorMessage }) {
    let file = await sequelize.models.File.findOne({ where: { id: id } });
    if (!file) {
      return null;
    }
    if (status) file.status = status;
    if (attributes) file.attributes = attributes;
    if (errorMessage != null) file.errorMessage = errorMessage;
    await file.save();
    // Close the route once every file for it has reached a TERMINAL state. A file
    // never advances on its own from any of these, so leaving one out would keep the
    // route open forever whenever that outcome occurs:
    //   OK / DOWNLOAD_NO_METADATA → success (metadata read, or none to read)
    //   FAIL (download failed) / ERROR (metadata read failed on a real image) → failure
    const isTerminal = (s) =>
      s == FILE_STATUS.COMPLETED ||
      s == FILE_STATUS.DOWNLOAD_NO_METADATA ||
      s == FILE_STATUS.FAIL ||
      s == FILE_STATUS.ERROR;
    const isFailure = (s) => s == FILE_STATUS.FAIL || s == FILE_STATUS.ERROR;
    if (isTerminal(status)) {
      let myfiles = await this.getFiles({ taskId: file.taskId });
      let allFilesDone = myfiles.every((f) => isTerminal(f.status));
      if (allFilesDone) {
        // Surface any per-file failures on the route so the reason isn't buried in
        // the File rows only. DOWNLOAD_NO_METADATA is NOT a failure — a video with no
        // metadata is a successful download. The route still ends (endTask) — a
        // partial download is a finished-with-errors mission, not a stuck one.
        const failed = myfiles.filter((f) => isFailure(f.status));
        if (failed.length > 0) {
          const errorMessage = `${failed.length}/${myfiles.length} file(s) were not downloaded or processed correctly`;
          logger.warn(`route ${file.taskId} finished with file errors — ${errorMessage}`);
          await missionController.editTask({ id: file.taskId, errorMessage });
        }
        await missionController.endTask(file.taskId);
      }
    }
    return file;
  }

  /*
  / read all files in the gcs in folder GCS_MEDIA , and return a list of files
  */

  static readGCSFiles() {
    let response = [];
    let firstFiles = fs.readdirSync(missionDataPath, { withFileTypes: true });
    let missionFolder = firstFiles.filter((myroute) => myroute.isDirectory());
    for (let mymission of missionFolder) {
      var stats = fs.statSync(missionDataPath + mymission.name + '/');
      logger.debug(`last time create in seconds: ${stats.mtime}`);
      let secondFiles = fs.readdirSync(missionDataPath + mymission.name + '/', { withFileTypes: true });
      let uavfolder = secondFiles.filter((myroute) => myroute.isDirectory());
      for (let myuav of uavfolder) {
        let thirdFiles = fs.readdirSync(missionDataPath + mymission.name + '/' + myuav.name + '/', {
          withFileTypes: true,
        });
        let uavfiles = thirdFiles.filter((myroute) => myroute.isFile());
        for (let myfile of uavfiles) {
          response.push(mymission.name + '/' + myuav.name + '/' + myfile.name);
        }
      }
    }
    return response;
  }

  /*
  / donwload a file from gcs, if the file exist return the path, if not return null
  */

  static checkFileRoute(path) {
    const dir = resolveInside(missionDataPath, path.replaceAll('-', '/'));
    if (dir === null || !fs.existsSync(dir)) {
      logger.warn(`file path does not exist: ${path}`);
      return null;
    }
    return dir;
  }

  /* 
  / Manage params to connect to the drone, and return the params to connect to the drone
  */

  static paramsConnection({ mydevice }) {
    logger.debug(`paramsConnection device: ${JSON.stringify(mydevice)}`);
    let myurl = '';
    myurl = mydevice.url;
    const parsedURL = new URL(myurl);
    let port = parsedURL.port || 21;
    const { hostname, username, password, protocol } = parsedURL;
    logger.debug(`host: ${hostname}:${port}, user: ${username}, protocol: ${protocol}`);
    return { host: hostname, port, username, password, protocol };
  }

  // filter file '^mission_'
  // filter file '.jpg$'

  static async mylistFiles(client, path, lastFolder = false, filterFolder = '', filterFile = '') {
    logger.debug(`list files ${path} lastFolder=${lastFolder} filterFolder=${filterFolder} filterFile=${filterFile}`);
    let listFolder = [];
    let myfiles = [];
    let myfolders = await client.listFiles(path, filterFolder, 'd', true);
    if (lastFolder == true) {
      if (myfolders.length > 0) {
        listFolder.push(myfolders[0]);
      }
    } else {
      listFolder = myfolders;
      myfiles = await client.listFiles(path, filterFile, '-', true);
    }
    let listFiles = myfiles.map((file) => `${path}${file}`);
    for (const myfolder of listFolder) {
      let Filesfolder = await this.mylistFiles(client, `${path}${myfolder}/`, false, '', filterFile);
      listFiles = listFiles.concat(Filesfolder);
    }
    return listFiles;
  }

  /* 
  / Show list of files in the drone, from folder uav_media,
  */

  static async showFiles({ uavId, missionId, initTime }) {
    logger.info(`show files api call ${uavId} ${missionId} ${initTime}`);
    const configs = await devicesController.getFilesConfig(uavId);
    if (configs.length === 0) {
      return [];
    }

    let listFiles = [];
    for (const myconfig of configs) {
      logger.debug(`myconfig: ${JSON.stringify(myconfig)}`);
      let params = this.paramsConnection({ mydevice: myconfig });
      const client = params.protocol == 'ftp:' ? new FTPClient() : new SFTPClient();
      let status = await client.connect(params);
      if (!status) {
        logger.warn('cant connect to device');
        continue;
      }
      logger.debug(`config files ${myconfig.path} ${myconfig.type}`);
      const sourceFiles = await this.mylistFiles(client, myconfig.path, myconfig.type == 'lastFolder');
      await client.disconnect();
      listFiles = listFiles.concat(sourceFiles);
    }

    return listFiles;
  }

  /*
   / Update files in the drone, from folder uav_media, and download to the server (GCS)
   / if the file is a thermal image, process the image and return the metadata
   / return a list of files, and a list of metadata 
   */
  static async updateFiles(uavId, missionId, taskId, initTime) {
    logger.info(`update files api call uavId=${uavId} taskId=${taskId} missionId=${missionId}`);

    const mydevice = await devicesController.getAccess(uavId);
    const configs = await devicesController.getFilesConfig(uavId);
    if (configs.length === 0) {
      return [];
    }

    let queued = false;
    // Accumulate the reason each config produced no files so, if the WHOLE
    // download yields nothing, we can persist a descriptive errorMessage on the
    // route. Note: SFTPClient.listFiles swallows list errors and returns [], so
    // "remote folder missing / SFTP list failed" and "folder present but empty"
    // are indistinguishable here — both surface as an empty listing.
    const downloadIssues = [];
    for (const myconfig of configs) {
      logger.debug(`config files ${myconfig.path} ${myconfig.type}`);
      let params = this.paramsConnection({ mydevice: myconfig });
      const client = params.protocol == 'ftp:' ? new FTPClient() : new SFTPClient();

      let status = await client.connect(params);
      if (!status) {
        logger.warn('cant connect to device');
        downloadIssues.push(`could not connect to ${params.host ?? 'device'} (${myconfig.path})`);
        continue;
      }

      let pathFolder = myconfig.path;
      if (myconfig.type == 'specific') {
        // The remote folder name is derived from the mission's real initTime in the
        // DB (the same UTC instant sent to the UAV as init_date), NOT from whatever
        // the client passed in — a client-supplied local-time string would never
        // match the folder the onboard computer actually created.
        const mission = await missionController.getMissionById(missionId);
        const dbInitTime = mission?.initTime ?? initTime;
        let myInitTime = missionFolderStamp(dbInitTime);
        pathFolder = `${myconfig.path}mission_${myInitTime}/`;
      }

      const listFiles = await this.mylistFiles(client, pathFolder, myconfig.type == 'lastFolder');
      await client.disconnect();

      if (listFiles.length == 0) {
        logger.warn('no files to download');
        downloadIssues.push(`no files in ${pathFolder}`);
        continue;
      }

      let dir = `${missionDataPath}mission_${missionId}/${mydevice.name}`;
      if (!fs.existsSync(dir)) {
        logger.debug(`creating directory: ${dir}`);
        fs.mkdirSync(dir, { recursive: true });
      }

      for (let myfile of listFiles) {
        let createFile = await this.addFile({
          taskId: taskId,
          missionId: missionId,
          deviceId: uavId,
          name: `${myfile.split('/').at(-1)}`,
          path: `mission_${missionId}/${mydevice.name}/`,
          source: myconfig,
          path2: myfile,
        });
        if (createFile) {
          this.queueDownload(createFile.id);
          queued = true;
        }
      }
    }

    if (queued) {
      logger.info(`updateFiles: ${downloadQueue.length} file(s) queued for download (route=${taskId})`);
      this.downloadFiles();
    }

    // Nothing got queued for download: either every config failed to connect or
    // every remote folder came back empty. Persist the reason on the route so the
    // failure is visible in the DB/UI instead of only in the logs. Only when we
    // have a taskId to address (some callers invoke updateFiles route-less).
    if (!queued && taskId) {
      const errorMessage =
        downloadIssues.length > 0
          ? `No files were downloaded: ${downloadIssues.join('; ')}`
          : 'No files of the mission were downloaded';
      logger.warn(`updateFiles: no files downloaded for route ${taskId} — ${errorMessage}`);
      await missionController.editTask({ id: taskId, errorMessage });
    }

    return true;
  }

  static createClient(protocol) {
    return protocol == 'ftp:' ? new FTPClient() : new SFTPClient();
  }

  static queueDownload(fileId) {
    downloadQueue.push(fileId);
  }

  /*
  / The one worker of the download queue: a call while it runs returns, its files are picked up by the
  / running one. Consecutive files of one server share a connection. A file leaves the queue downloaded
  / or FAIL, after being tried again on a new connection (`retryDelaysMs`).
  */
  static async downloadFiles() {
    if (downloading) return;
    downloading = true;
    let link = null; // { url, client }

    const close = async () => {
      if (!link) return;
      const { client } = link;
      link = null;
      try {
        await client.disconnect();
      } catch (error) {
        logger.debug(`disconnect failed: ${error.message}`);
      }
      this.processFiles();
    };

    const open = async (url) => {
      if (link?.url === url) return link.client;
      await close();
      const params = this.paramsConnection({ mydevice: { url } });
      const client = this.createClient(params.protocol);
      if (!(await client.connect(params))) return null;
      link = { url, client };
      return client;
    };

    const fail = async (file, reason) => {
      // The row keeps its origin (source.url + path2), so it can be fetched by hand.
      const errorMessage = `Failed to download from ${file.path2}: ${reason}`;
      logger.warn(errorMessage);
      await this.editFile({ id: file.id, status: FILE_STATUS.FAIL, errorMessage });
    };

    // A server that never answered: its other queued files would each wait through the same retries.
    const failQueuedOf = async (url, reason) => {
      for (const id of [...downloadQueue]) {
        const file = await this.getFiles({ id });
        if (file?.source?.url !== url) continue;
        downloadQueue.splice(downloadQueue.indexOf(id), 1);
        await fail(file, reason);
      }
    };

    const download = async (fileId) => {
      const file = await this.getFiles({ id: fileId });
      if (!file) return;
      // `source` is the files config (url, delete) already resolved by updateFiles.
      const { url, delete: remove } = file.source ?? {};
      logger.info(`downloading ${file.name} (${downloadQueue.length} remaining in queue)`);

      let reason;
      let connected = false;
      for (const delay of [0, ...this.retryDelaysMs]) {
        if (delay) await new Promise((resolve) => setTimeout(resolve, delay));
        const client = await open(url);
        if (!client) {
          reason = 'could not connect to the device';
          continue;
        }
        connected = true;
        const response = await client.downloadFile(file.path2, `${missionDataPath}${file.path}${file.name}`);
        if (response.status) {
          await this.editFile({ id: fileId, status: FILE_STATUS.DOWNLOAD });
          processQueue.push(fileId);
          if (remove) await client.deleteFile(file.path2);
          return;
        }
        reason = response.data ?? 'unknown error';
        await close();
      }
      await fail(file, reason);
      if (!connected) await failQueuedOf(url, reason);
    };

    try {
      while (downloadQueue.length > 0) {
        const fileId = downloadQueue.shift();
        try {
          await download(fileId);
        } catch (error) {
          // e.g. a malformed url: this file fails, the queue goes on.
          logger.error(`download of file ${fileId} failed: ${error.message}`);
          await close();
          await this.editFile({ id: fileId, status: FILE_STATUS.FAIL, errorMessage: error.message });
        }
      }
    } finally {
      downloading = false;
      await close();
    }
  }

  /*
   *
   */
  static async processFiles() {
    logger.debug('process file');
    if (processQueue.length == 0) {
      return;
    }
    let myFileId = processQueue.shift();
    let myfile = await this.getFiles({ id: myFileId });
    if (isThermalFile(myfile.name) && !myfile.name.toLowerCase().includes('process')) {
      let response = await ProcessThermalImage(
        `${missionDataPath}${myfile.path}${myfile.name}`,
        `${missionDataPath}${myfile.path}${myfile.name.slice(0, -4)}_process.jpg`
      );
      if (response) {
        let createFile = await this.addFile({
          taskId: myfile.taskId,
          missionId: myfile.missionId,
          deviceId: myfile.deviceId,
          name: `${myfile.name.split('.')[0]}_process.jpg`,
          path: myfile.path,
          source: 'GCS',
          path2: `${myfile.path}${myfile.name}`,
          status: FILE_STATUS.DOWNLOAD,
          date: myfile.date,
        });
        processQueue.push(createFile.id);
        await this.editFile({ id: myFileId, status: FILE_STATUS.COMPLETED });
      } else {
        await this.editFile({ id: myFileId, status: FILE_STATUS.ERROR });
      }
    }
    // Only images carry readable metadata for our pipeline (sharp + exif). A video
    // downloaded fine but has no image metadata — don't even try sharp on it (it
    // throws "unsupported image format"), just mark it downloaded-without-metadata
    // so it counts as a successful, terminal file instead of a false ERROR.
    if (!isImageFile(myfile.name)) {
      logger.info(`processFiles: ${myfile.name} downloaded, metadata skipped (not an image)`);
      await this.editFile({ id: myFileId, status: FILE_STATUS.DOWNLOAD_NO_METADATA });
    } else {
      try {
        let attributes = await getMetadata(`${missionDataPath}${myfile.path}${myfile.name}`);
        const nMeasures = attributes?.measures?.length ?? 0;
        logger.info(
          `processFiles: metadata OK for ${myfile.name} ` +
            `(gps=${attributes?.latitude != null ? 'yes' : 'no'}, measures=${nMeasures})`
        );
        await this.editFile({ id: myFileId, status: FILE_STATUS.COMPLETED, attributes });
      } catch (e) {
        // A real image whose metadata can't be read (corrupt / unexpected format).
        // Persist the reason on the File so it's traceable, same as download errors.
        const errorMessage = `The file metadata could not be read: ${e.message}`;
        logger.error(`processFiles: ${errorMessage} (${myfile.name})`);
        await this.editFile({ id: myFileId, status: FILE_STATUS.ERROR, attributes: {}, errorMessage });
      }
    }
    // end process call other function for continuos the process of state machine
    if (processQueue.length > 0) this.processFiles();
  }

  static async ProcessThermalImages(src) {
    if (src.length == 0) return false;
    logger.info(`process thermal images: ${JSON.stringify(src)}`);
    for (const file of src) {
      if (isThermalFile(file)) {
        await ProcessThermalImage(`${file}`, `${file.split('.')[0]}_process.jpg`);
      }
    }
    return true;
  }

  static async listFiles({ uavId, missionId: _missionId }) {
    logger.debug(`listFiles for uavId ${uavId}`);
    return [];
  }
}
