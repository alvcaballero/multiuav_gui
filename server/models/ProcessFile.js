import child_process from 'child_process';
import sharp from 'sharp';
import exif from 'exif-reader';
import util from 'util';
import { processThermalImg, processThermalScript } from '../config/config.js';
import { logger } from '../common/logger.js';

const execFile = util.promisify(child_process.execFile);

/*
/ convert from DMS to DD
*/

function convertDMSToDD(degrees, minutes, seconds, direction) {
  var dd = degrees + minutes / 60 + seconds / (60 * 60);
  if (direction == 'S' || direction == 'W') {
    dd = dd * -1; // Convert to negative if south or west
  }
  return dd;
}

/*
  / return metadata from a list of images thermal images
  */

export async function getMetadata(path) {
  logger.debug(`getMetadata: ${path}`);
  let latitude;
  let longitude;
  let measures = [];

  let metadata = await sharp(path).metadata();

  let dataexitf = exif(metadata.exif);
  const capturedAt = captureTimeOf(dataexitf);
  const time = capturedAt ? { capturedAt } : {};

  if (!dataexitf.hasOwnProperty('GPSInfo')) return { latitude, longitude, measures, ...time };

  let GPSPosition = dataexitf.GPSInfo;

  latitude = convertDMSToDD(
    GPSPosition.GPSLatitude[0],
    GPSPosition.GPSLatitude[1],
    GPSPosition.GPSLatitude[2],
    GPSPosition.GPSLatitudeRef
  );
  longitude = convertDMSToDD(
    GPSPosition.GPSLongitude[0],
    GPSPosition.GPSLongitude[1],
    GPSPosition.GPSLongitude[2],
    GPSPosition.GPSLongitudeRef
  );
  if (!dataexitf.Photo?.hasOwnProperty('UserComment')) return { latitude, longitude, measures, ...time };

  let mystring = dataexitf.Photo.UserComment.toString('utf8').replaceAll('\u0000', '');
  let userdata = JSON.parse(mystring.slice(7).trim());

  if (userdata.hasOwnProperty('MinTemp')) measures.push({ name: 'TempMin', value: userdata.MinTemp });
  if (userdata.hasOwnProperty('MaxTemp')) measures.push({ name: 'TempMax', value: userdata.MaxTemp });
  if (userdata.hasOwnProperty('DistVeg')) measures.push({ name: 'DistVeg', value: userdata.DistVeg });
  if (userdata.hasOwnProperty('DistFle')) measures.push({ name: 'DistFle', value: userdata.DistFle });

  return { latitude, longitude, measures, ...time };
}

/**
 * When a picture was taken (ISO, UTC), only when its EXIF says so without doubt: the GPS date and time (UTC), or the
 * camera's time with its offset. A local time without offset gives nothing.
 */
function captureTimeOf({ GPSInfo, Photo }) {
  const { GPSDateStamp: day, GPSTimeStamp: clock } = GPSInfo ?? {};
  const date = /^(\d{4}):(\d{2}):(\d{2})/.exec(day ?? '');
  if (date && Array.isArray(clock) && clock.length === 3) {
    const [hours, minutes, seconds] = clock.map(Number);
    const ms = Date.UTC(+date[1], date[2] - 1, +date[3], hours, minutes, 0) + seconds * 1000;
    if (Number.isFinite(ms)) return new Date(ms).toISOString();
  }
  const offset = /^([+-])(\d{2}):(\d{2})/.exec(Photo?.OffsetTimeOriginal ?? '');
  const local = Photo?.DateTimeOriginal;
  if (!offset || !(local instanceof Date)) return null;
  const offsetMs = (offset[1] === '-' ? -1 : 1) * (Number(offset[2]) * 60 + Number(offset[3])) * 60000;
  // exif-reader reads the camera's local time as if it were UTC.
  return new Date(local.getTime() - offsetMs).toISOString();
}

export async function ProcessThermalImage(input, output) {
  logger.info(`Processing ThermalImage: ${input} -> ${output}`);
  if (!processThermalImg) {
    logger.info('Thermal image processing is disabled');
    return false;
  }
  try {
    // The script is a command line from the config; the paths come from a request or a drone, so they
    // travel as arguments of bash, which never parses them.
    const { stdout, stderr } = await execFile('/bin/bash', [
      '-c',
      `${processThermalScript} -i "$1" -o "$2"`,
      'thermal',
      input,
      output,
    ]);
    logger.debug(`stdout: ${stdout}`);
    if (stderr) logger.debug(`stderr: ${stderr}`);
  } catch (e) {
    logger.error(e);
    return false;
  }
  logger.info('ProcessThermalImage finished');
  return true;
}
