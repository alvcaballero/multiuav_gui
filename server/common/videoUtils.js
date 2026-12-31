import { spawn } from 'child_process';
import { logger } from './logger.js';

const CAPTURE_TIMEOUT_MS = 10000;

export class VideoUtils {
  /** One JPEG of the stream, or null: also when the camera does not give it within `timeoutMs`. */
  static async captureFrame(rtspUrl, { timeoutMs = CAPTURE_TIMEOUT_MS } = {}) {
    logger.info(`Capturing frame from RTSP: ${rtspUrl}`);

    return new Promise((resolve) => {
      const args = [
        '-rtsp_transport',
        'tcp',
        '-i',
        rtspUrl,
        '-vf',
        "select='eq(pict_type,I)',scale='min(1280,iw)':-2",
        '-frames:v',
        '1',
        '-q:v',
        '3',
        '-update',
        '1',
        '-f',
        'image2',
        'pipe:1',
      ];

      // A silent camera leaves ffmpeg waiting for ever. Its stderr is ignored: unread, a full pipe blocks it too.
      const ffmpeg = spawn('ffmpeg', args, {
        stdio: ['ignore', 'pipe', 'ignore'],
        timeout: timeoutMs,
        killSignal: 'SIGKILL',
      });
      const chunks = [];

      ffmpeg.stdout.on('data', (chunk) => chunks.push(chunk));

      ffmpeg.on('close', (code, signal) => {
        if (signal) {
          logger.error(`ffmpeg killed (${signal}), no frame within ${timeoutMs} ms from ${rtspUrl}`);
          return resolve(null);
        }
        if (chunks.length === 0) {
          logger.error(`ffmpeg exited with code ${code} and no output for ${rtspUrl}`);
          return resolve(null);
        }
        resolve(Buffer.concat(chunks));
      });

      ffmpeg.on('error', (err) => {
        logger.error(`ffmpeg spawn error for ${rtspUrl}: ${err.message}`);
        resolve(null);
      });
    });
  }
}
