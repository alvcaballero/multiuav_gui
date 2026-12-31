// Patches Express 4 so a rejected async handler reaches the error handler instead of leaving the
// request hanging. Imported by server.js before any request is served.
import 'express-async-errors';
import { logHelpers } from '../common/logger.js';

/** Must be registered AFTER the routes: Express only sends it the errors of what comes before. */
export function errorHandler(err, req, res, next) {
  const status = err.status || 500;
  logHelpers.api.error(req.method, req.originalUrl, err, { stack: err.stack, statusCode: status });
  if (res.headersSent) return next(err);
  res.status(status).json({
    error: process.env.NODE_ENV === 'production' ? 'Internal Server Error' : err.message,
  });
}
