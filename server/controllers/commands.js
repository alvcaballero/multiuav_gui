import { commandsModel } from '../models/commands/commands.js';

export class commandsController {
  static async getAvalaibleCommands(req, res) {
    let deviceid = req.query.deviceId;
    let response = await commandsModel.getCommandTypes(deviceid);
    res.json(response);
  }
  static async sendCommand(req, res) {
    let response = await commandsModel.sendCommand(req.body);
    res.json(response);
  }
  // `options` (server code only, see commandsModel.sendCommand): `{ allowLowBattery }`.
  static async sendCommandDevice({ deviceId, type, attributes }, options) {
    let response = await commandsModel.sendCommand({ deviceId, type, attributes }, options);
    return response;
  }
}
