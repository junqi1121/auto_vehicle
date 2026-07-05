
"use strict";

let Gpgsa = require('./Gpgsa.js');
let Gpgst = require('./Gpgst.js');
let Gpgsv = require('./Gpgsv.js');
let Gpgga = require('./Gpgga.js');
let Sentence = require('./Sentence.js');
let GpgsvSatellite = require('./GpgsvSatellite.js');
let Gprmc = require('./Gprmc.js');

module.exports = {
  Gpgsa: Gpgsa,
  Gpgst: Gpgst,
  Gpgsv: Gpgsv,
  Gpgga: Gpgga,
  Sentence: Sentence,
  GpgsvSatellite: GpgsvSatellite,
  Gprmc: Gprmc,
};
