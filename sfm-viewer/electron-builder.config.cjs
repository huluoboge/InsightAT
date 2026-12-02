'use strict';

const path = require('node:path');
const packageConfig = require('./package.json').build;

module.exports = {
  ...packageConfig,
  electronDist: ({ platformName, arch }) => {
    if (platformName === process.platform && arch === process.arch) {
      return path.join(__dirname, 'node_modules', 'electron', 'dist');
    }
    return null;
  },
  electronDownload: {
    ...packageConfig.electronDownload,
    mirror: process.env.ELECTRON_MIRROR || 'https://npmmirror.com/mirrors/electron/'
  }
};
