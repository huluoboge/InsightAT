const { app, dialog } = require('electron');
const path = require('path');
app.setPath('userData', process.env.TEST_USER_DATA);
dialog.showOpenDialog = async (...args) => {
  const options = args[args.length - 1];
  const title = options.title || '';
  let selected = process.env.TEST_WORK;
  if (title === 'Add image folder') selected = process.env.TEST_IMAGES;
  return { canceled: false, filePaths: [selected] };
};
require(path.join(process.env.TEST_REPO, 'sfm-gui/src/main.js'));
