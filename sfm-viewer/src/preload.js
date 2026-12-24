'use strict';

const { contextBridge, ipcRenderer } = require('electron');

contextBridge.exposeInMainWorld('sfmViewer', {
  getInitialPath: () => ipcRenderer.invoke('viewer:getInitialPath'),
  getLaunchOptions: () => ipcRenderer.invoke('viewer:getLaunchOptions'),
  openHelp: () => ipcRenderer.invoke('viewer:openHelp'),
  getImagesRoot: () => ipcRenderer.invoke('viewer:getImagesRoot'),
  openDirectory: () => ipcRenderer.invoke('viewer:openDirectory'),
  chooseImagesRoot: () => ipcRenderer.invoke('viewer:chooseImagesRoot'),
  clearImagesRoot: () => ipcRenderer.invoke('viewer:clearImagesRoot'),
  load: (dir) => ipcRenderer.invoke('viewer:load', dir),
  onLoadProgress: (callback) => {
    const listener = (_event, progress) => callback(progress);
    ipcRenderer.on('viewer:loadProgress', listener);
    return () => ipcRenderer.removeListener('viewer:loadProgress', listener);
  },
  getTrack: (index) => ipcRenderer.invoke('viewer:getTrack', index),
  resolveImage: (name) => ipcRenderer.invoke('viewer:resolveImage', name),

  getSession: () => ipcRenderer.invoke('edit:getSession'),
  setSession: (session) => ipcRenderer.invoke('edit:setSession', session),
  openSession: () => ipcRenderer.invoke('edit:openSession'),
  saveSession: (session) => ipcRenderer.invoke('edit:saveSession', session),
  saveSessionAs: (session) => ipcRenderer.invoke('edit:saveSessionAs', session),
  importGcpCsv: (session) => ipcRenderer.invoke('edit:importGcpCsv', session),
  importProjectGcp: (session) => ipcRenderer.invoke('edit:importProjectGcp', session),
  runEditCli: (payload) => ipcRenderer.invoke('edit:runCli', payload),
  onEditCliEvent: (callback) => {
    const listener = (_event, data) => callback(data);
    ipcRenderer.on('edit:cliEvent', listener);
    return () => ipcRenderer.removeListener('edit:cliEvent', listener);
  },

  openTrackGallery: () => ipcRenderer.invoke('gallery:open'),
  closeTrackGallery: () => ipcRenderer.invoke('gallery:close'),
  isTrackGalleryOpen: () => ipcRenderer.invoke('gallery:isOpen'),
  publishTrackGallery: (payload) => ipcRenderer.invoke('gallery:publish', payload),
  getGalleryTrack: () => ipcRenderer.invoke('gallery:getTrack'),
  onGalleryTrack: (callback) => {
    const listener = (_event, data) => callback(data);
    ipcRenderer.on('gallery:track', listener);
    return () => ipcRenderer.removeListener('gallery:track', listener);
  },

  openGcpEditor: () => ipcRenderer.invoke('gcpEditor:open'),
  publishGcpEditor: (payload) => ipcRenderer.invoke('gcpEditor:publish', payload),
  getGcpEditorState: () => ipcRenderer.invoke('gcpEditor:getState'),
  onGcpEditorState: (callback) => {
    const listener = (_event, data) => callback(data);
    ipcRenderer.on('gcpEditor:state', listener);
    return () => ipcRenderer.removeListener('gcpEditor:state', listener);
  }
});
