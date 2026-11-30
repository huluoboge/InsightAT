'use strict';

const { parentPort } = require('worker_threads');
const fs = require('fs');
const { loadCompactBinary } = require('./colmap_loader');
const { convertTextToBinary } = require('./colmap_text_cache');

let model = null;
let pointHandle = null;
let imageHandle = null;
const trackCache = new Map();
let cachedObservationCount = 0;
const MAX_CACHED_OBSERVATIONS = 100000;

function cacheTrack(index, track) {
  if (track.length > MAX_CACHED_OBSERVATIONS) return;
  if (trackCache.has(index)) {
    cachedObservationCount -= trackCache.get(index).length;
    trackCache.delete(index);
  }
  trackCache.set(index, track);
  cachedObservationCount += track.length;
  while (cachedObservationCount > MAX_CACHED_OBSERVATIONS || trackCache.size > 8192) {
    const oldest = trackCache.keys().next().value;
    cachedObservationCount -= trackCache.get(oldest).length;
    trackCache.delete(oldest);
  }
}

parentPort.on('message', async (message) => {
  try {
    if (message.type === 'load') {
      trackCache.clear();
      cachedObservationCount = 0;
      if (pointHandle) await pointHandle.close();
      if (imageHandle) await imageHandle.close();
      let binaryDir = message.dir;
      if (message.format === 'text') {
        parentPort.postMessage({ id: message.id, progress: { stage: 'Preparing text conversion', percent: 0 } });
        binaryDir = await convertTextToBinary(message.dir, message.cacheDir, (progress) => {
          parentPort.postMessage({ id: message.id, progress });
        });
      }
      parentPort.postMessage({ id: message.id, progress: { stage: 'Loading compact model', percent: 90 } });
      model = loadCompactBinary(binaryDir);
      // Keep the user's source directory visible and use it when resolving images.
      if (message.format === 'text') model.root = message.dir;
      pointHandle = await fs.promises.open(model.pointPath, 'r');
      imageHandle = await fs.promises.open(model.imagePath, 'r');
      const { pointPath, imagePath, trackOffsets, imageFeatureRanges, ...scene } = model;
      // Keep trackLengths attached in the worker for lazy track reads.
      const transfer = [scene.points.positions.buffer, scene.points.colors.buffer];
      parentPort.postMessage({ id: message.id, progress: { stage: 'Ready', percent: 100 } });
      parentPort.postMessage({ id: message.id, ok: true, scene }, transfer);
      return;
    }
    if (message.type === 'track') {
      if (!model) throw new Error('No model loaded');
      const index = message.index;
      if (!Number.isInteger(index) || index < 0 || index >= model.points.count) throw new Error('Invalid point index');
      if (trackCache.has(index)) {
        const cached = trackCache.get(index);
        trackCache.delete(index);
        trackCache.set(index, cached); // LRU refresh
        parentPort.postMessage({ id: message.id, ok: true, track: cached });
        return;
      }
      const length = model.points.trackLengths[index];
      const bytes = Buffer.alloc(length * 8);
      if (bytes.length) await pointHandle.read(bytes, 0, bytes.length, model.trackOffsets[index]);
      const track = await Promise.all(Array.from({ length }, async (_, i) => {
        const imageId = bytes.readInt32LE(i * 8);
        const point2DIdx = bytes.readUInt32LE(i * 8 + 4);
        const range = model.imageFeatureRanges.get(imageId);
        let u = 0, v = 0;
        if (range && point2DIdx < range.count) {
          const uv = Buffer.allocUnsafe(16);
          await imageHandle.read(uv, 0, 16, range.offset + point2DIdx * 24);
          u = uv.readDoubleLE(0);
          v = uv.readDoubleLE(8);
        }
        return { imageId, u, v };
      }));
      cacheTrack(index, track);
      parentPort.postMessage({ id: message.id, ok: true, track });
    }
  } catch (error) {
    parentPort.postMessage({ id: message.id, ok: false, error: error.message || String(error) });
  }
});
