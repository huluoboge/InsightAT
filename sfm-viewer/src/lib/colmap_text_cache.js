'use strict';

const fs = require('fs');
const path = require('path');
const readline = require('readline');

const MODEL_IDS = new Map([
  ['SIMPLE_PINHOLE', 0], ['PINHOLE', 1], ['SIMPLE_RADIAL', 2], ['RADIAL', 3],
  ['OPENCV', 4], ['OPENCV_FISHEYE', 5], ['FULL_OPENCV', 6], ['FOV', 7],
  ['SIMPLE_RADIAL_FISHEYE', 8], ['RADIAL_FISHEYE', 9], ['THIN_PRISM_FISHEYE', 10],
  ['EQUIRECTANGULAR', 17]
]);

class BinaryWriter {
  constructor(fd, chunkSize = 1024 * 1024) {
    this.fd = fd;
    this.buffer = Buffer.allocUnsafe(chunkSize);
    this.used = 0;
  }

  append(value) {
    let source = Buffer.isBuffer(value) ? value : Buffer.from(value);
    let offset = 0;
    while (offset < source.length) {
      if (this.used === this.buffer.length) this.flush();
      const n = Math.min(source.length - offset, this.buffer.length - this.used);
      source.copy(this.buffer, this.used, offset, offset + n);
      this.used += n;
      offset += n;
    }
  }

  reserve(size) {
    if (this.buffer.length - this.used < size) this.flush();
    return this.used;
  }

  u32(value) { const at = this.reserve(4); this.buffer.writeUInt32LE(value, at); this.used += 4; }
  i32(value) { const at = this.reserve(4); this.buffer.writeInt32LE(value, at); this.used += 4; }
  u64(value) { const at = this.reserve(8); this.buffer.writeBigUInt64LE(BigInt(value), at); this.used += 8; }
  i64(value) { const at = this.reserve(8); this.buffer.writeBigInt64LE(BigInt(value), at); this.used += 8; }
  f64(value) { const at = this.reserve(8); this.buffer.writeDoubleLE(value, at); this.used += 8; }

  flush() {
    if (!this.used) return;
    let written = 0;
    while (written < this.used) {
      written += fs.writeSync(this.fd, this.buffer, written, this.used - written);
    }
    this.used = 0;
  }

  close() { this.flush(); }
}

async function* linesWithProgress(filePath, onBytes) {
  const input = fs.createReadStream(filePath, { encoding: 'utf8' });
  const rl = readline.createInterface({ input, crlfDelay: Infinity });
  try {
    for await (const line of rl) {
      onBytes(Buffer.byteLength(line, 'utf8') + 1);
      yield line;
    }
  } finally {
    rl.close();
    input.destroy();
  }
}

async function convertTextToBinary(sourceDir, cacheDir, progress = () => {}) {
  const files = ['cameras', 'images', 'points3D'].map((name) => ({
    source: path.join(sourceDir, `${name}.txt`),
    output: path.join(cacheDir, `${name}.bin`)
  }));
  const marker = path.join(cacheDir, '.complete');
  if (fs.existsSync(marker) && files.every((file) => fs.existsSync(file.output))) {
    progress({ stage: 'Using converted model cache', percent: 85 });
    return cacheDir;
  }

  const sizes = files.map((file) => fs.statSync(file.source).size);
  const totalBytes = Math.max(sizes.reduce((a, b) => a + b, 0), 1);
  let completedBytes = 0;
  let lastPercent = -1;
  let lastStage = '';
  const report = (stage, bytes = 0) => {
    completedBytes += bytes;
    const percent = Math.min(85, Math.floor((completedBytes / totalBytes) * 85));
    if (percent !== lastPercent || stage !== lastStage) {
      lastPercent = percent;
      lastStage = stage;
      progress({ stage, percent });
    }
  };
  const tempDir = `${cacheDir}.building-${process.pid}`;
  await fs.promises.rm(tempDir, { recursive: true, force: true });
  await fs.promises.mkdir(tempDir, { recursive: true });
  const outputPath = (name) => path.join(tempDir, `${name}.bin`);

  try {
    // cameras.txt -> cameras.bin
    {
      const fd = fs.openSync(outputPath('cameras'), 'w');
      const writer = new BinaryWriter(fd);
      const rows = [];
      for await (const line of linesWithProgress(files[0].source, (n) => report('Converting cameras', n))) {
        const trimmed = line.trim();
        if (!trimmed || trimmed.startsWith('#')) continue;
        const parts = trimmed.split(/\s+/);
        const modelId = MODEL_IDS.get(parts[1]);
        if (modelId === undefined) throw new Error(`Unsupported COLMAP camera model: ${parts[1]}`);
        const params = parts.slice(4).map(Number);
        rows.push({ id: Number(parts[0]), modelId, width: Number(parts[2]), height: Number(parts[3]), params });
      }
      writer.u64(rows.length);
      for (const row of rows) {
        writer.i32(row.id); writer.i32(row.modelId); writer.u64(row.width); writer.u64(row.height);
        for (const value of row.params) writer.f64(value);
      }
      writer.close();
      fs.closeSync(fd);
    }

    // images.txt -> images.bin; feature coordinates remain in the binary cache
    // and are fetched only for a selected point by the existing worker path.
    {
      const fd = fs.openSync(outputPath('images'), 'w');
      const writer = new BinaryWriter(fd);
      writer.u64(0); // patched after the stream is consumed
      let count = 0;
      let metadata = null;
      for await (const line of linesWithProgress(files[1].source, (n) => report('Converting images', n))) {
        const trimmed = line.trim();
        if (!metadata) {
          if (!trimmed || trimmed.startsWith('#')) continue;
          const parts = trimmed.split(/\s+/);
          if (parts.length < 10) throw new Error('Invalid image record in images.txt');
          metadata = {
            id: Number(parts[0]), q: parts.slice(1, 5).map(Number), t: parts.slice(5, 8).map(Number),
            cameraId: Number(parts[8]), name: parts.slice(9).join(' ')
          };
          continue;
        }
        const tokens = trimmed ? trimmed.split(/\s+/) : [];
        if (tokens.length % 3 !== 0) throw new Error(`Invalid 2D feature record for image ${metadata.id}`);
        writer.i32(metadata.id);
        for (const value of metadata.q) writer.f64(value);
        for (const value of metadata.t) writer.f64(value);
        writer.i32(metadata.cameraId);
        writer.append(Buffer.from(metadata.name, 'utf8'));
        writer.append(Buffer.from([0]));
        writer.u64(tokens.length / 3);
        for (let i = 0; i < tokens.length; i += 3) {
          writer.f64(Number(tokens[i]));
          writer.f64(Number(tokens[i + 1]));
          writer.i64(tokens[i + 2]);
        }
        count++;
        metadata = null;
      }
      if (metadata) throw new Error(`Missing 2D feature record for image ${metadata.id}`);
      writer.close();
      fs.closeSync(fd);
      const patchHandle = await fs.promises.open(outputPath('images'), 'r+');
      const countBuffer = Buffer.allocUnsafe(8);
      countBuffer.writeBigUInt64LE(BigInt(count));
      await patchHandle.write(countBuffer, 0, 8, 0);
      await patchHandle.close();
    }

    // points3D.txt -> points3D.bin
    {
      const fd = fs.openSync(outputPath('points3D'), 'w');
      const writer = new BinaryWriter(fd);
      writer.u64(0); // patched after the stream is consumed
      let count = 0;
      for await (const line of linesWithProgress(files[2].source, (n) => report('Converting points', n))) {
        const trimmed = line.trim();
        if (!trimmed || trimmed.startsWith('#')) continue;
        const parts = trimmed.split(/\s+/);
        if (parts.length < 8 || (parts.length - 8) % 2 !== 0) throw new Error('Invalid point record in points3D.txt');
        writer.u64(parts[0]);
        writer.f64(Number(parts[1])); writer.f64(Number(parts[2])); writer.f64(Number(parts[3]));
        writer.append(Buffer.from([Number(parts[4]), Number(parts[5]), Number(parts[6])]));
        writer.f64(Number(parts[7]));
        writer.u64((parts.length - 8) / 2);
        for (let i = 8; i < parts.length; i += 2) {
          writer.i32(Number(parts[i]));
          writer.u32(Number(parts[i + 1]));
        }
        count++;
      }
      writer.close();
      fs.closeSync(fd);
      const patchHandle = await fs.promises.open(outputPath('points3D'), 'r+');
      const countBuffer = Buffer.allocUnsafe(8);
      countBuffer.writeBigUInt64LE(BigInt(count));
      await patchHandle.write(countBuffer, 0, 8, 0);
      await patchHandle.close();
    }

    await fs.promises.mkdir(path.dirname(cacheDir), { recursive: true });
    await fs.promises.rm(cacheDir, { recursive: true, force: true });
    await fs.promises.writeFile(path.join(tempDir, '.complete'), 'COLMAP text cache v1\n');
    await fs.promises.rename(tempDir, cacheDir);
    progress({ stage: 'Conversion complete', percent: 85 });
    return cacheDir;
  } catch (error) {
    await fs.promises.rm(tempDir, { recursive: true, force: true });
    throw error;
  }
}

module.exports = { convertTextToBinary };
