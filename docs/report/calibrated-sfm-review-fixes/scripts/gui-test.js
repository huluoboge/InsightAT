const fs = require('fs');
const path = require('path');
const assert = require('assert');
const { spawn, spawnSync } = require('child_process');

const base = '/home/recon/Git/04jones/insightat-branches/feature-fisheye/review-fixes-20261228';
const scratch = path.join(base, 'cli-gui');
const repo = '/home/recon/Git/04jones/insightat-branches/feature-fisheye/InsightAT-calibrated-sfm-integration';
const bin = process.argv[2] || path.join(repo, 'build');
const label = process.argv[3] || 'after';
const root = fs.mkdtempSync(path.join(scratch, `gui-${label}-`));
const work = path.join(root, 'work');
const images = path.join(root, 'images');
fs.mkdirSync(work);
fs.mkdirSync(images);
const sleep = ms => new Promise(r => setTimeout(r, ms));

function run(tool, args) {
  const p = spawnSync(path.join(bin, tool), args, { encoding: 'utf8' });
  if (p.status !== 0) throw new Error(`${tool} ${args.join(' ')}\n${p.stdout}\n${p.stderr}`);
  return p.stdout.split('\n').filter(l => l.startsWith('ISAT_EVENT '))
    .map(l => JSON.parse(l.slice(11)));
}
function savedCamera() {
  const project = JSON.parse(fs.readFileSync(path.join(work, 'project.iat'), 'utf8'));
  const groups = project.project.image_groups;
  return groups.map(g => g.group_camera);
}

(async () => {
  const src = '/home/recon/Git/04jones/insightat-branches/feature-fisheye/pipeline-strategy-20261227/data/eth3d-office/images';
  for (const f of fs.readdirSync(src).sort().slice(0, 3)) fs.copyFileSync(path.join(src, f), path.join(images, f));

  const port = 9300 + Math.floor(Math.random() * 300);
  const log = fs.openSync(path.join(root, 'electron.log'), 'w');
  const child = spawn(path.join(scratch, 'electron', 'electron'),
    ['--no-sandbox', '--disable-gpu', `--remote-debugging-port=${port}`, path.join(scratch, 'electron-wrapper.js')],
    { env: { ...process.env, TEST_REPO: repo, TEST_WORK: work, TEST_IMAGES: images,
             TEST_USER_DATA: path.join(root, 'profile'), ISAT_BIN_DIR: bin,
             TMPDIR: scratch }, stdio: ['ignore', log, log] });
  let ws;
  try {
    let target;
    for (let i = 0; i < 100; i++) {
      try {
        const list = await (await fetch(`http://127.0.0.1:${port}/json`)).json();
        target = list.find(t => t.type === 'page' && t.url.includes('index.html'));
        if (target) break;
      } catch (_) {}
      await sleep(200);
    }
    if (!target) throw new Error('Electron window not found: ' + fs.readFileSync(path.join(root, 'electron.log'), 'utf8'));
    ws = new WebSocket(target.webSocketDebuggerUrl);
    await new Promise((resolve, reject) => { ws.onopen = resolve; ws.onerror = reject; });
    let id = 0;
    const pending = new Map();
    ws.onmessage = e => {
      const m = JSON.parse(e.data);
      if (m.id && pending.has(m.id)) {
        const p = pending.get(m.id); pending.delete(m.id);
        if (m.error) p.reject(new Error(JSON.stringify(m.error))); else p.resolve(m.result);
      }
    };
    const send = (method, params = {}) => new Promise((resolve, reject) => {
      const n = ++id; pending.set(n, { resolve, reject });
      ws.send(JSON.stringify({ id: n, method, params }));
    });
    const ev = async expression => {
      const r = await send('Runtime.evaluate', { expression, awaitPromise: true, returnByValue: true });
      if (r.exceptionDetails) throw new Error(JSON.stringify(r.exceptionDetails));
      return r.result.value;
    };
    const wait = async (expression, timeout = 20000) => {
      const start = Date.now();
      while (Date.now() - start < timeout) {
        if (await ev(expression)) return;
        await sleep(150);
      }
      throw new Error('Timeout: ' + expression + '\n' + await ev("document.getElementById('logOutput').textContent"));
    };
    const click = async selector => {
      await wait(`(() => { const e=document.querySelector(${JSON.stringify(selector)}); return e && !e.disabled && e.getClientRects().length>0; })()`);
      await ev(`document.querySelector(${JSON.stringify(selector)}).scrollIntoView({block:'center'})`);
      const pos = await ev(`(() => { const r=document.querySelector(${JSON.stringify(selector)}).getBoundingClientRect(); return {x:r.x+r.width/2,y:r.y+r.height/2}; })()`);
      await send('Input.dispatchMouseEvent', { type: 'mousePressed', x: pos.x, y: pos.y, button: 'left', clickCount: 1 });
      await send('Input.dispatchMouseEvent', { type: 'mouseReleased', x: pos.x, y: pos.y, button: 'left', clickCount: 1 });
      await sleep(200);
    };
    const set = async (selector, value) => ev(`(() => {
      const e=document.querySelector(${JSON.stringify(selector)});
      e.value=${JSON.stringify(value)};
      e.dispatchEvent(new Event('input',{bubbles:true}));
      e.dispatchEvent(new Event('change',{bubbles:true}));
    })()`);
    const shot = async name => {
      await sleep(300);
      const r = await send('Page.captureScreenshot', { format: 'png' });
      const file = path.join(base, 'gui', `${label}-${name}.png`);
      fs.writeFileSync(file, Buffer.from(r.data, 'base64'));
      console.log('screenshot', file);
    };
    const logs = () => ev("document.getElementById('logOutput').textContent");
    const count = async text => (await logs()).split(text).length - 1;

    await send('Page.enable');
    await wait("document.getElementById('createBtn') !== null");
    await click('#createBtn');
    await wait("!document.getElementById('addFolderBtn').disabled");
    await click('#addFolderBtn');
    await wait("!document.getElementById('cameraBtn').disabled && document.getElementById('groupCount').textContent !== '0'");
    await sleep(1000);
    const initial = savedCamera();

    const results = { root, initial };
    for (const model of ['brown', 'opencv_fisheye']) {
      await click('#cameraBtn');
      await click('#cameraModeManual');
      await wait("!document.getElementById('cameraManualPanel').hidden && document.getElementById('cameraModeBadge').textContent === 'Manual'");
      await sleep(300);
      await set('#camModel', model);
      await set('#camFx', '1234');
      await set('#camFy', '1234');
      await set('#camCx', '800');
      await set('#camCy', '533');
      await set('#camK1', '-0.12');
      await set('#camK2', '0.03');
      await ev("document.getElementById('camFix').checked=true");
      await shot(`${model}-manual`);
      const savedBefore = await count('# Camera saved for group');
      await click('#cameraCloseBtn');
      await wait(`document.getElementById('cameraModal').hidden`);
      assert((await count('# Camera saved for group')) > savedBefore);
      const manual = savedCamera();
      console.log('manual', model, JSON.stringify(manual));
      assert.strictEqual(Number(manual[0].data.focal_length), 1234);

      await click('#cameraBtn');
      const autoBefore = await count('# Camera set to Auto for all groups');
      await click('#cameraModeAuto');
      await wait(`document.getElementById('logOutput').textContent.split('# Camera set to Auto for all groups').length-1 > ${autoBefore}`);
      await shot(`${model}-auto`);
      await click('#cameraCloseBtn');

      const automatic = savedCamera();
      console.log('automatic', model, JSON.stringify(automatic));
      const project = path.join(work, 'project.iat');
      const events = run('isat_project', ['create-at-task', '-p', project]);
      const task = events.find(e => e.data && Number.isInteger(e.data.task_id)).data.task_id;
      const out = path.join(root, `export-${model}.json`);
      run('isat_project', ['extract', '-p', project, '-t', String(task), '-o', out, '-a']);
      const exported = JSON.parse(fs.readFileSync(out, 'utf8')).cameras[0];
      console.log('exported', model, JSON.stringify(exported));
      results[model] = { manual, automatic, exported };
      if (label !== 'before') {
        assert.strictEqual(exported.camera_model, 'brown');
        assert.strictEqual(exported.parameter_source, 'exif');
        assert.notStrictEqual(exported.fx, 1234);
        assert.strictEqual(exported.k1, 0);
        assert.strictEqual(exported.k2, 0);
        assert.strictEqual(exported.allow_refinement, false);
      }
    }
    // Reopen the project through the UI and confirm the persisted automatic mode.
    await click('#openBtn');
    await sleep(800);
    assert.strictEqual(await ev("document.getElementById('cameraModeBadge').textContent"), 'Auto');
    await shot('reopened');
    fs.writeFileSync(path.join(base, 'gui', `${label}-camera-state.json`), JSON.stringify(results, null, 2));
    console.log('GUI verification completed', root);
  } finally {
    if (ws) ws.close();
    child.kill('SIGTERM');
    await sleep(500);
    if (child.exitCode === null) child.kill('SIGKILL');
  }
})().catch(e => { console.error(e); process.exit(1); });
