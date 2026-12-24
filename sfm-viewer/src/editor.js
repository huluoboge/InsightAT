const gcpSummary = document.getElementById('gcpSummary');
const sessionLabel = document.getElementById('sessionLabel');
const cliStatus = document.getElementById('cliStatus');

let host = null;
let session = null;
let sessionPath = null;
let selection = null;
let applyingRemote = false;

function refreshGcpSummary() {
  if (!gcpSummary) return;
  const count = session && session.control_points ? session.control_points.length : 0;
  gcpSummary.textContent = `Control points: ${count}`;
}

function setSession(next, pathValue) {
  session = next;
  if (pathValue !== undefined) sessionPath = pathValue;
  if (sessionLabel) {
    sessionLabel.textContent = sessionPath ? `Project: ${sessionPath}` : 'Project: unsaved';
  }
  refreshGcpSummary();
  if (host && host.onSessionChanged) host.onSessionChanged(session, selection);
}

async function persistToMain() {
  if (session) await window.sfmViewer.setSession(session);
}

async function selectGcp(id, openEditor) {
  selection = { kind: 'gcp', id: Number(id) };
  refreshGcpSummary();
  if (host && host.onEditorSelection) host.onEditorSelection(selection);
  await window.sfmViewer.publishGcpEditor({ selection, session });
  if (openEditor) await window.sfmViewer.openGcpEditor();
}

function bindUi() {
  const helpBtn = document.getElementById('helpBtn');
  if (helpBtn) helpBtn.addEventListener('click', () => window.sfmViewer.openHelp());
  window.addEventListener('keydown', (ev) => {
    if (ev.key === 'F1') {
      ev.preventDefault();
      window.sfmViewer.openHelp();
    }
  });
  document.getElementById('openSessionBtn').addEventListener('click', async () => {
    const result = await window.sfmViewer.openSession();
    if (!result) return;
    setSession(result.session, result.sessionPath);
    const sparse = result.session.result_sparse_dir || result.session.sparse_dir;
    if (sparse) await host.loadDirectory(sparse);
  });
  document.getElementById('saveSessionBtn').addEventListener('click', async () => {
    const result = await window.sfmViewer.saveSession(session);
    if (result) setSession(result.session, result.sessionPath);
  });
  document.getElementById('saveSessionAsBtn').addEventListener('click', async () => {
    const result = await window.sfmViewer.saveSessionAs(session);
    if (result) setSession(result.session, result.sessionPath);
  });
  document.getElementById('gcpEditorBtn').addEventListener('click', async () => {
    await window.sfmViewer.openGcpEditor();
    await window.sfmViewer.publishGcpEditor({ selection, session });
  });

  async function runCli(command) {
    cliStatus.textContent = `Running ${command}…`;
    await persistToMain();
    const result = await window.sfmViewer.runEditCli({ command, session, writeSparse: true });
    if (!result.ok) {
      cliStatus.textContent = result.error || `${command} failed`;
      host.showError(result.error);
      return;
    }
    host.showError(null);
    setSession(result.session, result.sessionPath);
    cliStatus.textContent = `${command} done`;
    if (result.sparse) await host.loadDirectory(result.sparse);
    await window.sfmViewer.publishGcpEditor({ selection, session: result.session });
  }
  document.getElementById('alignBtn').addEventListener('click', () => runCli('align'));
  document.getElementById('baBtn').addEventListener('click', () => runCli('ba'));

  window.sfmViewer.onEditCliEvent((ev) => {
    if (!ev) return;
    if (ev.type === 'progress' && ev.data) {
      cliStatus.textContent = `${ev.data.step || 'cli'} · ${ev.data.message || ''}`;
    }
  });
  window.sfmViewer.onGcpEditorState((payload) => {
    if (!payload) return;
    applyingRemote = true;
    if (payload.session) session = payload.session;
    if (payload.selection) selection = payload.selection;
    refreshGcpSummary();
    if (host && host.onSessionChanged) host.onSessionChanged(session, selection);
    if (payload.selection && host && host.onEditorSelection) host.onEditorSelection(payload.selection);
    applyingRemote = false;
  });
}

export function createEditor(hostApi) {
  host = hostApi;
  bindUi();
  return {
    setSession,
    getSession: () => session,
    getSelection: () => selection,
    selectGcp,
    isApplyingRemote: () => applyingRemote,
    onSceneLoaded(sceneData, loadedSession, loadedPath) {
      setSession(loadedSession || session, loadedPath !== undefined ? loadedPath : sessionPath);
    },
    deletedSource(index) {
      return session && session.tie_edits && session.tie_edits.deleted.map(Number).includes(Number(index));
    }
  };
}
