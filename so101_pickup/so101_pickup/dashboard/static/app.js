'use strict';
const $ = id => document.getElementById(id);
const pic = $('picture'), over = $('overlay');
let cam = '', state = null, frameId = 0, mouse = null, located = null, shown = [], lastFrame = 0, raw = false;
const url = (p, q = {}) => p + '?' + new URLSearchParams({cam, ...q});
const sleep = ms => new Promise(r => setTimeout(r, ms));
const current = () => state && (state.cameras.find(c => c.name === cam) || state.cameras[0]);

async function post(path, body = {}) {
  const r = await fetch(path, {method: 'POST', headers: {'Content-Type': 'application/json'}, body: JSON.stringify({cam, ...body})});
  const j = await r.json();
  if (!r.ok) throw new Error(j.error);
  return j;
}

// One request per picture: a slow link skips pictures instead of falling behind.
async function frames() {
  for (;;) {
    if (document.hidden) { await sleep(300); continue; }
    try {
      const wanted = cam, r = await fetch(url('/api/frame', {after: frameId}));
      if (r.status === 200) {
        const b = await createImageBitmap(await r.blob());
        if (wanted === cam) {
          if (pic.width !== b.width || pic.height !== b.height) {
            pic.width = over.width = b.width; pic.height = over.height = b.height;
            $('stage').style.aspectRatio = b.width + '/' + b.height;
          }
          pic.getContext('2d').drawImage(b, 0, 0);
          frameId = +r.headers.get('X-Frame-Id'); lastFrame = performance.now();
          shown.push(lastFrame); shown = shown.filter(t => lastFrame - t < 3000);
          draw();
        }
        b.close();
      } else if (!r.ok) await sleep(500);
    } catch (e) { await sleep(700); }
  }
}

function draw() {
  const g = over.getContext('2d'), w = over.width, h = over.height, k = w / Math.max(1, over.clientWidth), c = current();
  g.clearRect(0, 0, w, h);
  if (!c) return;
  g.font = 13 * k + 'px system-ui'; g.lineWidth = 2 * k;
  const label = (text, x, y, colour) => {
    const tw = g.measureText(text).width + 8 * k;
    x = Math.max(0, Math.min(x, w - tw)); y = Math.max(18 * k, y);
    g.fillStyle = 'rgba(10,12,14,.8)'; g.fillRect(x, y - 18 * k, tw, 18 * k); g.fillStyle = colour; g.fillText(text, x + 4 * k, y - 5 * k);
  };
  const r = c.result;
  const poly = (pts, colour, text, dash) => {
    if (!pts || pts.length < 2) return;
    g.save(); g.setLineDash(dash ? [6 * k, 4 * k] : []); g.strokeStyle = colour; g.beginPath();
    pts.forEach(([x, y]) => g.lineTo(x, y)); g.closePath(); g.stroke(); g.restore();
    if (text) label(text, pts[0][0], pts[0][1] + 18 * k, colour);
  };
  if (!raw && $('o-regions').checked && c.filter) for (const reg of c.filter.regions) if (reg.enabled)
    poly(reg.polygon.map(([u, v]) => [u * w, v * h]), reg.kind === 'robot' ? '#f08c4c' : '#c0c4c8', (reg.kind === 'robot' ? 'robot: ' : 'excluded: ') + reg.name, true);
  if (!raw && $('o-work').checked && c.workspace_px) poly(c.workspace_px, '#58c48a', 'workspace', false);
  if (!raw && r && r.width === w) r.detections.forEach((d, i) => {
    if (!d.accepted && !$('o-rejected').checked) return;
    const colour = !d.accepted ? '#8a9096' : i !== r.target ? '#4c9bf0' : r.stable ? '#58c48a' : '#f0b44c';
    if ($('o-masks').checked && d.mask) {
      g.beginPath(); d.mask.forEach(([x, y]) => g.lineTo(x, y)); g.closePath();
      g.globalAlpha = .35; g.fillStyle = colour; g.fill(); g.globalAlpha = 1;
    }
    if ($('o-boxes').checked && !(c.meta && c.meta.annotated)) {
      g.save(); if (!d.accepted) g.setLineDash([5 * k, 4 * k]);
      g.strokeStyle = colour; g.strokeRect(d.x1, d.y1, d.x2 - d.x1, d.y2 - d.y1); g.restore();
      label((i === r.target ? (r.stable ? 'stable ' : 'settling ') : '') + Math.round(d.conf * 100) + '%' +
            (d.accepted ? '' : ' rejected: ' + d.reasons.join(', ')), d.x1, d.y1, colour);
    }
  });
  if (!raw && $('o-calib').checked) for (const p of c.calibration.points) {
    g.strokeStyle = '#d58cf0'; g.beginPath(); g.arc(p.u, p.v, 6 * k, 0, 7); g.stroke();
    label(p.x_mm + ', ' + p.y_mm + ' mm', p.u + 8 * k, p.v, '#d58cf0');
  }
  if (!raw && $('o-cross').checked) {
    const [x, y] = mouse || [w / 2, h / 2];
    g.strokeStyle = 'rgba(255,255,255,.65)'; g.lineWidth = k;
    g.beginPath(); g.moveTo(x, 0); g.lineTo(x, h); g.moveTo(0, y); g.lineTo(w, y); g.stroke();
  }
}

function list(id, rows) {
  $(id).replaceChildren(...rows.flatMap(([k, v, cls]) => {
    const a = document.createElement('dt'), b = document.createElement('dd');
    a.textContent = k; b.textContent = v ?? '-'; if (cls) b.className = cls;
    return [a, b];
  }));
}
const level = (v, warn, bad) => v == null ? '' : v >= bad ? 'bad' : v >= warn ? 'warn' : '';
const ms = v => v == null ? '-' : Math.round(v) + ' ms';

function show() {
  const c = current(), s = state.system, r = c.result, m = c.meta || {}, cal = c.calibration;
  const waiting = c.error || (!c.frame_id ? 'Waiting for the first picture' : '');
  $('message').textContent = waiting;
  const src = c.source.kind + (m.annotated ? ' (boxes are part of the picture)' : '');
  $('status').textContent = c.running ? 'Live: ' + src : waiting; $('status').className = c.running ? 'good' : 'warn';
  const t = performance.now(), view = shown.filter(x => t - x < 3000);
  const d = c.detector, crop = m.crop;
  list('perception', [
    ['Camera', c.camera_fps + ' FPS'], ['In this browser', (view.length / 3).toFixed(1) + ' FPS'],
    ['Inference', d.on ? c.inference_fps + ' FPS' + (d.state === 'running' ? ' (limit ' + d.limit_fps + ')' : '') : 'off'],
    ['Detector', d.state, d.state.startsWith('failed') ? 'bad' : ''],
    ['Captured at', r ? new Date(r.time * 1000).toLocaleTimeString(undefined, {hour12: false}) + '.' + String(Math.floor(r.time * 1000) % 1000).padStart(3, '0') : '-'],
    ['Inference time', ms(r && r.infer_ms)], ['Capture to result', ms(r && r.result_age_ms)],
    ['Frame age', ms(c.frame_age_ms), level(c.frame_age_ms, 300, 1000)],
    ['Resolution', c.width ? c.width + ' × ' + c.height : '-'],
    ['Sensor area', crop ? (crop.full_view ? 'full view' : crop.sensor_percent + '% (cropped)') : 'unknown', crop && !crop.full_view ? 'warn' : ''],
    ['Approx. view', crop ? crop.view_deg.horizontal + '° H × ' + crop.view_deg.vertical + '° V' : 'unknown'],
    ['Exposure, gain', m.exposure_ms ? m.exposure_ms + ' ms, ' + m.gain : '-'],
    ['Calibration', cal.ok ? cal.source + ', ' + cal.holdout_rms_mm + ' mm check error' : cal.problem, cal.ok && cal.source === 'physical' ? 'good' : 'warn']]);
  const tg = r && r.target != null ? r.detections[r.target] : null, p = tg && tg.table;
  list('target', [
    ['Objects seen', r ? (r.filter ? r.filter.accepted + ' accepted of ' + r.filter.raw + ' raw' : r.detections.length) : '-'], ['Confidence', tg ? Math.round(tg.conf * 100) + '%' : '-'],
    ['Status', r ? r.target_status : 'no recent result', r && r.stable ? 'good' : ''],
    ['Centre', tg ? tg.centre.join(', ') + ' px' : '-'],
    ['Table position', !p ? '-' : p.problem ? (cal.ok ? p.problem : 'not calibrated') : p.x_mm + ', ' + p.y_mm + ' mm (±' + p.radius95_mm + ')']]);
  const th = s.throttled, now = th && th.now.length;
  list('system', [
    ['CPU', s.cpu_percent == null ? '-' : s.cpu_percent + '%', level(s.cpu_percent, 85, 97)],
    ['RAM', s.ram ? s.ram.used_mb + ' of ' + s.ram.total_mb + ' MB' : '-', s.ram && level(s.ram.percent, 80, 92)],
    ['Temperature', s.temp_c == null ? '-' : s.temp_c + ' °C', level(s.temp_c, 75, 80)],
    ['Disk free', s.disk ? s.disk.free_gb + ' of ' + s.disk.total_gb + ' GB' : '-', s.disk && level(s.disk.percent, 85, 95)],
    ['Throttling now', !th ? 'unknown' : now ? th.now.join(', ') : 'none', now ? 'bad' : ''],
    ['Since start-up', !th ? 'unknown' : th.since_boot.join(', ') || 'none', th && th.since_boot.length ? 'warn' : '']]);
  const rec = state.recording;
  $('rec').textContent = rec ? 'Stop (' + Math.ceil(rec.left_s) + ' s, ' + rec.frames + ' pictures)' : 'Record';
  $('rec').setAttribute('aria-pressed', !!rec);
  const q = c.requested, fixed = !q.size.length || !!rec;
  if (document.activeElement !== $('size')) $('size').value = q.size.join('x');
  if (document.activeElement !== $('fps')) $('fps').value = q.fps;
  $('size').disabled = $('fps').disabled = fixed; $('detect').checked = d.on;
  showFilter(c, r);
}

const RULES = {confidence: 'Confidence', size: 'Box size', region: 'Exclusion regions', robot: 'Robot self-mask',
               workspace: 'Workspace', temporal: 'Seen in several pictures'};
function showFilter(c, r) {
  const f = c.filter; if (!f) return;
  if (document.activeElement !== $('conf')) $('conf').value = f.min_confidence;
  $('conf-v').textContent = Math.round(f.min_confidence * 100) + '%';
  if ($('rules').children.length !== Object.keys(RULES).length) $('rules').replaceChildren(...Object.entries(RULES).map(([k, text]) => {
    const l = document.createElement('label'), i = document.createElement('input');
    i.type = 'checkbox'; i.id = 'rule-' + k; i.onchange = act(() => post('/api/filter', {enabled: {[k]: i.checked}}));
    l.append(i, text); return l;
  }));
  for (const k in RULES) $('rule-' + k).checked = f.enabled[k];
  const n = r && r.filter;
  $('fcount').textContent = n ? n.accepted + ' of ' + n.raw + ' detections accepted in the newest picture' : 'No recent result';
  list('reasons', n ? Object.keys(RULES).filter(k => n[k]).map(k => ['Rejected: ' + RULES[k].toLowerCase(), n[k]]) : []);
  if ($('tags').children.length === 0 && state.sample_tags) $('tags').replaceChildren(...Object.entries(state.sample_tags).map(([tag, meaning]) => {
    const b = document.createElement('button'); b.type = 'button'; b.textContent = tag.replace('_', ' '); b.title = meaning;
    b.onclick = act(async () => { $('saved').textContent = 'Saved sample ' + (await post('/api/sample', {tag, note: $('note').value})).file; });
    return b;
  }));
  $('tags').querySelectorAll('button').forEach(b => b.disabled = !state.dataset_root);
  $('fsave').disabled = !state.filter_file;
}

async function poll() {
  let hadRecording = false;
  for (;;) {
    try {
      const first = !state;
      state = await (await fetch('/api/state')).json();
      if (first) setup();
      show(); draw();
      if (hadRecording && !state.recording) files();
      hadRecording = !!state.recording;
    } catch (e) { $('status').textContent = 'No answer from the Pi. Is the SSH connection open?'; $('status').className = 'bad'; }
    await sleep(document.hidden ? 2000 : 250);
  }
}

function setup() {
  cam = state.cameras[0].name;
  const fill = (id, items) => $(id).replaceChildren(...items.map(v => new Option(v, v)));
  fill('cam', state.cameras.map(c => c.name)); $('cam').hidden = state.cameras.length < 2;
  fill('size', state.sizes.map(s => s.join('x'))); fill('fps', state.rates);
}

async function history() {
  for (;;) {
    try {
      if (cam && !document.hidden) {
        const h = await (await fetch(url('/api/history'))).json();
        const best = x => x.detections.reduce((a, d) => !a || d.conf > a.conf ? d : a, null);
        $('rows').replaceChildren(...h.slice(-40).reverse().map(x => {
          const tr = document.createElement('tr'), b = best(x);
          for (const v of [new Date(x.time * 1000).toLocaleTimeString(), x.frame_id, x.detections.length, b ? Math.round(b.conf * 100) + '%' : '-',
            b ? b.centre.join(', ') : '-', b && !b.table.problem ? b.table.x_mm + ', ' + b.table.y_mm : '-', ms(x.infer_ms), ms(x.result_age_ms)]) tr.insertCell().textContent = v;
          return tr;
        }));
        const c = $('chart'), g = c.getContext('2d'), n = 120; c.width = c.clientWidth * devicePixelRatio; c.height = 70 * devicePixelRatio;
        g.scale(devicePixelRatio, devicePixelRatio);
        const X = i => 34 + i * (c.clientWidth - 40) / (n - 1), Y = v => 62 - 54 * v;
        g.font = '11px system-ui'; g.fillStyle = '#98a1a9'; g.strokeStyle = '#2a2f34';
        for (const v of [0, .5, 1]) { g.fillText(v * 100 + '%', 0, Y(v) + 4); g.beginPath(); g.moveTo(34, Y(v)); g.lineTo(c.clientWidth, Y(v)); g.stroke(); }
        g.fillStyle = '#4c9bf0';
        h.forEach((x, i) => { const b = best(x); if (b) { g.beginPath(); g.arc(X(i + n - h.length), Y(b.conf), 2, 0, 7); g.fill(); } });
      }
    } catch (e) { /* poll() already reports a lost connection */ }
    await sleep(1000);
  }
}

async function files() {
  const f = await (await fetch('/api/files')).json(), link = (text, href, name) => {
    const a = document.createElement('a'); a.textContent = text; a.href = href; if (name) a.download = name; return a;
  };
  $('experiments').replaceChildren(...f.experiments.map(e => {
    const p = document.createElement('div'), m = e.measurements;
    p.append(e.name + (e.note ? ' "' + e.note + '"' : '') + ': ' + e.seconds + ' s, ' + e.frames + ' pictures, object seen in ' + m.with_detection + ' of ' + m.inferences + ' results' + (e.problem ? ' (stopped: ' + e.problem + ')' : '') + '  ',
      link('CSV', '/files/experiments/' + e.name + '/measurements.csv', e.name + '.csv'), '  ', link('Summary', '/files/experiments/' + e.name + '/summary.json', e.name + '.json'));
    return p;
  }));
  $('snapshots').replaceChildren(...f.snapshots.map(n => {
    const a = link('', '/files/snapshots/' + n), i = new Image(); i.src = '/files/snapshots/' + n; i.alt = 'Snapshot ' + n; i.loading = 'lazy'; a.target = '_blank'; a.append(i); return a;
  }));
  if (!f.experiments.length && !f.snapshots.length) $('experiments').textContent = 'Nothing saved yet.';
}

let asked = 0, query = 0;
over.addEventListener('mousemove', async e => {
  const b = over.getBoundingClientRect(), s = Math.min(b.width / over.width, b.height / over.height);
  const x = (e.clientX - b.left - (b.width - over.width * s) / 2) / s, y = (e.clientY - b.top - (b.height - over.height * s) / 2) / s;
  mouse = x >= 0 && y >= 0 && x < over.width && y < over.height ? [x, y] : null;
  draw();
  const c = current();
  if (!mouse || !c) return;
  const text = 'u ' + Math.floor(x) + ', v ' + Math.floor(y) + ' px';
  if (!c.calibration.ok) { $('pixel').textContent = text; return; }
  if (performance.now() - asked < 120) return;
  asked = performance.now();
  const mine = ++query;
  try {
    // Not named 'pixel': ad blockers stop such requests.
    const p = await (await fetch(url('/api/locate', {u: x, v: y}))).json();
    if (mine === query) $('pixel').textContent = text + (p.problem ? '  (' + p.problem + ')' : '  =  ' + p.x_mm + ', ' + p.y_mm + ' mm on the table');
  } catch (err) { $('pixel').textContent = text; }
});
over.addEventListener('mouseleave', () => { mouse = null; draw(); });
for (const id of ['o-boxes', 'o-masks', 'o-cross', 'o-calib', 'o-rejected', 'o-regions', 'o-work']) $(id).onchange = draw;
$('raw').onclick = () => { raw = !raw; $('raw').setAttribute('aria-pressed', raw); draw(); };
$('full').onclick = () => document.fullscreenElement ? document.exitFullscreen() : $('stage').requestFullscreen();
$('cam').onchange = e => { cam = e.target.value; frameId = 0; show(); };
const act = fn => async () => { try { await fn(); } catch (e) { $('saved').textContent = 'Not done: ' + e.message; } };
$('size').onchange = act(() => post('/api/view', {size: $('size').value.split('x').map(Number)}));
$('fps').onchange = act(() => post('/api/view', {fps: +$('fps').value}));
$('detect').onchange = act(() => post('/api/view', {detect: $('detect').checked}));
$('conf').onchange = act(() => post('/api/filter', {min_confidence: +$('conf').value}));
$('fsave').onclick = act(async () => { $('saved').textContent = 'Filter saved to ' + (await post('/api/filter/save')).file; });
$('snap').onclick = act(async () => { $('saved').textContent = 'Saved ' + (await post('/api/snapshot', {note: $('note').value})).file; files(); });
$('rec').onclick = act(async () => {
  if (state.recording) await post('/api/record/stop');
  else $('saved').textContent = 'Recording ' + (await post('/api/record', {seconds: +$('seconds').value, note: $('note').value})).name;
});
poll(); frames(); history(); files();
