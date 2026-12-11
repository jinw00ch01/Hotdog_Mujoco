// Hotdog 웹 HUD. 서버(hud 노드)가 /api/stream 으로 밀어 주는 상태를 받아 그린다. 바깥 라이브러리는 쓰지 않는다.
'use strict';

const $ = (id) => document.getElementById(id);
const FIRE = 0, SMOKE = 1, PERSON = 2;
const ACTIVE = 0, OUT = 1, GAVE_UP = 2;
const KIND = ['불', '연기', '사람'];
const KIND_COLOR = ['#ff6a3d', '#a3adba', '#5aa2ff'];
// 상태 번호 → 색 (hotdog::State 순서: 대기, 수색, 둘러보기, 접근, 소화, 계단, 복귀, 완료, 실패, 빠져나오기)
const STATE_CLASS = ['s-off', 's-search', 's-search', 's-approach', 's-fire', 's-stairs', 's-return', 's-done',
  's-fail', 's-recover'];
const DONE = 7, FAILED = 8, APPROACH = 3, EXTINGUISH = 4;
// 사건 번호 → 알림 색 (hotdog::EventType 순서)
const EVENT_CLASS = ['', '', 'ev-fire', 'ev-smoke', 'ev-person', 'ev-fire', 'ev-ok', 'ev-warn', 'ev-fire', 'ev-warn',
  'ev-ok', 'ev-stairs', 'ev-stairs', '', 'ev-ok', 'ev-warn', 'ev-warn', 'ev-warn', 'ev-warn', ''];
const EV_FLOOR_DONE = 10;
const WITH_ID = new Set([2, 3, 4, 5, 6, 7, 8, 19]);
const CAMERA_HFOV = 107.6 * Math.PI / 180;      // Body 카메라의 가로 시야각 (세로 75도, 16:9)

const S = {
  building: null,      // /api/building
  maps: {},            // 층 → 지도 그림 (canvas)
  loading: {},
  floor: 1,            // 지금 보고 있는 층
  follow: true,
  showLidar: true,
  showBoxes: true,
  cam: 'body',
  m: null,             // 가장 최근 상태
  events: [],
  trail: {},           // 층 → [x, y, x, y, ...]
  path: [],
  truth: null,
  floorsDone: new Set(),
  ping: null,          // 알림을 눌렀을 때 지도에 잠깐 그리는 표시
  dirty: true,
};

const text = (el, value) => { if (el.textContent !== value) el.textContent = value; };
const mmss = (t) => {
  const s = Math.max(0, Math.floor(t));
  const h = Math.floor(s / 3600), m = Math.floor((s % 3600) / 60);
  const two = (n) => String(n).padStart(2, '0');
  return h ? `${h}:${two(m)}:${two(s % 60)}` : `${two(m)}:${two(s % 60)}`;
};
const deg = (rad) => (rad * 180 / Math.PI);

// --- 건물 도면 ----------------------------------------------------------------
async function loadBuilding() {
  try {
    const b = await (await fetch('/api/building')).json();
    if (b.floors && b.floors.length) {
      S.building = b;
      b.byFloor = {};
      for (const f of b.floors) b.byFloor[f.floor] = f;
      $('nomap').hidden = true;
      buildTabs();
      buildFloors();
      showFloor(S.m && S.m.pose ? S.m.pose.floor : 1, true);
      if (S.m) apply(S.m);          // 도면보다 먼저 와 있던 상태를 다시 그린다 (층 수, 층별 현황)
      return;
    }
  } catch (e) { /* 서버가 아직 준비 중 */ }
  setTimeout(loadBuilding, 1000);
}

async function loadMap(floor) {
  if (S.maps[floor] || S.loading[floor]) return;
  S.loading[floor] = true;
  try {
    const f = S.building.byFloor[floor];
    const cells = new Uint8Array(await (await fetch(`/api/map/${floor}.bin`)).arrayBuffer());
    const c = document.createElement('canvas');
    c.width = f.w; c.height = f.h;
    const g = c.getContext('2d');
    const img = g.createImageData(f.w, f.h);
    for (let iy = 0; iy < f.h; iy++) {
      for (let ix = 0; ix < f.w; ix++) {
        const v = cells[iy * f.w + ix];
        const o = ((f.h - 1 - iy) * f.w + ix) * 4;        // 격자는 아래 줄부터, 그림은 위 줄부터
        const rgb = v & 2 ? [148, 163, 184] : v & 1 ? [62, 78, 100] : [21, 28, 38];
        img.data[o] = rgb[0]; img.data[o + 1] = rgb[1]; img.data[o + 2] = rgb[2]; img.data[o + 3] = 255;
      }
    }
    g.putImageData(img, 0, 0);
    S.maps[floor] = c;
    S.dirty = true;
  } catch (e) { /* 다음에 다시 */ }
  S.loading[floor] = false;
}

function buildTabs() {
  const tabs = $('tabs');
  tabs.replaceChildren();
  for (const f of S.building.floors) {
    const b = document.createElement('button');
    b.type = 'button';
    b.dataset.floor = f.floor;
    b.textContent = f.floor;
    b.title = `${f.floor}층`;
    b.setAttribute('role', 'tab');
    b.addEventListener('click', () => {
      S.follow = false;
      $('follow').checked = false;
      showFloor(f.floor);
    });
    tabs.appendChild(b);
  }
}

function showFloor(floor, force) {
  if (!S.building || !S.building.byFloor[floor]) return;
  if (floor === S.floor && !force) return;
  S.floor = floor;
  loadMap(floor);
  S.dirty = true;
  updateTabs();
}

function updateTabs() {
  const here = S.m && S.m.pose ? S.m.pose.floor : 0;
  const objects = S.m ? S.m.objects : [];
  for (const b of $('tabs').children) {
    const f = Number(b.dataset.floor);
    b.classList.toggle('on', f === S.floor);
    b.classList.toggle('here', f === here);
    b.setAttribute('aria-selected', f === S.floor ? 'true' : 'false');
    const fires = objects.filter((o) => o.kind === FIRE && o.floor === f);
    let pip = b.querySelector('.pip');
    if (fires.length) {
      if (!pip) { pip = document.createElement('i'); pip.className = 'pip'; b.appendChild(pip); }
      pip.classList.toggle('out', fires.every((o) => o.status !== ACTIVE));
    } else if (pip) {
      pip.remove();
    }
  }
}

// --- 지도 그리기 --------------------------------------------------------------
const mapCanvas = $('map');
const mapCtx = mapCanvas.getContext('2d');

function fitCanvas(canvas) {
  const r = canvas.getBoundingClientRect();
  const dpr = window.devicePixelRatio || 1;
  const w = Math.max(1, Math.round(r.width * dpr)), h = Math.max(1, Math.round(r.height * dpr));
  if (canvas.width !== w || canvas.height !== h) { canvas.width = w; canvas.height = h; }
  return { w: r.width, h: r.height, dpr };
}

function drawMap() {
  const { w, h, dpr } = fitCanvas(mapCanvas);
  const g = mapCtx;
  g.setTransform(dpr, 0, 0, dpr, 0, 0);
  g.clearRect(0, 0, w, h);
  const b = S.building;
  if (!b) return;
  const f = b.byFloor[S.floor];
  const W = f.w * f.res, H = f.h * f.res;
  const pad = 10;
  const s = Math.min((w - 2 * pad) / W, (h - 2 * pad) / H);
  const ox = (w - W * s) / 2, oy = (h - H * s) / 2;
  const X = (x) => ox + (x - f.x0) * s;
  const Y = (y) => oy + (f.y0 + H - y) * s;
  const m = S.m;

  const img = S.maps[S.floor];
  if (img) {
    g.imageSmoothingEnabled = false;
    g.drawImage(img, ox, oy, W * s, H * s);
  }

  g.font = '11px system-ui, sans-serif';
  g.textAlign = 'center';
  g.textBaseline = 'middle';
  g.save();
  g.beginPath();
  g.rect(ox, oy, W * s, H * s);      // 지도 밖으로는 그리지 않는다 (멀리 맞은 라이다 점, 시야 부채꼴)
  g.clip();

  // 계단과 출입구
  const st = b.stairs;
  g.fillStyle = '#b794f6';
  g.fillText('계단', X((st[1][0] + st[2][0]) / 2), Y((st[1][1] + st[2][1]) / 2));
  if (S.floor === 1) {
    g.fillStyle = '#5eead4';
    g.fillText('출입구', X(b.home[0]), Y(b.home[1]) + 14);
    g.beginPath(); g.arc(X(b.home[0]), Y(b.home[1]), 3, 0, 7); g.fill();
  }

  // 살필 곳
  g.strokeStyle = '#64748b';
  g.lineWidth = 1.5;
  for (const [x, y] of f.viewpoints) {
    g.beginPath(); g.arc(X(x), Y(y), 5, 0, 7); g.stroke();
  }

  // 지나온 길
  const trail = S.trail[S.floor];
  if (trail && trail.length >= 4) {
    g.strokeStyle = '#3b6ea8';
    g.lineWidth = 2;
    g.lineJoin = 'round';
    g.beginPath();
    g.moveTo(X(trail[0]), Y(trail[1]));
    for (let i = 2; i < trail.length; i += 2) {
      // 층을 떠났다가 돌아온 자리는 잇지 않는다
      if (Math.hypot(trail[i] - trail[i - 2], trail[i + 1] - trail[i - 1]) > 1.5) g.moveTo(X(trail[i]), Y(trail[i + 1]));
      else g.lineTo(X(trail[i]), Y(trail[i + 1]));
    }
    g.stroke();
  }

  const here = m && m.pose && m.pose.floor === S.floor;

  // 갈 길
  if (here && S.path.length >= 4) {
    g.strokeStyle = '#38bdf8';
    g.lineWidth = 2;
    g.setLineDash([6, 5]);
    g.beginPath();
    g.moveTo(X(S.path[0]), Y(S.path[1]));
    for (let i = 2; i < S.path.length; i += 2) g.lineTo(X(S.path[i]), Y(S.path[i + 1]));
    g.stroke();
    g.setLineDash([]);
  }

  // 라이다
  if (here && S.showLidar && m.scan && m.scan.floor === S.floor) {
    g.fillStyle = '#22d3ee';
    const p = m.scan.pts;
    for (let i = 0; i < p.length; i += 2) g.fillRect(X(p[i]) - 1, Y(p[i + 1]) - 1, 2, 2);
  }

  // 찾은 것들: 연기 → 불 → 사람 순으로 겹쳐 그린다
  const objects = m ? m.objects.filter((o) => o.floor === S.floor) : [];
  for (const o of objects.filter((o) => o.kind === SMOKE)) {
    g.fillStyle = '#a3adba22';
    g.strokeStyle = '#a3adba99';
    g.lineWidth = 1;
    g.setLineDash([4, 4]);
    g.beginPath(); g.arc(X(o.x), Y(o.y), Math.max(o.size, 0.5) * s, 0, 7); g.fill(); g.stroke();
    g.setLineDash([]);
  }
  const target = m && m.status ? m.status.target : -1;
  for (const o of objects.filter((o) => o.kind === FIRE)) {
    const r = Math.max(Math.max(o.size, 0.3) * s, 7);
    const x = X(o.x), y = Y(o.y);
    if (o.status === ACTIVE) {
      const glow = g.createRadialGradient(x, y, 0, x, y, r * 2.2);
      glow.addColorStop(0, '#ff6a3d88'); glow.addColorStop(1, '#ff6a3d00');
      g.fillStyle = glow;
      g.beginPath(); g.arc(x, y, r * 2.2, 0, 7); g.fill();
      g.fillStyle = '#ff6a3d';
      g.beginPath(); g.arc(x, y, r, 0, 7); g.fill();
      g.fillStyle = '#ffd166';
      g.beginPath(); g.arc(x, y, r * 0.45, 0, 7); g.fill();
    } else if (o.status === OUT) {
      g.fillStyle = '#334155'; g.strokeStyle = '#94a3b8'; g.lineWidth = 1.5;
      g.beginPath(); g.arc(x, y, r, 0, 7); g.fill(); g.stroke();
      g.strokeStyle = '#6ee7b7'; g.lineWidth = 2;
      g.beginPath(); g.moveTo(x - r * 0.45, y); g.lineTo(x - r * 0.1, y + r * 0.35); g.lineTo(x + r * 0.5, y - r * 0.35);
      g.stroke();
    } else {
      g.strokeStyle = '#f87171'; g.lineWidth = 2.5;
      g.beginPath(); g.arc(x, y, r, 0, 7); g.stroke();
    }
    if (o.id === target) {
      g.strokeStyle = '#fff'; g.lineWidth = 1.5;
      g.setLineDash([3, 3]);
      g.beginPath(); g.arc(x, y, r + 5, 0, 7); g.stroke();
      g.setLineDash([]);
    }
    g.fillStyle = '#e7edf4';
    g.fillText(`#${o.id}`, x, y - r - 9);
  }
  for (const o of objects.filter((o) => o.kind === PERSON)) {
    const x = X(o.x), y = Y(o.y);
    g.fillStyle = '#5aa2ff'; g.strokeStyle = '#0a0e13'; g.lineWidth = 2;
    g.beginPath(); g.arc(x, y, 7, 0, 7); g.fill(); g.stroke();
    g.fillStyle = '#04121c';
    g.beginPath(); g.arc(x, y - 2, 2.2, 0, 7); g.fill();                 // 머리
    g.beginPath(); g.arc(x, y + 5.5, 4, Math.PI, 0); g.fill();           // 어깨
    g.fillStyle = '#a9cbff';
    g.fillText(`사람 #${o.id}`, x, y - 16);
  }

  // 로봇
  if (here) {
    const p = m.pose, x = X(p.x), y = Y(p.y);
    // 카메라 시야
    g.fillStyle = '#38bdf81c';
    g.beginPath();
    g.moveTo(x, y);
    g.arc(x, y, 3.5 * s, -(p.yaw + CAMERA_HFOV / 2), -(p.yaw - CAMERA_HFOV / 2));
    g.closePath(); g.fill();
    // 물줄기
    if (m.cannon && m.cannon.spray) {
      const a = p.yaw + m.cannon.pan;
      g.strokeStyle = '#7dd3fc'; g.lineWidth = 3; g.lineCap = 'round';
      g.beginPath(); g.moveTo(x, y); g.lineTo(x + Math.cos(a) * 2.3 * s, y - Math.sin(a) * 2.3 * s); g.stroke();
      g.lineCap = 'butt';
    }
    g.save();
    g.translate(x, y);
    g.rotate(-p.yaw);
    const L = Math.max(0.36 * s, 9), Wd = Math.max(0.17 * s, 5);
    g.fillStyle = '#f8fafc'; g.strokeStyle = '#0a0e13'; g.lineWidth = 1.5;
    g.beginPath();
    g.moveTo(L, 0); g.lineTo(-L * 0.8, -Wd); g.lineTo(-L * 0.5, 0); g.lineTo(-L * 0.8, Wd);
    g.closePath(); g.fill(); g.stroke();
    g.restore();
  }

  // 알림을 눌렀을 때의 표시
  if (S.ping && S.ping.floor === S.floor) {
    const age = (performance.now() - S.ping.t0) / 1000;
    if (age < 3) {
      g.strokeStyle = `rgba(255,255,255,${1 - age / 3})`;
      g.lineWidth = 2;
      g.beginPath(); g.arc(X(S.ping.x), Y(S.ping.y), 10 + 14 * (age % 1), 0, 7); g.stroke();
      S.dirty = true;
    } else {
      S.ping = null;
    }
  }

  g.restore();

  // 축척과 층 이름
  g.fillStyle = '#8a97a8'; g.strokeStyle = '#8a97a8'; g.lineWidth = 1.5;
  const bx = ox + 8, by = oy + H * s - 10;
  g.beginPath(); g.moveTo(bx, by - 4); g.lineTo(bx, by); g.lineTo(bx + 5 * s, by); g.lineTo(bx + 5 * s, by - 4); g.stroke();
  g.textAlign = 'left';
  g.fillText('5 m', bx + 5 * s + 6, by - 2);
  g.font = '600 13px system-ui, sans-serif';
  g.fillStyle = '#e7edf4';
  g.fillText(`${S.floor}층`, ox + 8, oy + 14);
}

// --- 카메라 -------------------------------------------------------------------
const overlay = $('overlay');
const overlayCtx = overlay.getContext('2d');
let camShown = null;

function updateCamera(m) {
  const img = $('cam');
  if (camShown !== S.cam) {
    if (m.cameras.includes(S.cam)) {
      img.src = `/stream/${S.cam}.mjpg`;
      img.hidden = false;
      camShown = S.cam;
    } else {
      img.hidden = true;
      img.removeAttribute('src');
      camShown = null;
    }
  }
  $('nocam').hidden = camShown === S.cam;

  const { w, h, dpr } = fitCanvas(overlay);
  const g = overlayCtx;
  g.setTransform(dpr, 0, 0, dpr, 0, 0);
  g.clearRect(0, 0, w, h);
  const seen = $('seen');
  const det = S.cam === 'body' ? m.det : null;
  const chips = [];
  if (det) {
    const items = [...det.items].sort((a, b) => b.dist - a.dist);
    const k = det.w ? Math.min(w / det.w, h / det.h) : 0;
    const dx = (w - det.w * k) / 2, dy = (h - det.h * k) / 2;
    g.font = '600 12px system-ui, sans-serif';
    g.textBaseline = 'top';
    for (const d of items) {
      const color = KIND_COLOR[d.kind];
      chips.push([`${KIND[d.kind]} ${d.dist ? d.dist.toFixed(1) + ' m' : ''}`.trim(), color]);
      if (!S.showBoxes || !k || d.box[2] <= d.box[0]) continue;
      const x0 = dx + d.box[0] * k, y0 = dy + d.box[1] * k, bw = (d.box[2] - d.box[0]) * k, bh = (d.box[3] - d.box[1]) * k;
      g.strokeStyle = color; g.lineWidth = 2;
      g.strokeRect(x0, y0, bw, bh);
      const label = `${KIND[d.kind]} ${d.dist.toFixed(1)} m`;
      const tw = g.measureText(label).width + 8;
      const ty = d.kind === SMOKE ? y0 : (y0 >= 17 ? y0 - 17 : y0 + bh);   // 연기 상자는 커서 이름을 안쪽에 단다
      g.fillStyle = color;
      g.fillRect(x0 - 1, ty, tw, 17);
      g.fillStyle = '#04121c';
      g.fillText(label, x0 + 3, ty + 2);
    }
  }
  const key = chips.map((c) => c[0]).join('|');
  if (seen.dataset.key !== key) {
    seen.dataset.key = key;
    seen.replaceChildren(...chips.reverse().map(([label, color]) => {
      const el = document.createElement('span');
      el.textContent = label;
      el.style.color = color;
      el.style.borderColor = color;
      return el;
    }));
  }
}

// --- 글자로 보여 주는 것들 -----------------------------------------------------
function updateHeader(m) {
  const st = m.status;
  const el = $('state');
  let label = '대기', cls = 's-off';
  if (!m.sim) { label = '시뮬레이터 없음'; }
  else if (!st) { label = '임무 노드 없음'; }
  else if (st.paused && st.state !== DONE && st.state !== FAILED) { label = '일시정지'; cls = 's-paused'; }
  else { label = st.label; cls = STATE_CLASS[st.state] || 's-off'; }
  text(el, label);
  if (el.className !== `state ${cls}`) el.className = `state ${cls}`;
  const floors = S.building ? S.building.floors.length : 0;
  text($('floor'), m.pose ? `${m.pose.floor}층${floors ? ' / ' + floors + '층' : ''}` : '–');
  text($('clock'), mmss(m.t));
  text($('dist'), `${m.dist.toFixed(0)} m`);
  text($('rate'), m.sim && m.rate > 0 ? `x${m.rate.toFixed(1)}` : '–');
  $('link-sim').classList.toggle('on', m.sim);
  $('link-sim').classList.toggle('off', !m.sim);
  $('link-mission').classList.toggle('on', m.mission);
  $('link-mission').classList.toggle('off', !m.mission);

  const b = $('toggle');
  const over = st && (st.state === DONE || st.state === FAILED);
  let action = 'pause', caption = '일시정지';
  if (!st || !st.started) { action = 'start'; caption = '임무 시작'; }
  else if (st.paused) { action = 'resume'; caption = '계속'; }
  text(b, caption);
  b.dataset.action = action;
  b.disabled = !m.mission || over;
  b.classList.toggle('go', action !== 'pause' && !b.disabled);
}

function updateSensors(m) {
  const p = m.pose;
  text($('s-speed'), p ? p.v.toFixed(2) : '–');
  text($('s-turn'), p ? deg(p.w).toFixed(0) : '–');
  text($('s-tilt'), p ? `${deg(p.roll).toFixed(1)} · ${deg(p.pitch).toFixed(1)}` : '–');
  text($('s-near'), m.scan && m.scan.min != null ? m.scan.min.toFixed(2) : '–');
  const c = m.cannon;
  // 틸트는 아래쪽이 + 라서 부호를 뒤집어 "위로 몇 도" 로 보여 준다
  text($('s-cannon'), c ? `${deg(c.pan).toFixed(0)} · ${(-deg(c.tilt)).toFixed(0)}` : '–');
  $('s-spray').classList.toggle('on', !!(c && c.spray));
  const st = m.status;
  text($('s-vp'), st && st.vp_total ? `${st.vp_done} / ${st.vp_total}` : '–');
  $('s-vpbar').style.width = st && st.vp_total ? `${100 * st.vp_done / st.vp_total}%` : '0%';
}

function buildFloors() {
  const box = $('floors');
  box.replaceChildren();
  for (const f of [...S.building.floors].reverse()) {
    const row = document.createElement('div');
    row.className = 'frow';
    row.dataset.floor = f.floor;
    row.innerHTML = '<b></b><span class="marks"></span><em></em>';
    row.firstChild.textContent = `${f.floor}층`;
    row.addEventListener('click', () => {
      S.follow = false;
      $('follow').checked = false;
      showFloor(f.floor);
    });
    box.appendChild(row);
  }
}

function truthFire(o) {
  // 임무가 찾은 불과 가장 가까운 시뮬레이터의 불 (같은 층, 1.5 m 안)
  if (!S.truth) return null;
  let best = null, bd = 1.5;
  for (const f of S.truth.fires) {
    if (f.floor !== o.floor) continue;
    const d = Math.hypot(f.x - o.x, f.y - o.y);
    if (d < bd) { bd = d; best = f; }
  }
  return best;
}

function updateFire(m) {
  const objects = m.objects;
  const fires = objects.filter((o) => o.kind === FIRE);
  text($('n-fire'), String(fires.length));
  text($('n-out'), String(fires.filter((o) => o.status === OUT).length));
  text($('n-person'), String(objects.filter((o) => o.kind === PERSON).length));
  text($('n-smoke'), String(objects.filter((o) => o.kind === SMOKE).length));

  const st = m.status;
  const target = st && st.target >= 0 ? fires.find((o) => o.id === st.target) : null;
  $('target').hidden = !target;
  if (target) {
    const p = m.pose;
    const d = p ? Math.hypot(target.x - p.x, target.y - p.y) : 0;
    text($('t-name'), `${st.state === EXTINGUISH ? '끄는 중' : '다가가는 중'}: 불 #${target.id}`);
    text($('t-info'), `${target.floor}층 · ${d.toFixed(1)} m`);
    const t = truthFire(target);
    $('t-hp').style.width = t ? `${t.hp}%` : '100%';
    text($('t-note'), t ? `불의 세기 ${t.hp.toFixed(0)}% (시뮬레이터가 아는 값)` : '');
  }

  for (const row of $('floors').children) {
    const f = Number(row.dataset.floor);
    const here = st && st.started && st.floor === f && st.state !== DONE;
    const done = S.floorsDone.has(f);
    row.classList.toggle('cur', !!here);
    row.classList.toggle('done', done && !here);
    const marks = objects.filter((o) => o.floor === f)
      .sort((a, b) => a.kind - b.kind || a.id - b.id)
      .map((o) => (o.kind === FIRE ? (o.status === ACTIVE ? 'fire' : o.status === OUT ? 'out' : 'gaveup')
        : o.kind === PERSON ? 'person' : 'smoke'));
    const key = marks.join(',');
    const box = row.children[1];
    if (box.dataset.key !== key) {
      box.dataset.key = key;
      box.replaceChildren(...marks.map((c) => {
        const i = document.createElement('i');
        i.className = `m ${c}`;
        i.title = { fire: '타고 있는 불', out: '꺼진 불', gaveup: '끄지 못한 불', person: '사람', smoke: '연기' }[c];
        return i;
      }));
    }
    text(row.children[2], here ? (st.state === 5 ? '이동 중' : '수색 중') : done ? '수색 끝' : '');
  }

  const t = S.truth;
  text($('truth'), t ? `시뮬레이터가 아는 정답: 불 ${t.fires.length}곳 가운데 ${t.fires.filter((f) => !f.burning).length}곳 꺼짐, `
    + `사람 ${t.people.length}명` : '');
}

function addEvents(list, fresh) {
  const feed = $('alerts');
  for (const e of list) {
    S.events.push(e);
    if (e.type === EV_FLOOR_DONE) S.floorsDone.add(e.floor);
    const li = document.createElement('li');
    li.className = `${EVENT_CLASS[e.type] || ''}${fresh ? ' new' : ''}`;
    const time = document.createElement('time');
    time.textContent = mmss(e.t);
    const fl = document.createElement('span');
    fl.className = 'fl';
    fl.textContent = `${e.floor}층`;
    const tx = document.createElement('span');
    tx.className = 'tx';
    tx.textContent = WITH_ID.has(e.type) ? `${e.text} #${e.id}` : e.text;
    li.append(time, fl, tx);
    li.title = '누르면 지도에서 그 자리를 보여 줍니다';
    li.addEventListener('click', () => {
      S.follow = false;
      $('follow').checked = false;
      S.ping = { floor: e.floor, x: e.x, y: e.y, t0: performance.now() };
      showFloor(e.floor, true);
    });
    feed.prepend(li);
  }
  while (feed.children.length > 300) feed.lastChild.remove();
  $('noalerts').hidden = S.events.length > 0;
  text($('alert-count'), `${S.events.length}건`);
}

// --- 상태 받기 ----------------------------------------------------------------
function apply(m) {
  const first = S.m === null;
  if (m.reset) {
    S.events = []; S.trail = {}; S.floorsDone = new Set();
    $('alerts').replaceChildren();
  }
  S.m = m;
  if (m.trail) {
    S.trail = {};
    for (const [k, v] of Object.entries(m.trail)) S.trail[Number(k)] = v;
    delete m.trail;
  } else if (m.pose) {
    const t = S.trail[m.pose.floor] || (S.trail[m.pose.floor] = []);
    const n = t.length;
    if (!n || Math.hypot(m.pose.x - t[n - 2], m.pose.y - t[n - 1]) >= 0.15) t.push(m.pose.x, m.pose.y);
  }
  if ('path' in m) S.path = m.path || [];
  if ('truth' in m) S.truth = m.truth;
  if (m.events) {
    addEvents(m.events, !first && !m.reset && m.events.length < 20);
    delete m.events;               // 같은 상태를 다시 그릴 때 두 번 넣지 않게
  }
  delete m.reset;
  if (S.follow && m.pose && m.pose.floor !== S.floor) showFloor(m.pose.floor);
  updateHeader(m);
  updateSensors(m);
  updateFire(m);
  updateTabs();
  updateCamera(m);
  S.dirty = true;
}

function connect() {
  const es = new EventSource('/api/stream');
  es.onmessage = (e) => apply(JSON.parse(e.data));
  es.onerror = () => {
    const el = $('state');
    text(el, 'HUD 서버와 끊김');
    el.className = 'state s-fail';
    $('link-sim').classList.remove('on');
    $('link-mission').classList.remove('on');
    $('toggle').disabled = true;
  };
}

function frame() {
  if (S.dirty) {
    S.dirty = false;
    drawMap();
  }
  requestAnimationFrame(frame);
}

// --- 단추 ---------------------------------------------------------------------
$('follow').addEventListener('change', (e) => {
  S.follow = e.target.checked;
  if (S.follow && S.m && S.m.pose) showFloor(S.m.pose.floor);
});
$('lidar').addEventListener('change', (e) => { S.showLidar = e.target.checked; S.dirty = true; });
$('boxes').addEventListener('change', (e) => { S.showBoxes = e.target.checked; if (S.m) updateCamera(S.m); });
for (const b of document.querySelectorAll('.seg button')) {
  b.addEventListener('click', () => {
    S.cam = b.dataset.cam;
    for (const o of document.querySelectorAll('.seg button')) o.classList.toggle('on', o === b);
    if (S.m) updateCamera(S.m);
  });
}
$('toggle').addEventListener('click', async () => {
  const b = $('toggle');
  b.disabled = true;
  try {
    await fetch('/api/command', {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify({ command: b.dataset.action }),
    });
  } catch (e) { /* 다음 상태 갱신에서 단추가 되살아난다 */ }
});
new ResizeObserver(() => { S.dirty = true; if (S.m) updateCamera(S.m); }).observe(document.querySelector('.map-wrap'));
window.addEventListener('resize', () => { S.dirty = true; });

loadBuilding();
connect();
requestAnimationFrame(frame);
