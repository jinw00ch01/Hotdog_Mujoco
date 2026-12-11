// Hotdog 웹 HUD. 서버(hud 노드)가 /api/stream 으로 밀어 주는 상태를 받아 그린다. 바깥 라이브러리는 쓰지 않는다.
// 맨 위의 단추(드론, Hotdog1, Hotdog2)로 보는 대상을 고른다: 지도가 따라가는 것, 카메라, 센서, 상태가 그 대상의 것이 된다.
'use strict';

const $ = (id) => document.getElementById(id);
const FIRE = 0, SMOKE = 1, PERSON = 2;
const ACTIVE = 0, OUT = 1;
const KIND = ['불', '연기', '사람'];
const KIND_COLOR = ['#ff6a3d', '#a3adba', '#5aa2ff'];
// 상태 번호 → 색 (hotdog::State 순서: 대기, 수색, 둘러보기, 접근, 소화, 계단, 복귀, 완료, 실패, 빠져나오기)
const STATE_CLASS = ['s-off', 's-search', 's-search', 's-approach', 's-fire', 's-stairs', 's-return', 's-done',
  's-fail', 's-recover'];
// 드론 (hotdog::ScoutState 순서: 대기, 이륙, 상승, 옥상, 하강, 지켜봄)
const SCOUT_CLASS = ['s-off', 's-stairs', 's-search', 's-search', 's-search', 's-return'];
const DONE = 7, FAILED = 8, EXTINGUISH = 4, STAIRS = 5;
// 사건 번호 → 알림 색 (hotdog::EventType 순서. 100 부터는 드론의 hotdog::ScoutEventType)
const EVENT_CLASS = {
  2: 'ev-fire', 3: 'ev-smoke', 4: 'ev-person', 5: 'ev-fire', 6: 'ev-ok', 7: 'ev-warn', 8: 'ev-fire', 9: 'ev-warn',
  10: 'ev-ok', 11: 'ev-stairs', 12: 'ev-stairs', 14: 'ev-ok', 15: 'ev-warn', 16: 'ev-warn', 17: 'ev-warn',
  18: 'ev-warn', 21: 'ev-ok', 23: 'ev-warn',
  101: 'ev-fire', 102: 'ev-smoke', 103: 'ev-person', 104: 'ev-smoke', 105: 'ev-fire', 106: 'ev-ok',
};
const EV_FLOOR_DONE = 10;
const WITH_ID = new Set([2, 3, 4, 5, 6, 7, 8, 19, 21, 23]);
const CAMERA_HFOV = 107.6 * Math.PI / 180;      // Body 카메라의 가로 시야각 (세로 75도, 16:9)
const CAMERA_NAME = { body: 'Body', chase: '추적', front: '앞', down: '아래' };
const BOXED = new Set(['body', 'front']);       // 감지 상자가 이 카메라의 그림 위에 놓인다
const UNIT_COLOR = { drone: '#e879f9', hotdog1: '#38bdf8', hotdog2: '#a3e635' };
const colorOf = (key) => UNIT_COLOR[key] || '#f8fafc';
const shortOf = (key) => (key === 'drone' ? '드론' : key.replace('hotdog', 'H'));

const S = {
  building: null,      // /api/building
  maps: {},            // 층 → 지도 그림 (canvas)
  loading: {},
  floor: 1,            // 지금 보고 있는 층
  unit: (location.hash || '').slice(1) || 'drone',      // 보는 대상: drone, hotdog1, hotdog2
  cams: {},            // 대상 → 고른 카메라
  follow: true,
  showLidar: true,
  showBoxes: true,
  showSightings: true,
  onlyMine: false,
  m: null,             // 가장 최근 상태
  events: [],
  pending: [],         // 건물 도면이 오기 전에 받아 둔 알림
  hp0: {},             // 불 이름 → 처음 본 세기 (정답에서)
  trail: {},           // 로봇 → 층 → [x, y, x, y, ...]
  paths: {},           // 로봇 → [x, y, ...]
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
const topFloor = () => (S.building ? S.building.top : 0);
const floorName = (f) => (topFloor() && f > topFloor() ? '옥상' : `${f}층`);
const units = () => (S.m ? S.m.units : {});
const robots = () => Object.entries(units()).filter(([, u]) => u.kind === 'robot');
const selected = () => units()[S.unit] || null;
// 그 대상이 있는 층 가운데 지도가 있는 층 (드론이 옥상 높이에 있으면 꼭대기 층)
const mapFloorOf = (u) => (u && u.pose ? Math.min(u.pose.floor, topFloor() || u.pose.floor) : 0);

// --- 건물 도면 ----------------------------------------------------------------
async function loadBuilding() {
  try {
    const b = await (await fetch('/api/building')).json();
    if (b.floors && b.floors.length) {
      S.building = b;
      b.byFloor = {};
      for (const f of b.floors) b.byFloor[f.floor] = f;
      b.top = Math.max(...b.floors.map((f) => f.floor));
      if (!b.units.some((u) => u.key === S.unit)) S.unit = b.units[0].key;
      for (const u of b.units) if (!S.cams[u.key]) S.cams[u.key] = u.cameras[0];
      $('nomap').hidden = true;
      buildUnits();
      buildCams();
      buildTabs();
      buildFloors();
      showFloor(mapFloorOf(selected()) || 1, true);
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

function stopFollowing() {
  S.follow = false;
  $('follow').checked = false;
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
    b.addEventListener('click', () => { stopFollowing(); showFloor(f.floor); });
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
  const here = mapFloorOf(selected());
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

// --- 보는 대상 ----------------------------------------------------------------
function buildUnits() {
  const box = $('units');
  box.replaceChildren();
  for (const u of S.building.units) {
    const b = document.createElement('button');
    b.type = 'button';
    b.dataset.unit = u.key;
    b.setAttribute('role', 'tab');
    b.innerHTML = '<b></b><span>연결 중</span>';
    b.firstChild.textContent = u.name;
    b.title = `${u.name} 을(를) 봅니다: 지도, 카메라, 센서, 상태`;
    b.addEventListener('click', () => selectUnit(u.key));
    box.appendChild(b);
  }
}

function selectUnit(key) {
  if (key === S.unit) return;
  S.unit = key;
  history.replaceState(null, '', `#${key}`);
  buildCams();
  filterAlerts();
  if (S.m) {
    if (S.follow) showFloor(mapFloorOf(selected()) || S.floor);
    render(S.m);
  }
}

function buildCams() {
  const info = S.building.units.find((u) => u.key === S.unit);
  const box = $('cams');
  box.replaceChildren();
  for (const cam of info.cameras) {
    const b = document.createElement('button');
    b.type = 'button';
    b.dataset.cam = cam;
    b.textContent = CAMERA_NAME[cam] || cam;
    b.classList.toggle('on', cam === S.cams[S.unit]);
    b.addEventListener('click', () => {
      S.cams[S.unit] = cam;
      for (const o of box.children) o.classList.toggle('on', o === b);
      if (S.m) updateCamera(S.m);
    });
    box.appendChild(b);
  }
  const tag = $('cam-unit');
  tag.dataset.unit = S.unit;
  text(tag, info.name);
}

// 그 대상의 상태를 한마디로: [글, 색]
function stateOf(u) {
  if (!u || !u.alive) return ['연결 없음', 's-off'];
  const st = u.status;
  if (!u.node || !st) return [u.kind === 'drone' ? '정찰 노드 없음' : '임무 노드 없음', 's-off'];
  if (u.kind === 'drone') {
    if (st.paused && st.started) return ['일시정지', 's-paused'];
    if (!st.started) return [st.scout ? '대기' : '정찰 안 함', 's-off'];
    return [st.label, SCOUT_CLASS[st.state] || 's-off'];
  }
  if (st.paused && st.state !== DONE && st.state !== FAILED) return ['일시정지', 's-paused'];
  if (!st.started) return ['대기', 's-off'];
  return [st.label, STATE_CLASS[st.state] || 's-off'];
}

function updateUnits(m) {
  for (const b of $('units').children) {
    const key = b.dataset.unit;
    const u = m.units[key];
    b.classList.toggle('on', key === S.unit);
    b.classList.toggle('alive', !!(u && u.alive));
    b.setAttribute('aria-selected', key === S.unit ? 'true' : 'false');
    const [label] = stateOf(u);
    text(b.lastChild, u && u.pose && u.alive ? `${label} · ${floorName(u.pose.floor)}` : label);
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
  const pad = 22;                      // 건물 밖을 도는 드론을 그릴 자리를 남긴다
  const s = Math.min((w - 2 * pad) / W, (h - 2 * pad) / H);
  const ox = (w - W * s) / 2, oy = (h - H * s) / 2;
  const X = (x) => ox + (x - f.x0) * s;
  const Y = (y) => oy + (f.y0 + H - y) * s;
  const m = S.m;
  const sel = selected();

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

  // 지나온 길: 로봇마다 제 색으로, 고른 로봇의 것을 진하게
  for (const [key] of robots()) {
    const trail = (S.trail[key] || {})[S.floor];
    if (!trail || trail.length < 4) continue;
    g.strokeStyle = colorOf(key);
    g.globalAlpha = key === S.unit ? 0.55 : 0.28;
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
  g.globalAlpha = 1;

  // 갈 길
  for (const [key, u] of robots()) {
    const path = S.paths[key] || [];
    if (!u.pose || u.pose.floor !== S.floor || path.length < 4) continue;
    g.strokeStyle = colorOf(key);
    g.globalAlpha = key === S.unit ? 1 : 0.5;
    g.lineWidth = 2;
    g.setLineDash([6, 5]);
    g.beginPath();
    g.moveTo(X(path[0]), Y(path[1]));
    for (let i = 2; i < path.length; i += 2) g.lineTo(X(path[i]), Y(path[i + 1]));
    g.stroke();
    g.setLineDash([]);
  }
  g.globalAlpha = 1;

  // 라이다 (고른 로봇의 것)
  if (S.showLidar && sel && sel.kind === 'robot' && sel.pose && sel.pose.floor === S.floor
      && sel.scan && sel.scan.floor === S.floor) {
    g.fillStyle = '#22d3ee';
    const p = sel.scan.pts;
    for (let i = 0; i < p.length; i += 2) g.fillRect(X(p[i]) - 1, Y(p[i + 1]) - 1, 2, 2);
  }

  // 드론이 밖에서 본 것: 속이 빈 마름모
  const drone = m ? m.units.drone : null;
  if (S.showSightings && drone) {
    g.lineWidth = 1.5;
    for (const o of drone.sightings) {
      if (o.floor !== S.floor) continue;
      const x = X(o.x), y = Y(o.y), r = o.kind === SMOKE ? 7 : 5.5;
      g.strokeStyle = KIND_COLOR[o.kind];
      g.fillStyle = '#0c111899';
      g.beginPath(); g.moveTo(x, y - r); g.lineTo(x + r, y); g.lineTo(x, y + r); g.lineTo(x - r, y); g.closePath();
      g.fill(); g.stroke();
    }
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
  const targeted = (o) => robots().some(([, u]) => u.status && u.status.target >= 0
    && o.ids[u.index] === u.status.target);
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
    if (targeted(o)) {
      g.strokeStyle = '#fff'; g.lineWidth = 1.5;
      g.setLineDash([3, 3]);
      g.beginPath(); g.arc(x, y, r + 5, 0, 7); g.stroke();
      g.setLineDash([]);
    }
  }
  for (const o of objects.filter((o) => o.kind === PERSON)) {
    const x = X(o.x), y = Y(o.y);
    g.globalAlpha = o.moving ? 0.75 : 1;
    g.fillStyle = '#5aa2ff'; g.strokeStyle = '#0a0e13'; g.lineWidth = 2;
    g.beginPath(); g.arc(x, y, 7, 0, 7); g.fill(); g.stroke();
    g.fillStyle = '#04121c';
    g.beginPath(); g.arc(x, y - 2, 2.2, 0, 7); g.fill();                 // 머리
    g.beginPath(); g.arc(x, y + 5.5, 4, Math.PI, 0); g.fill();           // 어깨
    g.globalAlpha = 1;
  }

  // 로봇들: 고른 로봇은 시야와 이름을 함께 그린다
  for (const [key, u] of robots()) {
    if (!u.pose || u.pose.floor !== S.floor) continue;
    const p = u.pose, x = X(p.x), y = Y(p.y), mine = key === S.unit;
    if (mine) {
      g.fillStyle = '#38bdf81c';
      g.beginPath();
      g.moveTo(x, y);
      g.arc(x, y, 3.5 * s, -(p.yaw + CAMERA_HFOV / 2), -(p.yaw - CAMERA_HFOV / 2));
      g.closePath(); g.fill();
    }
    if (u.cannon && u.cannon.spray) {      // 물줄기
      const a = p.yaw + u.cannon.pan;
      g.strokeStyle = '#7dd3fc'; g.lineWidth = 3; g.lineCap = 'round';
      g.beginPath(); g.moveTo(x, y); g.lineTo(x + Math.cos(a) * 2.3 * s, y - Math.sin(a) * 2.3 * s); g.stroke();
      g.lineCap = 'butt';
    }
    g.save();
    g.translate(x, y);
    g.rotate(-p.yaw);
    const L = Math.max(0.36 * s, 9), Wd = Math.max(0.17 * s, 5);
    g.fillStyle = colorOf(key); g.strokeStyle = mine ? '#ffffff' : '#0a0e13'; g.lineWidth = mine ? 2 : 1.5;
    g.beginPath();
    g.moveTo(L, 0); g.lineTo(-L * 0.8, -Wd); g.lineTo(-L * 0.5, 0); g.lineTo(-L * 0.8, Wd);
    g.closePath(); g.fill(); g.stroke();
    g.restore();
    g.fillStyle = colorOf(key);
    g.font = `${mine ? '700' : '500'} 11px system-ui, sans-serif`;
    g.fillText(shortOf(key), x, y - Math.max(0.36 * s, 9) - 8);
    g.font = '11px system-ui, sans-serif';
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

  // 드론: 건물 밖을 돌기 때문에 지도 가장자리에 붙여 그린다. 보고 있는 층의 높이에 있지 않으면 흐리게.
  if (drone && drone.pose && drone.alive) {
    const p = drone.pose, mine = S.unit === 'drone';
    const x = Math.min(Math.max(X(p.x), 12), w - 12), y = Math.min(Math.max(Y(p.y), 12), h - 12);
    g.globalAlpha = mapFloorOf(drone) === S.floor ? 1 : 0.45;
    g.strokeStyle = colorOf('drone'); g.fillStyle = colorOf('drone'); g.lineWidth = mine ? 2.5 : 1.5;
    for (const [dx, dy] of [[-1, -1], [1, -1], [1, 1], [-1, 1]]) {       // 팔 넷과 프로펠러
      g.beginPath(); g.moveTo(x, y); g.lineTo(x + dx * 6, y + dy * 6); g.stroke();
      g.beginPath(); g.arc(x + dx * 6, y + dy * 6, 3, 0, 7); g.stroke();
    }
    g.beginPath(); g.arc(x, y, 2.5, 0, 7); g.fill();
    g.font = `${mine ? '700' : '500'} 11px system-ui, sans-serif`;
    g.textAlign = x > w - 60 ? 'right' : x < 60 ? 'left' : 'center';
    g.fillText(`드론 ${p.z.toFixed(0)} m`, x + (g.textAlign === 'right' ? -12 : g.textAlign === 'left' ? 12 : 0),
      y + (g.textAlign === 'center' ? (y < 30 ? 18 : -16) : 0));
    g.globalAlpha = 1;
  }

  // 축척과 층 이름
  g.font = '11px system-ui, sans-serif';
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
  const cam = S.cams[S.unit];
  const name = `${S.unit}/${cam}`;
  if (camShown !== name) {          // 영상을 청하면 서버가 그 카메라를 구독하고, 그제야 시뮬레이터가 그린다
    img.src = `/stream/${name}.mjpg`;
    img.hidden = false;
    camShown = name;
  }
  const live = !!(m.frames && m.frames[name]);
  img.style.visibility = live ? 'visible' : 'hidden';
  $('nocam').hidden = live;

  const { w, h, dpr } = fitCanvas(overlay);
  const g = overlayCtx;
  g.setTransform(dpr, 0, 0, dpr, 0, 0);
  g.clearRect(0, 0, w, h);
  const seen = $('seen');
  const u = selected();
  const det = u && live ? u.det : null;
  const chips = [];
  if (det) {
    const items = [...det.items].sort((a, b) => b.dist - a.dist);
    const k = det.w && BOXED.has(cam) ? Math.min(w / det.w, h / det.h) : 0;
    const dx = (w - det.w * k) / 2, dy = (h - det.h * k) / 2;
    g.font = '600 12px system-ui, sans-serif';
    g.textBaseline = 'top';
    const count = [0, 0, 0];
    for (const d of items) {
      const color = KIND_COLOR[d.kind];
      count[d.kind] += 1;
      if (u.kind === 'robot') chips.push([`${KIND[d.kind]} ${d.dist ? d.dist.toFixed(1) + ' m' : ''}`.trim(), color]);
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
    // 드론은 한 번에 여럿을 보므로 종류마다 몇인지만 적는다
    if (u.kind === 'drone') {
      for (const kind of [PERSON, SMOKE, FIRE]) {
        if (count[kind]) chips.push([`${KIND[kind]} ${count[kind]}`, KIND_COLOR[kind]]);
      }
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
const over = (u) => u.kind === 'robot' && u.status && (u.status.state === DONE || u.status.state === FAILED);

function setButton(b, action, caption, enabled) {
  text(b, caption);
  b.dataset.action = action;
  b.disabled = !enabled;
  b.classList.toggle('go', action !== 'pause' && enabled);
}

function updateHeader(m) {
  const u = selected();
  const el = $('state');
  const [label, cls] = m.sim ? stateOf(u) : ['시뮬레이터 없음', 's-off'];
  text(el, label);
  if (el.className !== `state ${cls}`) el.className = `state ${cls}`;
  const p = u ? u.pose : null;
  const drone = u && u.kind === 'drone';
  text($('floor'), !p ? '–' : drone ? `${floorName(p.floor)} 높이` : `${p.floor}층${topFloor() ? ' / ' + topFloor() + '층' : ''}`);
  text($('clock'), mmss(m.t));
  text($('dist-label'), drone ? '고도' : '걸은 거리');
  text($('dist'), !u ? '–' : drone ? (p ? `${p.z.toFixed(1)} m` : '–') : `${u.dist.toFixed(0)} m`);
  text($('rate'), m.sim && m.rate > 0 ? `x${m.rate.toFixed(1)}` : '–');
  $('link-sim').classList.toggle('on', m.sim);
  const all = Object.values(m.units);
  const missing = all.filter((v) => !v.node).map((v) => v.name);
  $('link-mission').classList.toggle('on', all.length > 0 && !missing.length);
  $('link-mission').title = missing.length ? `노드가 보이지 않는 대상: ${missing.join(', ')}` : '임무 노드들과 정찰 노드가 모두 떠 있습니다';

  // 고른 대상만: 출발(드론은 정찰 개시, 로봇은 출동) → 일시정지 ↔ 계속
  const st = u ? u.status : null;
  const ready = !!(u && u.node && st);
  if (!ready) setButton($('toggle'), 'start', drone ? '정찰 개시' : '출동', false);
  else if (!st.started) setButton($('toggle'), 'start', drone ? '정찰 개시' : '출동', !drone || st.scout);
  else if (over(u)) setButton($('toggle'), 'pause', '임무 끝', false);
  else if (st.paused) setButton($('toggle'), 'resume', '계속', true);
  else setButton($('toggle'), 'pause', '일시정지', true);
  $('toggle').dataset.unit = S.unit;

  // 모두: 임무 개시 (드론 정찰 → 층 나누기 → 로봇 출동) → 모두 일시정지 ↔ 모두 계속
  const scout = m.units.drone ? m.units.drone.status : null;
  const active = all.filter((v) => v.node && v.status && v.status.started && !over(v)
    && !(v.kind === 'drone' && v.status.scan_done));
  const anyRobot = robots().some(([, v]) => v.status && v.status.started);
  if (!scout) setButton($('team'), 'start', '임무 개시', false);
  else if (!scout.dispatch && !anyRobot) setButton($('team'), 'start', '임무 개시', true);
  else if (!active.length && robots().every(([, v]) => !v.status || !v.status.started || over(v))
           && anyRobot) setButton($('team'), 'pause', '임무 끝', false);
  else if (active.length && active.every((v) => v.status.paused)) setButton($('team'), 'resume', '모두 계속', true);
  else setButton($('team'), 'pause', '모두 일시정지', true);
}

const TILES = {
  robot: ['속도 (m/s)', '회전 (°/s)', '기울기 좌우 · 앞뒤 (°)', '가까운 장애물 (m)', '물대포 좌우 · 위 (°)', '이 층의 살필 곳'],
  drone: ['속도 (m/s)', '오르내림 (m/s)', '고도 (m)', '본 것 (불 · 연기 · 사람)', '화재 층', '정찰 진행'],
};

function updateSensors() {
  const u = selected();
  const kind = u ? u.kind : 'robot';
  TILES[kind].forEach((label, i) => text($(`l-${i}`), label));
  $('s-spray').hidden = kind !== 'robot';
  const set = (values, bar) => {
    values.forEach((v, i) => text($(`s-${i}`), v));
    $('s-bar').style.width = `${Math.round(100 * bar)}%`;
  };
  if (!u) { set(['–', '–', '–', '–', '–', '–'], 0); return; }
  const p = u.pose, st = u.status;
  if (kind === 'drone') {
    const seen = [0, 0, 0];
    for (const o of u.sightings) seen[o.kind] += 1;
    set([p ? p.v.toFixed(1) : '–', p ? p.vz.toFixed(1) : '–', p ? p.z.toFixed(1) : '–',
      st ? `${seen[FIRE]} · ${seen[SMOKE]} · ${seen[PERSON]}` : '–',
      st && st.fire_floors.length ? st.fire_floors.map(floorName).join(', ') : st && st.scan_done ? '없음' : '–',
      st && st.started ? `${Math.round(100 * st.progress)}%` : '–'], st && st.started ? st.progress : 0);
    return;
  }
  const c = u.cannon;
  $('s-spray').classList.toggle('on', !!(c && c.spray));
  // 틸트는 아래쪽이 + 라서 부호를 뒤집어 "위로 몇 도" 로 보여 준다
  set([p ? p.v.toFixed(2) : '–', p ? deg(p.w).toFixed(0) : '–',
    p ? `${deg(p.roll).toFixed(1)} · ${deg(p.pitch).toFixed(1)}` : '–',
    u.scan && u.scan.min != null ? u.scan.min.toFixed(2) : '–',
    c ? `${deg(c.pan).toFixed(0)} · ${(-deg(c.tilt)).toFixed(0)}` : '–',
    st && st.vp_total ? `${st.vp_done} / ${st.vp_total}` : '–'], st && st.vp_total ? st.vp_done / st.vp_total : 0);
}

function buildFloors() {
  const box = $('floors');
  box.replaceChildren();
  const rows = [...S.building.floors.map((f) => f.floor), S.building.top + 1].reverse();      // 맨 위는 옥상
  for (const floor of rows) {
    const row = document.createElement('div');
    row.className = 'frow';
    row.dataset.floor = floor;
    row.innerHTML = '<b></b><u class="own"></u><span class="marks"></span><span class="ext"></span><em></em>';
    row.firstChild.textContent = floorName(floor);
    if (floor <= S.building.top) row.addEventListener('click', () => { stopFollowing(); showFloor(floor); });
    else row.style.cursor = 'default';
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

  // 고른 로봇이 다가가거나 끄고 있는 불
  const u = selected();
  const st = u && u.kind === 'robot' ? u.status : null;
  const target = st && st.target >= 0 ? fires.find((o) => o.ids[u.index] === st.target) : null;
  $('target').hidden = !target;
  if (target) {
    const p = u.pose;
    const d = p ? Math.hypot(target.x - p.x, target.y - p.y) : 0;
    text($('t-name'), `${u.name} ${st.state === EXTINGUISH ? '끄는 중' : '다가가는 중'}: 불 #${st.target}`);
    text($('t-info'), `${target.floor}층 · ${d.toFixed(1)} m`);
    const t = truthFire(target);
    const left = t ? 100 * Math.max(t.hp, 0) / (S.hp0[t.name] || 100) : 100;
    $('t-hp').style.width = `${left}%`;
    text($('t-note'), t ? `불의 세기 ${left.toFixed(0)}%${S.hp0[t.name] > 100 ? ' · 큰불' : ''} (시뮬레이터가 아는 값)` : '');
  }

  // 누가 어느 층을 맡았나
  const plan = m.plan;
  const owner = {};
  const el = $('plan');
  if (plan && plan.floors.length) {
    plan.floors.forEach((f, i) => { owner[f] = `hotdog${plan.owner[i] + 1}`; });
    const parts = robots().map(([key, v]) => {
      const mine = plan.floors.filter((f) => owner[f] === key);
      return `<b data-unit="${key}" style="color:var(--c)">${v.name}</b> ${mine.length ? mine.map((f) => f + '층').join(', ') : '맡은 층 없음'}`;
    });
    const html = `${plan.scouted ? '드론이 찾은 화재 층' : '미리 아는 화재 층'} · ${parts.join(' · ')}`;
    if (el.dataset.key !== html) { el.dataset.key = html; el.innerHTML = html; }
  } else {
    const scout = m.units.drone ? m.units.drone.status : null;
    const msg = scout && scout.started && !scout.scan_done ? '드론이 정찰하는 중입니다. 끝나면 층을 나눕니다.'
      : '아직 층을 나누지 않았습니다';
    if (el.dataset.key !== msg) { el.dataset.key = msg; el.textContent = msg; }
  }

  const scout = m.units.drone ? m.units.drone.status : null;
  const seen = {};
  for (const row of scout ? scout.summary : []) seen[row[0]] = row;
  const burning = new Set(scout ? scout.fire_floors : []);
  for (const row of $('floors').children) {
    const f = Number(row.dataset.floor);
    const here = robots().filter(([, v]) => v.status && v.status.started && v.status.floor === f
      && v.status.state !== DONE && v.status.state !== FAILED);
    const done = S.floorsDone.has(f);
    row.classList.toggle('cur', here.length > 0);
    row.classList.toggle('done', done && !here.length);
    row.classList.toggle('burning', burning.has(f) || fires.some((o) => o.floor === f && o.status === ACTIVE));
    const own = row.children[1];
    own.dataset.unit = owner[f] || '';
    text(own, owner[f] ? shortOf(owner[f]) : '');
    const marks = objects.filter((o) => o.floor === f)
      .sort((a, b) => a.kind - b.kind || a.id - b.id)
      .map((o) => (o.kind === FIRE ? (o.status === ACTIVE ? 'fire' : o.status === OUT ? 'out' : 'gaveup')
        : o.kind === PERSON ? 'person' : 'smoke'));
    const key = marks.join(',');
    const box = row.children[2];
    if (box.dataset.key !== key) {
      box.dataset.key = key;
      box.replaceChildren(...marks.map((c) => {
        const i = document.createElement('i');
        i.className = `m ${c}`;
        i.title = { fire: '타고 있는 불', out: '꺼진 불', gaveup: '끄지 못한 불', person: '사람', smoke: '연기' }[c];
        return i;
      }));
    }
    // 드론이 밖에서 본 것: 불(창밖 연기 포함해 불이 난 층의 표시), 연기, 사람의 수
    const s = seen[f];
    const ext = s ? [['fire', s[1], '불'], ['smoke', s[2] + s[4], '연기'], ['person', s[3], '사람']].filter((v) => v[1] > 0) : [];
    const extKey = ext.map((v) => v[0] + v[1]).join(',');
    const extBox = row.children[3];
    if (extBox.dataset.key !== extKey) {
      extBox.dataset.key = extKey;
      extBox.replaceChildren(...ext.map(([cls, n, name]) => {
        const i = document.createElement('i');
        i.className = cls;
        i.textContent = n;
        i.title = `드론이 밖에서 본 ${name} ${n}`;
        return i;
      }));
    }
    const moving = here.some(([, v]) => v.status.state === STAIRS);
    text(row.children[4], here.length ? `${here.map(([k]) => shortOf(k)).join(' · ')} ${moving ? '이동 중' : '수색 중'}`
      : done ? '수색 끝' : '');
  }

  const t = S.truth;
  let line = '';
  if (t) {
    line = `시뮬레이터가 아는 정답: 불 ${t.fires.length}곳 가운데 ${t.fires.filter((f) => !f.burning).length}곳 꺼짐, `
      + `머물러 있는 사람 ${t.people.length}명`;
    if (t.crowd) line += `. 대피하는 ${t.crowd.evacuees}명 가운데 건물 밖 ${t.crowd.outside}명, 옥상 ${t.crowd.on_roof}명`;
  }
  text($('truth'), line);
}

function filterAlerts() {
  for (const li of $('alerts').children) li.hidden = S.onlyMine && li.dataset.unit !== S.unit;
}

function addEvents(list, fresh) {
  const feed = $('alerts');
  for (const e of list) {
    S.events.push(e);
    if (e.type === EV_FLOOR_DONE) S.floorsDone.add(e.floor);
    const li = document.createElement('li');
    li.className = `${EVENT_CLASS[e.type] || ''}${fresh ? ' new' : ''}`;
    li.dataset.unit = e.unit;
    li.hidden = S.onlyMine && e.unit !== S.unit;
    const time = document.createElement('time');
    time.textContent = mmss(e.t);
    const who = document.createElement('span');
    who.className = 'who';
    who.textContent = shortOf(e.unit);
    const fl = document.createElement('span');
    fl.className = 'fl';
    fl.textContent = e.floor > 0 ? floorName(e.floor) : '';      // 층이 없는 사건 (정찰 시작)
    const tx = document.createElement('span');
    tx.className = 'tx';
    tx.textContent = WITH_ID.has(e.type) ? `${e.text} #${e.id}` : e.text;
    li.append(time, who, fl, tx);
    li.title = '누르면 지도에서 그 자리를 보여 줍니다';
    li.addEventListener('click', () => {
      const floor = Math.min(e.floor, topFloor() || e.floor);
      stopFollowing();
      S.ping = { floor, x: e.x, y: e.y, t0: performance.now() };
      showFloor(floor, true);
    });
    feed.prepend(li);
  }
  while (feed.children.length > 400) feed.lastChild.remove();
  $('noalerts').hidden = S.events.length > 0;
  text($('alert-count'), `${S.events.length}건`);
}

// --- 상태 받기 ----------------------------------------------------------------
function render(m) {
  updateUnits(m);
  updateHeader(m);
  updateSensors();
  updateFire(m);
  updateTabs();
  updateCamera(m);
  S.dirty = true;
}

function apply(m) {
  const first = S.m === null;
  if (m.reset) {
    S.events = []; S.pending = []; S.trail = {}; S.paths = {}; S.floorsDone = new Set(); S.hp0 = {};
    $('alerts').replaceChildren();
  }
  S.m = m;
  if (m.trail) {
    S.trail = {};
    for (const [key, floors] of Object.entries(m.trail)) {
      S.trail[key] = {};
      for (const [k, v] of Object.entries(floors)) S.trail[key][Number(k)] = v;
    }
    delete m.trail;
  } else {
    for (const [key, u] of robots()) {
      if (!u.pose) continue;
      const mine = S.trail[key] || (S.trail[key] = {});
      const t = mine[u.pose.floor] || (mine[u.pose.floor] = []);
      const n = t.length;
      if (!n || Math.hypot(u.pose.x - t[n - 2], u.pose.y - t[n - 1]) >= 0.15) t.push(u.pose.x, u.pose.y);
    }
  }
  if (m.paths) Object.assign(S.paths, m.paths);
  if ('truth' in m) {
    S.truth = m.truth;
    // 큰불은 세기가 100 보다 크게 시작한다: 처음 본 세기를 적어 두고 그에 견준 비율로 보인다
    for (const f of (S.truth ? S.truth.fires : [])) S.hp0[f.name] = Math.max(S.hp0[f.name] || 100, f.hp);
  }
  if (m.events) {
    S.pending.push(...m.events);
    delete m.events;               // 같은 상태를 다시 그릴 때 두 번 넣지 않게
  }
  delete m.reset;
  if (!S.building) return;         // 도면이 오면 다시 그린다 (알림도 그때 넣는다: 옥상이 몇 층인지 알아야 한다)
  if (S.pending.length) {
    addEvents(S.pending, !first && S.pending.length < 20);
    S.pending = [];
  }
  const here = mapFloorOf(selected());
  if (S.follow && here && here !== S.floor) showFloor(here);
  render(m);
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
    $('team').disabled = true;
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
async function command(button, unit) {
  button.disabled = true;
  try {
    await fetch('/api/command', {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify({ command: button.dataset.action, unit }),
    });
  } catch (e) { /* 다음 상태 갱신에서 단추가 되살아난다 */ }
}

$('follow').addEventListener('change', (e) => {
  S.follow = e.target.checked;
  if (S.follow) showFloor(mapFloorOf(selected()) || S.floor);
});
$('lidar').addEventListener('change', (e) => { S.showLidar = e.target.checked; S.dirty = true; });
$('sightings').addEventListener('change', (e) => { S.showSightings = e.target.checked; S.dirty = true; });
$('boxes').addEventListener('change', (e) => { S.showBoxes = e.target.checked; if (S.m) updateCamera(S.m); });
$('mine').addEventListener('change', (e) => { S.onlyMine = e.target.checked; filterAlerts(); });
$('toggle').addEventListener('click', () => command($('toggle'), S.unit));
$('team').addEventListener('click', () => command($('team'), ''));
new ResizeObserver(() => { S.dirty = true; if (S.m && S.building) updateCamera(S.m); }).observe(document.querySelector('.map-wrap'));
window.addEventListener('resize', () => { S.dirty = true; });

loadBuilding();
connect();
requestAnimationFrame(frame);
