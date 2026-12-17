import { sameRoute, splitRoute, trackRoute } from './route-progress.js?v=1';

const hint = document.getElementById('gamepad-hint');
const state = document.getElementById('goal-state');
const destinations = document.getElementById('destination');
const pickButton = document.getElementById('pick-goal');
const nearestCharger = document.getElementById('nearest-charger');

function closestPoint(xy, route) {
  let nearest;
  for (let i = 1; i < route.length; i++) {
    const [x, y] = route[i - 1];
    const dx = route[i][0] - x, dy = route[i][1] - y;
    const squared = dx * dx + dy * dy;
    if (!squared) continue;
    const t = Math.max(0, Math.min(1, ((xy[0] - x) * dx + (xy[1] - y) * dy) / squared));
    const target = [x + t * dx, y + t * dy];
    const distance = Math.hypot(target[0] - xy[0], target[1] - xy[1]);
    if (!nearest || distance < nearest.distance) {
      nearest = { target, distance, yaw: Math.atan2(dy, dx) };
    }
  }
  return nearest;
}

export function setupNavigation(map, { campusPreview = () => [], clearManual = () => {},
  chargerSelected = () => {}, selectingStart = () => false } = {}) {
  const doors = new Map();
  let live, building, waypoint, picked, charger, submitted, meta;
  let sequenceBeforeSeed = -1;
  let picking = false;
  let pending = false;
  let note = '';
  let renderedKey;
  let drafting = false;
  let route = [], history = [], travelledM = 0, routeSequence, lastPose, arrived = false;
  let draftVersion = 0;
  let chargerPreview = [];

  function clearRoute() {
    route = [];
    history = [];
    travelledM = 0;
    routeSequence = undefined;
    lastPose = null;
  }

  function beginDraft() {
    draftVersion++;
    drafting = true;
    submitted = null;
    arrived = false;
    chargerPreview = [];
    clearRoute();
    clearManual();
  }

  function goal() {
    if (charger) return { destination: 'charger', id: charger.id };
    if (picked) return picked.choice;
    if (map.isNav2Mode()) return null;
    if (waypoint) {
      const [x, y] = waypoint.xy_m;
      return { destination: 'map', x, y, yaw_deg: waypoint.yaw_deg };
    }
    if (building === 'sglc') return { destination: 'sglc' };
    if (doors.get(building)?.goal) return { destination: 'department', id: building };
    return null;
  }

  function draw() {
    const current = live?.path_seq > Math.max(sequenceBeforeSeed, submitted?.sequence ?? -1);
    const path = current && !drafting && !arrived ? live?.nav_path ?? [] : [];
    const end = path.at(-1);
    const planned = end ? live.nav_goal : null;
    const matched = planned && Math.hypot(end[0] - planned[0], end[1] - planned[1]) <= .31;
    const target = arrived ? null : charger?.goal ?? picked?.pose ?? submitted?.pose ?? (matched ? planned : end);
    const moving = live?.control_mode === 'AUTO';
    if (path.length > 1 && routeSequence !== live.path_seq) {
      if (!sameRoute(route, path)) {
        if (moving && travelledM >= .1) {
          history.push(splitRoute(route, travelledM).travelled);
          if (history.length > 30) history.shift();
        }
        route = path;
        travelledM = 0;
      }
      routeSequence = live.path_seq;
    }
    if (path.length > 1 && moving && live.pose) {
      const step = lastPose ? Math.hypot(live.pose[0] - lastPose[0], live.pose[1] - lastPose[1]) : 0;
      travelledM = trackRoute(route, live.pose, travelledM, Math.min(10, Math.max(4, 2 * step)));
      lastPose = live.pose;
    }
    const split = path.length > 1 ? splitRoute(route, travelledM) : { travelled: [], remaining: [] };
    const preview = drafting && !map.isNav2Mode() && !picking ? campusPreview(building, live?.pose) : [];
    document.getElementById('route-preview-hint').hidden = preview.length < 2;
    const displayedPath = drafting && chargerPreview.length ? chargerPreview : split.remaining;
    const key = JSON.stringify([target, end ? live.path_seq : null, path.length, Math.round(travelledM * 20), preview, chargerPreview, map.isNav2Mode()]);
    if (key !== renderedKey) {
      renderedKey = key;
      map.showMission(target, displayedPath, path.length > 1 ? [...history, split.travelled] : [], preview);
    }
  }

  function refresh() {
    const busy = ['AUTO', 'AUTO_WAIT'].includes(live?.control_mode);
    if (busy && picking) cancelPick();
    if (busy && drafting) {
      draftVersion++;
      drafting = false;
      picked = charger = building = waypoint = null;
      chargerPreview = [];
      note = '';
    }
    destinations.hidden = map.isNav2Mode() || !destinations.options.length;
    const places = document.getElementById('places');
    places.hidden = destinations.hidden || busy || picking;
    if (places.hidden || selectingStart()) places.open = false;
    destinations.disabled = pending || busy;
    document.getElementById('map-waypoint').disabled = pending || busy;
    pickButton.hidden = busy;
    nearestCharger.hidden = busy || picking;
    pickButton.disabled = !meta || pending || busy;
    nearestCharger.disabled = pending || picking || busy || selectingStart() || !live?.goal_ready;
    hint.hidden = true;
    const status = live?.start_status;
    const current = live?.path_seq > (submitted?.sequence ?? -1);
    let message = note;
    if (arrived) message = 'Tujuan tercapai';
    else if (!drafting && live?.sglc_phase === 'SGLC_ARAH_TERHALANG') message = 'Arah akhir belum tercapai. Periksa ruang putar.';
    else if (!drafting && live?.sglc_phase === 'SGLC_ATUR_ARAH') message = 'Menyesuaikan arah akhir';
    else if (live?.control_mode === 'AUTO') message = 'AUTO aktif · X untuk ganti tujuan';
    else if (live?.control_mode === 'AUTO_WAIT') {
      if (!live.pose) message = 'AUTO menunggu posisi LiDAR';
      else if (live.points === null) message = 'AUTO menunggu scan LiDAR';
      else if (['NAV_NO_PATH', 'REPLAY_APPROACH_NO_PATH'].includes(status)) {
        message = 'Jalur belum ditemukan · X untuk pilih tujuan ulang';
      } else if (!live.nav_path?.length) {
        message = status === 'FREE' ? 'X untuk kembali ke MANUAL' : 'AUTO menunggu jalur Nav2';
      } else message = 'AUTO menunggu sistem siap bergerak';
    }
    else if (picking) message = 'Tarik ke arah hadap akhir';
    else if (submitted && !live) message = 'Koneksi terputus';
    else if (drafting && goal() && !live?.goal_ready && live?.goal_wait) message = live.goal_wait;
    else if (!drafting && current && live?.nav_path?.length > 1 &&
        ['NAV_READY', 'SGLC_START_READY', 'SGLC_INDOOR_READY'].includes(status) &&
        (!picked || submitted)) {
      hint.hidden = !live.goal_ready;
      message = live.goal_ready ? '' : live.goal_wait || 'Menunggu Nav2';
    }
    else if (submitted && ['NAV_NO_PATH', 'REPLAY_APPROACH_NO_PATH'].includes(status)) {
      message = 'Nav2 belum menemukan jalur bebas.';
    } else if (!message) {
      message = !live?.unified ? 'Nav2 belum aktif'
        : !live.pose ? 'Menunggu posisi LiDAR'
        : building && !goal() && !map.isNav2Mode() ? 'Pintu belum ditandai. Pilih titik pada peta.' : '';
    }
    if (state.textContent !== message) state.textContent = message;
    draw();
  }

  fetch('/api/departments').then(response => response.json()).then(entries => {
    for (const entry of entries) doors.set(entry.id, entry);
    refresh();
  }).catch(() => {});

  function cancelPick() {
    if (!picking) return;
    picking = false;
    pickButton.setAttribute('aria-pressed', 'false');
    pickButton.textContent = 'Tandai tujuan';
    map.onGoalPick(null);
    renderedKey = undefined;
    refresh();
  }

  function pickPoint(xy, direction, released = false) {
    const point = map.isNav2Mode() ? closestPoint(xy, meta.indoor_route ?? []) : null;
    const onCorridor = point && point.distance <= .75;
    const [x, y] = onCorridor ? point.target : xy;
    const yaw = direction ? Math.atan2(direction[1] - xy[1], direction[0] - xy[0])
      : onCorridor ? point.yaw : live?.pose?.[2] ?? 0;
    if (!released) {
      map.showMission([x, y, yaw]);
      return;
    }
    beginDraft();
    picked = {
      pose: [x, y, yaw],
      choice: {
        destination: onCorridor ? 'indoor' : 'map',
        x, y, yaw_deg: yaw * 180 / Math.PI, map_sha256: meta.map_sha256,
      },
    };
    charger = null;
    building = waypoint = null;
    destinations.value = '';
    note = '';
    cancelPick();
    requestPath();
  }

  pickButton.addEventListener('click', () => {
    if (picking) return cancelPick();
    picking = true;
    pickButton.setAttribute('aria-pressed', 'true');
    pickButton.textContent = 'Batal';
    map.onGoalPick(pickPoint);
    refresh();
  });

  nearestCharger.addEventListener('click', async () => {
    if (nearestCharger.disabled) return;
    const version = draftVersion;
    pending = true;
    note = 'Membandingkan jalur charger…';
    refresh();
    try {
      const response = await fetch('/api/nearest-charger', {
        method: 'POST', headers: { 'Content-Type': 'application/json' },
        body: '{}', signal: AbortSignal.timeout(40000),
      });
      const result = await response.json();
      if (version !== draftVersion) return;
      if (!response.ok) {
        note = result.message;
        return;
      }
      if (!live?.goal_ready || selectingStart()) {
        note = live?.goal_wait || 'Tunggu Nav2 siap.';
        return;
      }
      beginDraft();
      building = waypoint = picked = null;
      charger = result.charger;
      chargerPreview = result.path;
      destinations.value = '';
      chargerSelected();
      pending = false;
      await requestPath();
    } catch {
      if (version === draftVersion) note = 'Pencarian charger belum terkonfirmasi.';
    } finally {
      pending = false;
      refresh();
    }
  });

  // Only a deliberate selection submits a goal. Never submit on a live update.
  async function requestPath() {
    const choice = goal();
    if (!choice || pending || selectingStart()) return;
    if (!live?.goal_ready || live.control_mode !== 'MANUAL') {
      note = 'Pilih ulang tujuan saat Nav2 siap.';
      refresh();
      return;
    }
    note = 'Mencari jalur…';
    const version = draftVersion;
    pending = true;
    refresh();
    try {
      const response = await fetch('/api/goal', {
        method: 'POST', headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify(choice), signal: AbortSignal.timeout(3000),
      });
      const result = await response.json();
      if (version !== draftVersion) return;
      note = result.message;
      if (response.ok) {
        const [x, y, yaw] = result.goal;
        note = 'Mencari jalur…';
        submitted = { pose: [x, y, yaw * Math.PI / 180], sequence: result.path_seq };
        drafting = arrived = false;
        clearRoute();
        chargerPreview = [];
        picked = charger = building = waypoint = null;
      }
    } catch {
      note = 'Pengiriman tujuan belum terkonfirmasi.';
    } finally {
      pending = false;
      refresh();
    }
  }

  return {
    cancelPick, refresh,
    select(id, point) {
      beginDraft();
      building = id;
      waypoint = point;
      picked = charger = null;
      note = '';
      refresh();
      requestPath();
    },
    selectCharger(point) {
      if (pending || ['AUTO', 'AUTO_WAIT'].includes(live?.control_mode)) return false;
      cancelPick();
      beginDraft();
      building = waypoint = picked = null;
      charger = point;
      destinations.value = '';
      note = point.label;
      refresh();
      requestPath();
      return true;
    },
    setMap(metadata) { meta = metadata; renderedKey = undefined; refresh(); },
    reset() {
      draftVersion++;
      chargerPreview = [];
      sequenceBeforeSeed = live?.path_seq ?? -1;
      submitted = picked = charger = null;
      drafting = arrived = false;
      clearRoute();
      note = '';
      live = null;
      refresh();
    },
    receive(snapshot) {
      if (snapshot && live && snapshot.path_seq < live.path_seq) {
        draftVersion++;
        chargerPreview = [];
        sequenceBeforeSeed = -1;
        submitted = null;
        drafting = arrived = false;
        clearRoute();
        note = '';
      }
      const finished = ['NAV_DONE', 'REPLAY_DONE'].includes(snapshot?.start_status) || snapshot?.sglc_phase === 'SGLC_SELESAI';
      if (!drafting && finished && (!submitted || snapshot.path_seq > submitted.sequence)) {
        sequenceBeforeSeed = Math.max(sequenceBeforeSeed, snapshot.path_seq);
        arrived = true;
        clearRoute();
      } else if (arrived && snapshot && snapshot.path_seq > sequenceBeforeSeed && !finished) {
        arrived = false;
      }
      live = snapshot;
      refresh();
    },
  };
}

