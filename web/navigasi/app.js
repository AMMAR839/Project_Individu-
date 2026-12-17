import { latLngToMap, loadCampus, loop } from './data.js?v=4';
import { buildCampusRouter } from './map-routing.js?v=1';
import { createCampusMap } from './campus-map.js?v=28';
import { drawRadar, subscribeLive } from './monitor.js?v=8';
import { setupManualRamp } from './manual-ramp.js?v=2';
import { setupNavigation } from './navigation.js?v=16';

const el = id => document.getElementById(id);
const mapOnly = new URLSearchParams(window.location.search).get('mode') !== 'diagnostic';
document.body.classList.toggle('map-only', mapOnly);
const map = createCampusMap();
const manualRamp = setupManualRamp(map);
let campusRouter;
const navigation = setupNavigation(map, {
  campusPreview: (id, pose) => campusRouter?.(id, pose) ?? [],
  clearManual: () => manualRamp.clear(),
  chargerSelected: () => {
    destination = null;
    points.value = '';
    mapWaypoint.value = '';
    updateRoute(false);
  },
  selectingStart: () => pickingSeed,
});
const destinations = el('destination');
const points = el('points');
const mapWaypoint = el('map-waypoint');
const radar = el('radar');
const formatMeters = new Intl.NumberFormat('id-ID', { maximumFractionDigits: 1 });
const key = 'lingkar-teknik.stops.' + loop.map_sha256;
const waypointById = new Map(loop.waypoints.map(waypoint => [waypoint.id, waypoint]));
const buildings = new Map();

let destination;
let saved = {};
let latestScan = [];
let nav2Meta;
let sglcBoundary = [];
let sglcEntered = false;
let browsingCampus = false;
let previewSglc = false;
let latestPose = null;
const exitSglc = el('exit-sglc');
const openSglc = el('open-sglc');
const returnSglc = el('return-sglc');
const seedButton = el('set-initial-pose');
const seedConfirm = el('confirm-initial-pose');
const seedCancel = el('cancel-initial-pose');
const seedStatus = el('initial-pose-status');
const seedMapOptions = el('initial-pose-map-options');
const seedHeading = el('seed-heading');
let seedAvailable = false;
let pickingSeed = false;
let sendingSeed = false;
let seedView;
let seedPosition, seedDirection, seedDrawn;
const seedInstruction = 'Tahan di posisi kursi, lalu tarik ke arah depan.';

function updateMapView({ fitCampus = false, refreshGoal = true } = {}) {
  const indoor = (sglcEntered || previewSglc) && !browsingCampus;
  const showLocalMap = pickingSeed ? seedView === 'lidar' : indoor;
  if (nav2Meta && map.isNav2Mode() !== showLocalMap) {
    navigation.cancelPick();
    map.setMapMode(showLocalMap, latestPose, { overview: previewSglc && !sglcEntered });
    if (!showLocalMap) map.showSelection(destination?.id, false);
  } else {
    map.showPose(latestPose);
  }
  if (fitCampus) map.fitCampus();
  exitSglc.hidden = !indoor || pickingSeed;
  openSglc.hidden = !nav2Meta || indoor || sglcEntered || pickingSeed;
  returnSglc.hidden = !sglcEntered || !browsingCampus || pickingSeed;
  mapWaypoint.hidden = !mapOnly || map.isNav2Mode() || !destination;
  if (refreshGoal) navigation.refresh();
}

function seedMessage(message) {
  seedStatus.textContent = message;
  seedStatus.hidden = !message;
}

function finishSeedPick(message = '') {
  pickingSeed = false;
  seedView = null;
  map.onInitialPosePick(null);
  map.showInitialPose();
  const indoor = (sglcEntered || previewSglc) && !browsingCampus;
  map.setSeedView(null, indoor, latestPose);
  if (!indoor) updateRoute(false);
  seedButton.parentElement.classList.remove('picking-pose');
  seedConfirm.hidden = seedCancel.hidden = seedMapOptions.hidden = true;
  seedHeading.hidden = true;
  seedMessage(message);
  updateMapView();
}

function showSeedView(view) {
  if (sendingSeed) return;
  seedView = view;
  const lidar = view === 'lidar';
  map.setSeedView(view, sglcEntered, latestPose);
  el('seed-campus').setAttribute('aria-pressed', String(!lidar));
  el('seed-lidar').setAttribute('aria-pressed', String(lidar));
  seedConfirm.hidden = !lidar;
  if (lidar) {
    map.onInitialPosePick(drawSeed);
    map.showInitialPose(seedPosition, seedDirection);
    seedMessage(seedDrawn ? 'Periksa panah, lalu konfirmasi.' : seedInstruction);
  } else {
    map.onInitialPosePick(null);
    map.showInitialPose();
    seedMessage('Temukan lokasi kursi, lalu buka Peta LiDAR.');
  }
}

function drawSeed(start, end, released = false) {
  if (sendingSeed) return;
  seedPosition = start;
  seedDirection = end && Math.hypot(end[0] - start[0], end[1] - start[1]) >= .1 ? end : null;
  seedDrawn = released && Boolean(seedDirection);
  seedConfirm.disabled = !seedAvailable || !seedDrawn;
  seedMessage(seedDrawn ? 'Periksa panah, lalu konfirmasi.' : seedInstruction);
  map.showInitialPose(seedPosition, seedDirection);
}

seedButton.addEventListener('click', () => {
  navigation.cancelPick();
  pickingSeed = true;
  seedPosition = seedDirection = null;
  seedDrawn = false;
  seedConfirm.disabled = true;
  seedCancel.hidden = seedMapOptions.hidden = false;
  seedButton.parentElement.classList.add('picking-pose');
  showSeedView('lidar');
  navigation.refresh();
});
el('seed-campus').addEventListener('click', () => showSeedView('campus'));
el('seed-lidar').addEventListener('click', () => showSeedView('lidar'));
el('seed-zoom-in').addEventListener('click', () => map.zoomBy(1));
el('seed-zoom-out').addEventListener('click', () => map.zoomBy(-1));

seedCancel.addEventListener('click', () => finishSeedPick());
seedConfirm.addEventListener('click', async () => {
  const [x, y] = seedPosition;
  const yaw = Math.atan2(seedDirection[1] - y, seedDirection[0] - x);
  sendingSeed = seedConfirm.disabled = seedCancel.disabled = true;
  try {
    const response = await fetch('/api/initial-pose', {
      method: 'POST', headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify({ x, y, yaw, map_sha256: nav2Meta.map_sha256 }),
      signal: AbortSignal.timeout(3000),
    });
    const { message } = await response.json();
    if (response.ok) {
      sglcEntered = false;
      browsingCampus = false;
      navigation.reset();
      finishSeedPick(message);
    } else {
      seedPosition = seedDirection = null;
      seedDrawn = false;
      map.showInitialPose();
      seedMessage(message);
    }
  } catch {
    seedMessage('Pengiriman posisi belum terkonfirmasi.');
  } finally {
    sendingSeed = seedCancel.disabled = false;
    seedConfirm.disabled = !seedAvailable || !seedDrawn;
  }
});

function hasEnteredSglc(pose) {
  if (!nav2Meta || !Array.isArray(nav2Meta.indoor_route) || !Array.isArray(pose)) return false;
  let nearest = Infinity;
  let nearestIndex = -1;
  for (let index = 0; index < nav2Meta.indoor_route.length; index += 1) {
    const point = nav2Meta.indoor_route[index];
    if (!Array.isArray(point) || point.length < 2) continue;
    const distance = Math.hypot(pose[0] - point[0], pose[1] - point[1]);
    if (distance < nearest) {
      nearest = distance;
      nearestIndex = index;
    }
  }
  // The first point is the doorway endpoint. Require a pose on the next
  // indoor segment so merely approaching the door does not switch the map.
  return nearestIndex >= Number(nav2Meta.entry_index ?? 1) &&
    nearest <= Number(nav2Meta.door_radius_m ?? 1.2);
}

function isInsideSglc(pose) {
  if (!pose) return false;
  const [x, y] = pose;
  let inside = false;
  for (let i = 1; i < sglcBoundary.length; i++) {
    const [ax, ay] = sglcBoundary[i - 1];
    const [bx, by] = sglcBoundary[i];
    if ((ay > y) !== (by > y) && x < ax + (y - ay) * (bx - ax) / (by - ay)) inside = !inside;
  }
  return inside;
}

try {
  const parsed = JSON.parse(localStorage.getItem(key));
  if (parsed && typeof parsed === 'object' && !Array.isArray(parsed)) saved = parsed;
} catch {
  // Local storage may be disabled. The map and route still load.
}

points.add(new Option('Pilih waypoint', ''));
mapWaypoint.add(new Option('Titik Nav2', ''));
for (const waypoint of loop.waypoints) {
  points.add(new Option(`WP ${waypoint.id} · ${waypoint.xy_m.join(', ')} m`, waypoint.id));
  mapWaypoint.add(new Option(`WP ${waypoint.id} · ${waypoint.xy_m.join(', ')} m`, waypoint.id));
}

function selectedWaypoint() {
  return waypointById.get(Number(points.value));
}

function updateWaypoint() {
  const waypoint = selectedWaypoint();
  mapWaypoint.hidden = !mapOnly || map.isNav2Mode() || !destination;
  navigation.select(destination?.id, waypoint);
  mapWaypoint.value = points.value;
  const isSaved = Boolean(waypoint && destination && saved[destination.properties.legacyKey] === waypoint.id);
  el('save').disabled = !waypoint;
  el('download').disabled = !isSaved;
  el('status').textContent = waypoint
    ? `WP ${waypoint.id} · ${isSaved ? 'tersimpan di browser' : 'belum disimpan'}.`
    : 'Pilih waypoint untuk diekspor.';
}

function updateRoute(focus) {
  map.showSelection(destination?.id, focus);
}

function chooseDestination(id, focus = true) {
  const feature = buildings.get(id);
  if (!feature || pickingSeed || destinations.disabled) return;
  destination = feature;
  const properties = feature.properties;
  destinations.value = id;
  const savedId = saved[properties.legacyKey];
  points.value = waypointById.has(savedId) ? String(savedId) : '';
  navigation.cancelPick();
  updateWaypoint();
  updateRoute(focus);
}

function showLive(live) {
  const connected = typeof live?.map_status === 'string';
  const pose = Array.isArray(live?.pose) && live.pose.length === 3 && live.pose.every(Number.isFinite) ? live.pose : null;
  latestScan = Array.isArray(live?.points) ? live.points : [];
  seedAvailable = Boolean(nav2Meta && live?.initial_pose_ready);
  const rawHeading = live?.compass_raw_deg;
  seedHeading.hidden = !pickingSeed || !Number.isFinite(rawHeading);
  if (!seedHeading.hidden) {
    seedHeading.textContent = Number.isFinite(live.compass_map_yaw)
      ? `Arah di peta ${Math.round(live.compass_map_yaw * 180 / Math.PI)}°`
      : `Kompas ${Math.round(rawHeading) % 360}° · belum dikalibrasi`;
  }
  seedButton.disabled = !seedAvailable;
  seedConfirm.disabled = !seedAvailable || !seedDrawn || sendingSeed;
  if (!pickingSeed && pose) seedMessage('');
  if (!pickingSeed && seedStatus.textContent && ['NO_MATCH', 'SEED_MISMATCH'].includes(live?.localization)) {
    seedMessage('Diamkan kursi, lalu tandai ulang titik dan arah.');
  }
  latestPose = pose;
  if (!sglcEntered && pose && (isInsideSglc(pose) || hasEnteredSglc(pose) ||
      ['SGLC_TANJAKAN', 'SGLC_P3'].includes(live?.sglc_phase))) {
    sglcEntered = true;
  }
  updateMapView({ refreshGoal: false });
  manualRamp.receive(live);
  navigation.receive(live);
  el('connection').textContent = connected ? 'Monitor terhubung' : 'Monitor offline';
  el('connection').classList.toggle('online', connected);
  el('sensor').textContent = live?.points == null ? 'Menunggu data' :
    latestScan.length ? 'Aktif' : 'Tanpa pantulan';
  el('sensor').hidden = mapOnly && latestScan.length > 0;
  el('sensor').classList.toggle('live', live?.points != null);
  el('location').textContent = pose ? 'Posisi terlacak' : live?.map_status === 'Peta ROS berbeda' ?
    live.map_status : live?.localization || live?.map_status || 'Menunggu posisi';
  el('xy').textContent = pose ? pose.slice(0, 2).map(value => formatMeters.format(value)).join(' / ') + ' m' : '';
  drawRadar(radar, latestScan);
}

el('fit').addEventListener('click', () => map.fitCampus());
openSglc.addEventListener('click', () => {
  navigation.cancelPick();
  previewSglc = true;
  browsingCampus = false;
  updateMapView();
  exitSglc.focus();
});
exitSglc.addEventListener('click', () => {
  navigation.cancelPick();
  previewSglc = false;
  browsingCampus = true;
  updateMapView({ fitCampus: true });
  el('places').querySelector('summary').focus();
});
returnSglc.addEventListener('click', () => {
  navigation.cancelPick();
  browsingCampus = false;
  updateMapView();
  exitSglc.focus();
});
el('zoom-in').addEventListener('click', () => map.zoomBy(1));
el('zoom-out').addEventListener('click', () => map.zoomBy(-1));
const places = el('places');
document.addEventListener('pointerdown', event => {
  if (!places.contains(event.target)) places.open = false;
});
places.addEventListener('keydown', event => {
  if (event.key === 'Escape') {
    places.open = false;
    places.querySelector('summary').focus();
  }
});
destinations.addEventListener('change', () => {
  places.open = false;
  if (destinations.value) chooseDestination(destinations.value);
  else {
    destination = null;
    points.value = '';
    updateWaypoint();
    updateRoute(false);
  }
});
points.addEventListener('change', updateWaypoint);
mapWaypoint.addEventListener('change', () => {
  places.open = false;
  points.value = mapWaypoint.value;
  if (destination) updateWaypoint();
});
new ResizeObserver(() => drawRadar(radar, latestScan)).observe(radar);
el('save').addEventListener('click', () => {
  const waypoint = selectedWaypoint();
  if (!waypoint || !destination) return;
  const next = { ...saved, [destination.properties.legacyKey]: waypoint.id };
  try {
    localStorage.setItem(key, JSON.stringify(next));
    saved = next;
    el('download').disabled = false;
    el('status').textContent = 'Tersimpan di browser.';
  } catch {
    el('status').textContent = 'Browser gagal menyimpan pilihan.';
  }
});
el('download').addEventListener('click', () => {
  const waypoint = selectedWaypoint();
  if (!waypoint || !destination || saved[destination.properties.legacyKey] !== waypoint.id) return;
  const goal = {
    destination: destination.properties.legacyKey, frame_id: 'map', map_sha256: loop.map_sha256,
    waypoint_id: waypoint.id, xy_m: waypoint.xy_m, yaw_deg: waypoint.yaw_deg,
    source: 'manual_web_selection', scope: 'preview',
  };
  const url = URL.createObjectURL(new Blob([JSON.stringify(goal, null, 2)], { type: 'application/json' }));
  const link = document.createElement('a');
  link.href = url;
  link.download = `tujuan-${goal.destination}.json`;
  link.click();
  setTimeout(() => URL.revokeObjectURL(url), 1000);
});

async function start() {
  try {
    const campus = await loadCampus();
    const router = buildCampusRouter(campus.roads);
    const features = new Map(campus.buildings.features.map(feature => [feature.id, feature]));
    const registered = Object.entries(campus.roads.nodes).map(([id, [lat, lng]]) => [id, latLngToMap({ lat, lng }, campus.registration)]);
    campusRouter = (id, pose) => {
      const goal = features.get(id)?.properties.mapAccess?.node;
      if (!goal || !pose) return [];
      let start, best = 15;
      for (const [key, xy] of registered) {
        const distance = Math.hypot(pose[0] - xy[0], pose[1] - xy[1]);
        if (distance < best) { start = key; best = distance; }
      }
      if (!start) return [];
      return router(start, goal)?.points.map(([lat, lng]) => latLngToMap({ lat, lng }, campus.registration)) ?? [];
    };
    map.setCampus(campus, chooseDestination);
    navigation.setMap(null);
    const refreshChargers = async () => {
      try {
        const response = await fetch('/api/chargers', { cache: 'no-store', signal: AbortSignal.timeout(3000) });
        if (!response.ok) return;
        const data = await response.json();
        map.showChargers(data.chargers, point => {
          if (pickingSeed) return;
          if (navigation.selectCharger(point)) {
            destination = null;
            points.value = '';
            mapWaypoint.value = '';
            updateRoute(false);
          }
        });
      } catch {}
    };
    void refreshChargers();
    window.addEventListener('focus', refreshChargers);
    window.addEventListener('storage', event => {
      if (event.key === 'teknik.chargers.updated') void refreshChargers();
    });
    try {
      const response = await fetch('./data/nav2-sglc.json', { cache: 'no-cache' });
      if (!response.ok) throw new Error(`Nav2 map metadata HTTP ${response.status}`);
      const meta = await response.json();
      const readOptional = path => fetch(path, { cache: 'no-cache' })
        .then(response => response.ok ? response.json() : null)
        .catch(() => null);
      const [base, draft, boundary] = await Promise.all([
        readOptional('./data/sglc-walls-full.json'),
        readOptional('./data/sglc-walls-koreksi.json'),
        readOptional('./data/batas-sglc.json'),
      ]);
      if (boundary?.map_sha256 === meta.map_sha256 && boundary.frame_id === 'map' &&
          boundary.units === 'm' && Array.isArray(boundary.polygon) && boundary.polygon.length >= 4 &&
          boundary.polygon.every(point => Array.isArray(point) && point.length === 2 && point.every(Number.isFinite)) &&
          boundary.polygon[0].every((value, index) => value === boundary.polygon.at(-1)[index])) {
        sglcBoundary = boundary.polygon;
      }
      map.setNav2Map(meta, `./data/${meta.map_image}`, base, boundary, draft);
      nav2Meta = meta;
      navigation.setMap(nav2Meta);
    } catch (error) {
      console.warn('Nav2 SGLC overlay tidak tersedia:', error);
      el('data-status').textContent = 'Overlay Nav2 SGLC tidak tersedia; peta kampus tetap aktif.';
      el('data-status').hidden = false;
    }
    destinations.add(new Option('Pilih gedung', ''));
    for (const feature of campus.buildings.features) {
      buildings.set(feature.id, feature);
      const name = feature.properties.label;
      destinations.add(new Option(name, feature.id));
    }
    map.fitCampus();
    updateMapView();
  } catch (error) {
    el('data-status').textContent = 'Data gedung atau jaringan jalan gagal dimuat.';
    el('data-status').hidden = false;
    console.error(error);
  }
}
start();
const stopLive = subscribeLive(showLive);
window.addEventListener('pagehide', event => {
  if (!event.persisted) stopLive();
});
