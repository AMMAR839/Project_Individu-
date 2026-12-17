import { latLngToMap, mapToLatLng } from './data.js?v=4';

const L = window.L;
const defaultCenter = [-7.7654, 110.3722];
const tileNotice = document.getElementById('map-status');
const modeBadge = document.getElementById('map-mode');

// Fold perpendicular wall segments onto one axis, weighted by length.
function wallAxis(lines) {
  let dx = 0, dy = 0;
  for (const line of lines) {
    for (let i = 1; i < line.length; i++) {
      const x = line[i][0] - line[i-1][0], y = line[i][1] - line[i-1][1];
      const angle = 4 * Math.atan2(y, x);
      dx += Math.hypot(x, y) * Math.cos(angle);
      dy += Math.hypot(x, y) * Math.sin(angle);
    }
  }
  return Math.atan2(dy, dx) / 4;
}

function tidyWalls(lines, axis, maxShift = 2) {
  const c = Math.cos(axis), s = Math.sin(axis);
  return lines.map(line => {
    const local = line.map(([x,y]) => [c*x+s*y, c*y-s*x]);
    const result = local.map(point => point.slice());
    // Align consecutive segments as a unit, keeping separate doorways open.
    for (const k of [0, 1]) {
      let start = 0;
      for (let i = 1; i <= local.length; i++) {
        const a = local[i-1], b = local[i];
        if (b && Math.abs(a[k] - b[k]) <= Math.min(2 * maxShift, .27 * Math.abs(a[1-k] - b[1-k]))) continue;
        const run = local.slice(start, i).map(point => point[k]);
        const mid = (Math.max(...run) + Math.min(...run)) / 2;
        if (Math.max(...run) - mid <= maxShift) {
          for (let j = start; j < i; j++) result[j][k] = mid;
        }
        start = i;
      }
    }
    const last = local.length - 1;
    if (line.length > 3 && Math.hypot(local[0][0] - local[last][0], local[0][1] - local[last][1]) < .1) {
      for (const k of [0, 1]) {
        const firstEdge = Math.abs(local[1][k] - local[0][k]);
        const lastEdge = Math.abs(local[last-1][k] - local[last][k]);
        const corner = firstEdge < lastEdge ? result[0][k] : result[last][k];
        result[0][k] = result[last][k] = corner;
      }
    }
    return result.map(([x,y]) => [c*x-s*y, s*x+c*y]);
  });
}

function displayWalls(data, meta, draft) {
  if (!data || data.map_sha256 !== meta.map_sha256 ||
      !Array.isArray(data.crop) || data.crop.length !== 4 || !data.crop.every(Number.isFinite) ||
      typeof data.unknown !== 'string' || typeof data.walls !== 'string') return null;
  const manual = draft?.map_sha256 === meta.map_sha256 &&
    JSON.stringify(draft.crop) === JSON.stringify(data.crop) && typeof draft.walls === 'string';
  const manualWalls = new Path2D();
  let axis;
  if (manual) {
    // Preserve shapes changed in the editor, discarding the untouched automatic outlines.
    const originals = new Map();
    const polygons = path => path.match(/M[^M]*Z/g) ?? [];
    for (const polygon of polygons(data.walls)) {
      originals.set(polygon, (originals.get(polygon) ?? 0) + 1);
    }
    for (const polygon of polygons(draft.walls)) {
      const count = originals.get(polygon) ?? 0;
      if (count) originals.set(polygon, count - 1);
      else manualWalls.addPath(new Path2D(polygon));
    }
    const lines = (draft.open_lines ?? []).filter(line => Array.isArray(line) && line.length > 1 &&
      line.every(point => Array.isArray(point) && point.length === 2 && point.every(Number.isFinite)));
    if (lines.length) axis = wallAxis(lines);
    for (const line of tidyWalls(lines, axis)) {
      manualWalls.moveTo(...line[0]);
      for (const point of line.slice(1)) manualWalls.lineTo(...point);
    }
  }
  return { crop: data.crop, unknown: new Path2D(data.unknown),
    walls: new Path2D(manual ? '' : data.walls), manualWalls, axis };
}

function displayBoundary(data, meta, axis) {
  if (data?.purpose !== 'sglc_display_boundary' || data.frame_id !== 'map' ||
      data.units !== 'm' || data.map_sha256 !== meta.map_sha256 ||
      !Array.isArray(data.polygon) || data.polygon.length < 4 ||
      !data.polygon.every(point => Array.isArray(point) && point.length === 2 && point.every(Number.isFinite))) return null;
  const polygon = data.polygon;
  if (polygon[0].some((value, index) => value !== polygon.at(-1)[index])) return null;
  const [ox, oy] = meta.origin;
  const pixels = polygon.map(([x, y]) => [(x - ox) / meta.resolution, meta.height - (y - oy) / meta.resolution]);
  const outline = Number.isFinite(axis) ? tidyWalls([pixels], axis, 4)[0] : pixels;
  return new Path2D('M' + outline.map(point => point.join(',')).join('L') + 'Z');
}

// A small canvas layer is used instead of Leaflet's imageOverlay because the
// Nav2 grid is in local metres while the outside map is WGS84. The registration
// transform is affine, so the raster can be drawn directly into the map view.
const Nav2Raster = L.Layer.extend({
  initialize(image, meta, project, plan, boundary) {
    this.image = image;
    this.meta = meta;
    this.project = project;
    this.plan = plan;
    this.boundary = boundary;
  },
  onAdd(map) {
    this.map = map;
    this.canvas = L.DomUtil.create('canvas', 'nav2-raster');
    this.canvas.setAttribute('aria-hidden', 'true');
    this.canvas.style.pointerEvents = 'none';
    map.getPane('overlayPane').appendChild(this.canvas);
    this.image.addEventListener('load', () => this.redraw(), { once: true });
    map.on('move zoom resize', this.redraw, this);
    this.redraw();
  },
  onRemove(map) {
    map.off('move zoom resize', this.redraw, this);
    this.canvas?.remove();
    this.canvas = null;
  },
  redraw() {
    if (!this.canvas || !this.image.complete || !this.image.naturalWidth) return;
    const size = this.map.getSize();
    L.DomUtil.setPosition(this.canvas, this.map.containerPointToLayerPoint([0, 0]));
    const dpr = Math.min(2, window.devicePixelRatio || 1);
    this.canvas.width = Math.max(1, Math.round(size.x * dpr));
    this.canvas.height = Math.max(1, Math.round(size.y * dpr));
    this.canvas.style.width = `${size.x}px`;
    this.canvas.style.height = `${size.y}px`;
    const ctx = this.canvas.getContext('2d');
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    ctx.clearRect(0, 0, size.x, size.y);
    const { origin, resolution, width, height } = this.meta;
    const ox = origin[0];
    const oy = origin[1];
    const sx = width * resolution;
    const sy = height * resolution;
    // map.pgm row 0 is the north edge, therefore the source top-left is
    // (ox, oy + sy), not (ox, oy).
    const topLeft = this.map.latLngToContainerPoint(this.project([ox, oy + sy]));
    const topRight = this.map.latLngToContainerPoint(this.project([ox + sx, oy + sy]));
    const bottomLeft = this.map.latLngToContainerPoint(this.project([ox, oy]));
    ctx.setTransform(
      dpr * (topRight.x - topLeft.x) / this.image.naturalWidth,
      dpr * (topRight.y - topLeft.y) / this.image.naturalWidth,
      dpr * (bottomLeft.x - topLeft.x) / this.image.naturalHeight,
      dpr * (bottomLeft.y - topLeft.y) / this.image.naturalHeight,
      dpr * topLeft.x,
      dpr * topLeft.y,
    );
    const boundary = this.smooth ? null : this.boundary;
    ctx.save();
    if (boundary) ctx.clip(boundary);
    if (this.plan && !this.smooth) {
      ctx.fillStyle = '#fffefa';
      ctx.fillRect(...this.plan.crop);
      ctx.fillStyle = '#f9f9f7';
      ctx.fill(this.plan.unknown, 'evenodd');
      ctx.fillStyle = '#39494f';
      ctx.fill(this.plan.walls, 'evenodd');
      const pixel = dpr / Math.hypot(ctx.getTransform().a, ctx.getTransform().b);
      const width = Math.min(6, Math.max(2.5, 1.25 / pixel));
      ctx.lineJoin = 'miter';
      ctx.miterLimit = 2;
      ctx.lineCap = 'square';
      ctx.strokeStyle = '#263e52';
      ctx.lineWidth = width * pixel;
      ctx.stroke(this.plan.manualWalls);
      ctx.strokeStyle = '#526c80';
      ctx.lineWidth = (width - 1.5) * pixel;
      ctx.stroke(this.plan.manualWalls);
    } else {
      ctx.imageSmoothingEnabled = Boolean(this.smooth);
      ctx.imageSmoothingQuality = 'medium';
      ctx.globalAlpha = .92;
      ctx.drawImage(this.image, 0, 0);
    }
    ctx.restore();
    if (boundary) {
      ctx.strokeStyle = '#8399a9';
      ctx.lineWidth = 1.5 * dpr / Math.hypot(ctx.getTransform().a, ctx.getTransform().b);
      ctx.stroke(boundary);
    }
  },
});

export function createCampusMap() {
  const map = L.map('map', { zoomControl: false, attributionControl: false, maxZoom: 21, zoomSnap: .25 });
  map.setView(defaultCenter, 18);
  new ResizeObserver(() => map.invalidateSize({ pan: false })).observe(map.getContainer());
  const tiles = L.tileLayer('https://tile.openstreetmap.org/{z}/{x}/{y}.png', {
    maxNativeZoom: 19,
    maxZoom: 21,
    attribution: '&copy; <a href="https://www.openstreetmap.org/copyright">OpenStreetMap</a>',
  });
  let receivedTiles = false;
  let offlineRequested = false;
  let fallbackRaster;
  function updateBasemap() {
    const useFallback = !nav2Mode && offlineRequested && !receivedTiles && fallbackRaster;
    if (useFallback) {
      fallbackRaster.addTo(map);
      modeBadge.textContent = 'Kampus Teknik · peta LiDAR';
      tileNotice.textContent = 'Peta LiDAR lokal';
      tileNotice.hidden = false;
    } else {
      fallbackRaster?.remove();
      if (!nav2Mode) modeBadge.textContent = 'Kampus Teknik';
      if (receivedTiles || nav2Mode) tileNotice.hidden = true;
    }
  }
  tiles.on('tileload', () => {
    receivedTiles = true;
    updateBasemap();
  });
  tiles.on('tileerror', () => {
    if (!receivedTiles) {
      offlineRequested = true;
      tileNotice.textContent = 'Peta dasar offline';
      tileNotice.hidden = false;
      updateBasemap();
    }
  });
  setTimeout(() => {
    if (!receivedTiles) {
      offlineRequested = true;
      updateBasemap();
    }
  }, 2500);
  for (const [name, height] of [['buildings', 410], ['route', 430]]) {
    map.createPane(name).style.zIndex = height;
  }

  let campusBounds;
  let project;
  let buildingLayers;
  let chair;
  let tilesVisible = true;
  let nav2Raster;
  let nav2Mode = false;
  tiles.addTo(map);
  let registration, goalPicker;
  let sglcBounds, campusRegistration, indoorRegistration;
  const chargerPositions = new WeakMap();
  let initialPosePicker;
  let seedView;
  const landmarkLabels = L.layerGroup();
  let initialPoseDrag;
  const mapElement = map.getContainer();
  const mapPanel = mapElement.closest('.map-panel');
  const manual = L.layerGroup().addTo(map);
  const mission = L.layerGroup().addTo(map);
  const chargers = L.layerGroup().addTo(map);
  const initialPose = L.layerGroup().addTo(map);
  map.on('click', event => {
    if (!registration) return;
    if (seedView === 'campus') {
      map.setView(event.latlng, Math.max(map.getZoom(), 19), { animate: false });
      return;
    }
  });
  const posePoint = event => latLngToMap(map.mouseEventToLatLng(event), registration);
  mapElement.addEventListener('pointerdown', event => {
    const picker = initialPosePicker || goalPicker;
    if (!picker || !registration || !event.isPrimary || event.button !== 0 ||
        event.target.closest('.leaflet-control')) return;
    initialPoseDrag = { id: event.pointerId, start: posePoint(event), picker,
      x: event.clientX, y: event.clientY };
    mapElement.setPointerCapture(event.pointerId);
    picker(initialPoseDrag.start, null);
  });
  function dragEnd(event) {
    const drag = initialPoseDrag;
    if (drag.picker === goalPicker && Math.hypot(event.clientX - drag.x, event.clientY - drag.y) < 6) return null;
    return posePoint(event);
  }
  mapElement.addEventListener('pointermove', event => {
    if (initialPoseDrag?.id === event.pointerId) {
      initialPoseDrag.picker(initialPoseDrag.start, dragEnd(event));
    }
  });
  mapElement.addEventListener('pointerup', event => {
    if (initialPoseDrag?.id !== event.pointerId) return;
    initialPoseDrag.picker(initialPoseDrag.start, dragEnd(event), true);
    initialPoseDrag = null;
  });
  mapElement.addEventListener('lostpointercapture', event => {
    if (initialPoseDrag?.id !== event.pointerId) return;
    initialPoseDrag.picker(initialPoseDrag.start, null);
    initialPoseDrag = null;
  });
  const buildingStyle = active => active
    ? { color: '#a55306', fillColor: '#ffbf47', fillOpacity: .49, weight: 3.5 }
    : { color: '#66788f', fillColor: '#9cb3c8', fillOpacity: .25, weight: 1.6 };

  function setCampus(campus, select) {
    registration = campusRegistration = campus.registration;
    project = point => mapToLatLng(point, registration);
    buildingLayers = L.geoJSON(campus.buildings, {
      pane: 'buildings',
      bubblingMouseEvents: false,
      style: () => buildingStyle(false),
      onEachFeature(feature, layer) {
        const label = document.createElement('span');
        label.textContent = feature.properties.label;
        const choose = event => {
          if (seedView === 'campus') {
            map.setView(layer.getBounds().getCenter(), Math.max(map.getZoom(), 19), { animate: false });
          } else if (!goalPicker) {
            select(feature.id);
          }
        };
        layer.bindTooltip(label, {
          direction: 'center', permanent: true, interactive: true, className: 'campus-label',
        });
        layer.getTooltip().on('click', event => {
          L.DomEvent.stopPropagation(event);
          choose(event);
        });
        layer.on('click', choose);
        layer.on('add', () => {
          const element = layer.getElement();
          if (!element) return;
          element.setAttribute('tabindex', '0');
          element.setAttribute('role', 'button');
          element.setAttribute('aria-label', feature.properties.name);
          element.addEventListener('keydown', event => {
            if (!['Enter', ' '].includes(event.key)) return;
            event.preventDefault();
            event.stopPropagation();
            choose();
          });
        });
      },
    }).addTo(map);
    campusBounds = buildingLayers.getBounds();
    for (const feature of campus.buildings.features) {
      const label = document.createElement('span');
      label.textContent = feature.properties.label;
      L.tooltip({ permanent: true, direction: 'center', interactive: false, className: 'seed-landmark' })
        .setContent(label).setLatLng(L.geoJSON(feature).getBounds().getCenter()).addTo(landmarkLabels);
    }
    nav2Raster?.redraw();
  }

  function setNav2Map(meta, url, plan, boundary, draft) {
    if (!meta || !Array.isArray(meta.origin) || !Number.isFinite(meta.resolution) ||
        !Number.isFinite(meta.width) || !Number.isFinite(meta.height) || !project) return false;
    const image = new Image();
    image.decoding = 'async';
    image.addEventListener('error', () => {
      const notice = document.getElementById('data-status');
      notice.textContent = 'Gambar peta LiDAR gagal dimuat. Muat ulang halaman.';
      notice.hidden = false;
    }, { once: true });
    image.src = url;
    const walls = displayWalls(plan, meta, draft);
    const outline = displayBoundary(boundary, meta, walls?.axis);
    nav2Raster = new Nav2Raster(image, meta, project, walls, outline);
    indoorRegistration = campusRegistration;
    if (outline && Number.isFinite(walls?.axis)) {
      // The map image has Y down. Keep the long facade horizontal and
      // use the same orthogonal transform for display and pointer input.
      const c = Math.cos(walls.axis), s = Math.sin(walls.axis);
      const center = boundary.polygon[0];
      const [lat, lon] = mapToLatLng(center, campusRegistration);
      indoorRegistration = { ...campusRegistration, reference: [lon, lat],
        shift: center, rotation: [[-s, -c], [c, -s]] };
    }
    if (outline) {
      sglcBounds = L.latLngBounds(boundary.polygon.map(xy => mapToLatLng(xy, indoorRegistration)));
    }
    if (nav2Mode) nav2Raster.addTo(map);
    fallbackRaster?.remove();
    fallbackRaster = new Nav2Raster(image, meta, point => project(point), null, null);
    fallbackRaster.smooth = true;
    updateBasemap();
    return true;
  }

  function setMapMode(indoor, pose = null, { overview = false } = {}) {
    const next = indoor && seedView !== 'lidar' ? indoorRegistration : campusRegistration;
    if (indoor === nav2Mode && registration === next) {
      if (indoor && pose) followNav2(pose);
      return;
    }
    if (registration !== next) {
      const center = latLngToMap(map.getCenter(), registration);
      registration = next;
      map.setView(project(center), map.getZoom(), { animate: false });
      chargers.eachLayer(marker => marker.setLatLng(project(chargerPositions.get(marker))));
      if (pose) showPose(pose);
    }
    nav2Mode = indoor;
    updateBasemap();
    mapPanel.classList.toggle('indoor-map', indoor);
    map.setMaxZoom(indoor ? 24 : 21);
    if (indoor) {
      tiles.remove();
      tilesVisible = false;
      buildingLayers?.remove();
      manual.clearLayers();
      nav2Raster?.addTo(map);
      modeBadge.textContent = 'SGLC';
      modeBadge.classList.add('nav2');
      modeBadge.hidden = false;
      if (overview && sglcBounds?.isValid()) {
        map.fitBounds(sglcBounds, { padding: [24, 24], maxZoom: 23.25, animate: false });
      } else if (pose) {
        showPose(pose);
        followNav2(pose, true);
      }
    } else {
      nav2Raster?.remove();
      if (!tilesVisible) {
        tiles.addTo(map);
        tilesVisible = true;
      }
      if (buildingLayers && !map.hasLayer(buildingLayers)) buildingLayers.addTo(map);
      modeBadge.textContent = 'Kampus Teknik';
      modeBadge.classList.remove('nav2');
      modeBadge.hidden = false;
      if (pose) showPose(pose);
      updateBasemap();
    }
  }

  function followNav2(pose, first = false) {
    if (!nav2Mode || !project || !Array.isArray(pose) || pose.length < 2) return;
    const location = project(pose);
    if (first) map.setView(location, Math.max(map.getZoom(), 23.25), { animate: false });
    else map.panTo(location, { animate: false });
  }

  function showSelection(id, focus) {
    if (nav2Mode || !buildingLayers) return;
    let bounds;
    buildingLayers.eachLayer(layer => {
      const selected = layer.feature.id === id;
      layer.setStyle(buildingStyle(selected));
      layer.getTooltip().getElement()?.classList.toggle('selected-label', selected);
      if (selected) bounds = layer.getBounds();
    });
    if (focus && bounds?.isValid()) {
      map.fitBounds(bounds.pad(.1), { padding: [28, 24], maxZoom: 19, animate: false });
    }
  }

  function showPose(pose) {
    if (!project || !Array.isArray(pose) || pose.length < 3 || !pose.every(Number.isFinite)) {
      if (chair) chair.remove();
      return;
    }
    const location = project(pose);
    if (!chair) {
      const icon = L.divIcon({
        className: 'chair-marker',
        html: '<span class="chair-heading" role="img" aria-label="Posisi dan arah hadap kursi roda"></span>',
        iconSize: [30, 30], iconAnchor: [15, 15],
      });
      chair = L.marker(location, { icon, interactive: false, keyboard: false });
    } else {
      chair.setLatLng(location);
    }
    if (!map.hasLayer(chair)) chair.addTo(map);
    const [x, y, yaw] = pose;
    const ahead = project([x + Math.cos(yaw), y + Math.sin(yaw)]);
    const direction = map.project(ahead, 24).subtract(map.project(location, 24));
    const bearing = Math.atan2(direction.x, -direction.y);
    chair.getElement()?.style.setProperty('--chair-bearing', `${bearing}rad`);
    if (nav2Mode && !goalPicker && !seedView) {
      nav2Raster?.redraw();
      followNav2(pose);
    }
  }

  function showManual(goal, path = [], focus = false) {
    manual.clearLayers();
    if (!project || !goal) return;
    const points = path.map(project);
    if (points.length > 1) L.polyline(points, { pane: 'route', color: '#9a400c', weight: 4, interactive: false }).addTo(manual);
    const position = project([goal.x, goal.y]);
    const yaw = goal.yaw_deg * Math.PI / 180;
    const ahead = project([goal.x + 2 * Math.cos(yaw), goal.y + 2 * Math.sin(yaw)]);
    L.polyline([position, ahead], { pane: 'route', color: '#9a400c', weight: 3, interactive: false }).addTo(manual);
    L.circleMarker(position, { pane: 'route', radius: 6, color: '#fff', fillColor: '#9a400c', fillOpacity: 1 })
      .bindTooltip(`Goal ${goal.ramp}`, { direction: 'top' }).addTo(manual);
    if (focus) map.setView(position, Math.max(map.getZoom(), 19), { animate: false });
  }

  return {
    setCampus,
    setNav2Map,
    setMapMode,
    isNav2Mode: () => nav2Mode,
    showSelection,
    showPose,
    showManual,
    onGoalPick(callback) {
      goalPicker = callback;
      if (callback) map.dragging.disable();
      else {
        initialPoseDrag = null;
        if (!initialPosePicker) map.dragging.enable();
      }
      mapElement.classList.toggle('picking-goal', Boolean(callback));
      if (!nav2Mode && nav2Raster) {
        nav2Raster.smooth = Boolean(callback);
        if (callback) {
          buildingLayers?.remove();
          landmarkLabels.addTo(map);
          nav2Raster.addTo(map);
        } else {
          landmarkLabels.remove();
          nav2Raster.remove();
          buildingLayers?.addTo(map);
        }
      }
    },
    setSeedView(view, indoor, pose) {
      seedView = view;
      const precise = view === 'lidar';
      if (nav2Raster) nav2Raster.smooth = precise;
      setMapMode(precise || (!view && indoor), pose);
      if (precise) {
        if (pose) map.setView(project(pose), Math.max(map.getZoom(), 21), { animate: false });
        landmarkLabels.addTo(map);
        modeBadge.textContent = 'Lantai dan dinding · LiDAR';
      } else {
        landmarkLabels.remove();
        if (nav2Mode) modeBadge.textContent = 'SGLC';
      }
      nav2Raster?.redraw();
    },
    onInitialPosePick(callback) {
      initialPosePicker = callback;
      if (callback) map.dragging.disable();
      else {
        initialPoseDrag = null;
        map.dragging.enable();
      }
      mapElement.classList.toggle('picking-initial-pose', Boolean(callback));
    },
    showInitialPose(position, direction) {
      initialPose.clearLayers();
      if (!position) return;
      const options = { pane: 'route', color: '#1759c5', interactive: false };
      L.circleMarker(project(position), { ...options, radius: 6, fillOpacity: 1 }).addTo(initialPose);
      if (!direction) return;
      const yaw = Math.atan2(direction[1] - position[1], direction[0] - position[0]);
      const span = Math.hypot(direction[0] - position[0], direction[1] - position[1]);
      const head = Math.min(2, span / 3);
      const wing = angle => project([direction[0] - head * Math.cos(angle),
        direction[1] - head * Math.sin(angle)]);
      L.polyline([project(position), project(direction)], { ...options, weight: 4 }).addTo(initialPose);
      L.polyline([wing(yaw - .5), project(direction), wing(yaw + .5)], options).addTo(initialPose);
    },
    showChargers(points, select) {
      chargers.clearLayers();
      if (!project) return;
      for (const point of points) {
        const label = document.createElement('span');
        label.textContent = point.label;
        const icon = L.divIcon({ className: 'charger-marker', html: '⚡', iconSize: [26, 26], iconAnchor: [13, 13] });
        const marker = L.marker(project(point.goal), { icon, title: point.label, alt: point.label, zIndexOffset: 180 })
          .bindTooltip(label, { direction: 'top' }).on('click', () => select(point)).addTo(chargers);
        chargerPositions.set(marker, point.goal);
      }
    },
    showMission(goal, path = [], history = [], preview = []) {
      mission.clearLayers();
      if (!project) return;
      const color = nav2Mode ? '#176858' : '#165dcd';
      const style = { pane: 'route', interactive: false, lineCap: 'round', lineJoin: 'round' };
      function line(points, ink, dashArray = null) {
        if (points.length < 2) return;
        const positions = points.map(project);
        L.polyline(positions, { ...style, color: '#fff', opacity: .95, weight: 5.5, dashArray }).addTo(mission);
        L.polyline(positions, { ...style, color: ink, weight: 3.5, dashArray }).addTo(mission);
      }
      line(preview, '#165dcd', '5 8');
      for (const segment of history) line(segment, '#7d8793');
      line(path, color);
      if (!goal) return;
      const location = project(goal);
      L.circleMarker(location, { pane: 'route', radius: 6, color: '#fff',
        fillColor: color, fillOpacity: 1, interactive: false }).addTo(mission);
      if (Number.isFinite(goal[2])) {
        const yaw = goal[2];
        const center = map.project(location, 24);
        const ahead = map.project(project([goal[0] + Math.cos(yaw), goal[1] + Math.sin(yaw)]), 24);
        const angle = Math.atan2(ahead.y - center.y, ahead.x - center.x);
        const arrow = L.divIcon({ className: 'goal-heading', iconSize: [0, 0],
          html: `<span style="transform:rotate(${angle}rad)">➜</span>` });
        L.marker(location, { icon: arrow, interactive: false, keyboard: false, zIndexOffset: 400 }).addTo(mission);
      }
    },
    zoomBy(delta) {
      map.setZoom(map.getZoom() + delta);
    },
    fitCampus() {
      if (campusBounds?.isValid()) {
        map.fitBounds(campusBounds, { padding: [26, 24], maxZoom: 19, animate: false });
      }
      else map.setView(defaultCenter, 18);
    },
  };
}
