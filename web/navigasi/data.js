import { route as loop } from './rute.js';

export { loop };

async function readJson(path) {
  const response = await fetch(path, { cache: 'no-cache', signal: AbortSignal.timeout(5000) });
  if (!response.ok) throw new Error(`Gagal membaca ${path} (${response.status})`);
  return response.json();
}

export async function loadCampus() {
  const [buildings, registration, catalog, roads] = await Promise.all([
    readJson('./data/gedung.geojson'),
    readJson('./data/referensi-map.json'),
    readJson('./data/katalog.json'),
    readJson('./data/jalan-kampus.json'),
  ]);
  return { buildings, registration, roads, defaultDestination: catalog.defaultDestination };
}

// Inverse of the existing backend ENU-to-map rotation. Leaflet takes lat/lon.
export function mapToLatLng([x, y], registration) {
  const [refLon, refLat] = registration.reference;
  const [metersLon, metersLat] = registration.meters_per_degree;
  const [east, north] = registration.rotation;
  const dx = x - registration.shift[0];
  const dy = y - registration.shift[1];
  return [refLat + (dx * north[0] + dy * north[1]) / metersLat,
    refLon + (dx * east[0] + dy * east[1]) / metersLon];
}

export function latLngToMap({ lat, lng }, registration) {
  const [refLon, refLat] = registration.reference;
  const [metersLon, metersLat] = registration.meters_per_degree;
  const [east, north] = registration.rotation;
  const e = (lng - refLon) * metersLon;
  const n = (lat - refLat) * metersLat;
  return [registration.shift[0] + east[0] * e + north[0] * n,
    registration.shift[1] + east[1] * e + north[1] * n];
}
