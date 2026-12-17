const el = id => document.getElementById(id);
const meters = new Intl.NumberFormat('id-ID', { maximumFractionDigits: 1 });

// Project the tracked chair onto the distance along the Nav2 line, including bends.
export function positionAlongPath(path, pose) {
  let length = 0, position = 0, nearest = Infinity;
  for (let i = 1; i < path.length; i++) {
    const [x, y] = path[i - 1];
    const dx = path[i][0] - x, dy = path[i][1] - y;
    const segment = Math.hypot(dx, dy);
    if (segment === 0) continue;
    const t = Math.max(0, Math.min(1, ((pose[0] - x) * dx + (pose[1] - y) * dy) / segment ** 2));
    const offset = Math.hypot(pose[0] - x - t * dx, pose[1] - y - t * dy);
    if (offset < nearest) {
      nearest = offset;
      position = length + t * segment;
    }
    length += segment;
  }
  return { length, position, nearest };
}

export function setupManualRamp(map) {
  const form = el('ramp-form');
  const ramp = el('ramp-id');
  const fields = ['ramp-x', 'ramp-y', 'ramp-yaw'].map(el);
  const send = el('ramp-send');
  const state = el('ramp-state');
  const progress = el('ramp-progress');
  const distance = el('ramp-distance');
  let live, targets, displayed, mission, drawnPath;
  let sending = false;

  function readGoal() {
    if (!form.reportValidity()) return null;
    const [x, y, yaw_deg] = fields.map(input => input.valueAsNumber);
    return { ramp: ramp.value, x, y, yaw_deg };
  }

  function draw(goal, path, focus = false) {
    if (displayed !== goal || drawnPath !== path || focus) map.showManual(goal, path ?? [], focus);
    displayed = goal;
    drawnPath = path;
  }

  function refreshButton() {
    send.disabled = sending || ramp.value !== 'C1' || !live?.manual_ready;
  }

  function preset(indoor = false) {
    const option = targets?.ramps.find(item => item.id === ramp.value);
    if (!option) return;
    const pose = option.id === 'C1' ? (indoor ? targets.indoor : targets.p3)
      : (indoor ? option.target_2m : option.door);
    [pose[0], pose[1], pose[2] * 180 / Math.PI].forEach((value, i) => {
      fields[i].value = value.toFixed(3);
    });
    refreshButton();
    state.textContent = option.id === 'C1'
      ? 'C1 menerima goal P3 atau titik lorong. Di lorong, Nav2 memakai arah jalur tersimpan.'
      : `${option.id} tersedia untuk penandaan. Rute naik fisik belum tersedia.`;
  }

  ramp.addEventListener('change', () => preset());
  el('ramp-top').addEventListener('click', () => preset());
  el('ramp-indoor').addEventListener('click', () => preset(true));
  el('ramp-mark').addEventListener('click', () => {
    const goal = readGoal();
    if (!goal) return;
    draw(goal, null, true);
    if (!mission) state.textContent = `Titik dan arah ${goal.ramp} ditandai di peta.`;
  });
  form.addEventListener('submit', async event => {
    event.preventDefault();
    if (send.disabled) return;
    const goal = readGoal();
    if (!goal) return;
    sending = true;
    refreshButton();
    try {
      const response = await fetch('/api/manual-goal', {
        method: 'POST', headers: { 'Content-Type': 'application/json' }, body: JSON.stringify(goal),
        signal: AbortSignal.timeout(2000),
      });
      const result = await response.json();
      state.textContent = result.message;
      if (response.ok) {
        mission = { goal, minimumSequence: result.path_seq, path: null, moving: false, completed: false };
        draw(goal, null, true);
        progress.hidden = distance.hidden = true;
      }
    } catch {
      state.textContent = 'Konfirmasi goal belum diterima. Periksa status Nav2.';
    } finally {
      sending = false;
      refreshButton();
    }
  });

  fetch('/api/manual-targets', { signal: AbortSignal.timeout(3000) }).then(response => {
    if (!response.ok) throw new Error('Titik SGLC belum tersedia');
    return response.json();
  }).then(result => {
    targets = result;
    preset();
  }).catch(() => {
    state.textContent = 'Titik SGLC belum tersedia. Muat ulang dashboard setelah monitor terhubung.';
  });

  function receive(snapshot) {
    live = snapshot;
    refreshButton();
    if (!mission || sending || mission.completed) return;
    const path = live?.nav_path;
    const matching = live?.path_seq > mission.minimumSequence && path?.length >= 2
      && Math.hypot(path.at(-1)[0] - mission.goal.x, path.at(-1)[1] - mission.goal.y) <= .30;
    const active = live?.control_mode === 'AUTO';
    const arrived = mission.moving && live?.pose &&
      (live.sglc_phase === 'SGLC_SELESAI' || live.start_status === 'REPLAY_DONE') &&
      Math.hypot(live.pose[0] - mission.goal.x, live.pose[1] - mission.goal.y) <= .60;
    if (arrived) {
      mission.completed = true;
      draw(null, null);
      progress.hidden = distance.hidden = true;
      state.textContent = 'Tujuan tercapai.';
      return;
    }
    if (!matching || !live.pose) {
      state.textContent = !live?.pose ? 'Menunggu posisi aktual kursi.'
        : mission.moving ? 'Jalur aktif tidak tersedia. Kemajuan dijeda.' : 'Menunggu rute Nav2 untuk goal ini.';
      return;
    }
    if (!mission.path || (!mission.moving && mission.sequence !== live.path_seq)) {
      mission.path = path;
      mission.sequence = live.path_seq;
    }
    if (!mission.moving && !active) {
      draw(mission.goal, null);
      state.textContent = live.start_status === 'SGLC_START_READY' ? 'Rute siap. Tekan Y pada gamepad.'
        : live.start_status === 'REPLAY_APPROACH_NO_PATH' ? 'Nav2 belum menemukan sambungan ke ramp.'
        : 'Nav2 sedang memeriksa kesiapan rute.';
      return;
    }
    if (!active && !arrived) {
      state.textContent = 'AUTO berhenti. Kemajuan terakhir dipertahankan.';
      return;
    }
    mission.moving = true;
    const { position, length, nearest } = positionAlongPath(mission.path, live.pose);
    if (!arrived && (nearest > .8 || length === 0)) {
      state.textContent = 'Posisi berada di luar garis rute. Kemajuan dijeda.';
      return;
    }
    mission.completed = Boolean(arrived);
    progress.hidden = distance.hidden = false;
    progress.value = arrived ? 100 : Math.min(99, Math.floor(100 * position / length));
    distance.textContent = `${progress.value}% · sisa sekitar ${meters.format(arrived ? 0 : length - position)} m`;
    state.textContent = arrived ? 'Tujuan tercapai.' : 'AUTO berjalan. Kemajuan mengikuti posisi LiDAR.';
  }

  return {
    receive,
    clear() {
      mission = null;
      draw(null, null);
      progress.hidden = distance.hidden = true;
    },
  };
}
