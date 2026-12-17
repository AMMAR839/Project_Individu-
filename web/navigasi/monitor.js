export function drawRadar(canvas, points) {
  const { width, height } = canvas.getBoundingClientRect();
  if (width < 10 || height < 10) return;
  const dpr = Math.min(2, window.devicePixelRatio || 1);
  const pixelsWide = Math.round(width * dpr);
  const pixelsHigh = Math.round(height * dpr);
  if (canvas.width !== pixelsWide || canvas.height !== pixelsHigh) {
    canvas.width = pixelsWide;
    canvas.height = pixelsHigh;
  }
  const ctx = canvas.getContext('2d');
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  ctx.clearRect(0, 0, width, height);
  const cx = width / 2;
  const cy = height / 2;
  const scale = Math.max(1, (Math.min(width, height) / 2 - 30) / 4);
  const project = (forward, left) => [cx - left * scale, cy - forward * scale];
  ctx.strokeStyle = '#465151';
  ctx.beginPath();
  ctx.moveTo(...project(-4, 0));
  ctx.lineTo(...project(4, 0));
  ctx.moveTo(...project(0, 4));
  ctx.lineTo(...project(0, -4));
  ctx.stroke();
  ctx.strokeStyle = '#414c4d';
  ctx.fillStyle = '#a7b4b4';
  ctx.font = '11px system-ui';
  ctx.textAlign = 'center';
  const [center, top] = project(4, 0);
  ctx.fillText('DEPAN', center, top - 12);
  for (let distance = 1; distance <= 4; distance++) {
    ctx.beginPath();
    ctx.arc(cx, cy, distance * scale, 0, Math.PI * 2);
    ctx.stroke();
    if (distance === 2) {
      const [x, y] = project(-distance, 0);
      ctx.fillText(distance + ' m', x + 15, y + 13);
    }
  }

  ctx.fillStyle = '#f8b959';
  for (const [x, y] of points) {
    const [px, py] = project(x, y);
    ctx.beginPath();
    ctx.arc(px, py, 2.5, 0, Math.PI * 2);
    ctx.fill();
  }

  const chairHeight = Math.max(36, Math.min(52, scale * 1.42));
  const chairWidth = chairHeight * .72;
  const chairLeft = cx - chairWidth / 2;
  const chairTop = cy - chairHeight / 2;
  ctx.fillStyle = '#24394e';
  ctx.fillRect(chairLeft, chairTop, chairWidth, chairHeight);
  ctx.strokeStyle = '#a7bbcc';
  ctx.lineWidth = 2;
  ctx.strokeRect(chairLeft, chairTop, chairWidth, chairHeight);
  ctx.fillStyle = '#fff';
  ctx.beginPath();
  ctx.moveTo(cx, cy - 11);
  ctx.lineTo(cx + 9, cy - 2);
  ctx.lineTo(cx + 3, cy - 2);
  ctx.lineTo(cx + 3, cy + 10);
  ctx.lineTo(cx - 3, cy + 10);
  ctx.lineTo(cx - 3, cy - 2);
  ctx.lineTo(cx - 9, cy - 2);
  ctx.closePath();
  ctx.fill();
  ctx.lineWidth = 1;
}

export function subscribeLive(receive) {
  const controller = new AbortController();
  let timer;

  async function refresh() {
    try {
      const response = await fetch('/api/live', {
        cache: 'no-store',
        signal: AbortSignal.any([controller.signal, AbortSignal.timeout(1200)]),
      });
      if (!response.ok) throw new Error('Dashboard offline');
      receive(await response.json());
    } catch {
      if (!controller.signal.aborted) receive(null);
    } finally {
      if (!controller.signal.aborted) timer = setTimeout(refresh, 250);
    }
  }

  refresh();
  return () => {
    controller.abort();
    clearTimeout(timer);
  };
}
