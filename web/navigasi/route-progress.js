const distance = (a, b) => Math.hypot(b[0] - a[0], b[1] - a[1]);

export function sameRoute(a, b) {
  return a.length === b.length && a.every((point, i) => distance(point, b[i]) < .01);
}

export function trackRoute(path, pose, progress = 0, lookAhead = 6) {
  let length = 0;
  let nearest = Infinity;
  let position = progress;
  for (let i = 1; i < path.length; i++) {
    const [x, y] = path[i - 1];
    const dx = path[i][0] - x, dy = path[i][1] - y;
    const segment = Math.hypot(dx, dy);
    if (!segment) continue;
    if (length + segment >= progress - 1 && length <= progress + lookAhead) {
      const t = Math.max(0, Math.min(1, ((pose[0] - x) * dx + (pose[1] - y) * dy) / segment ** 2));
      const offset = Math.hypot(pose[0] - x - t * dx, pose[1] - y - t * dy);
      if (offset < nearest && length + t * segment <= progress + lookAhead) {
        nearest = offset;
        position = length + t * segment;
      }
    }
    length += segment;
  }
  return nearest <= .9 ? Math.max(progress, position) : progress;
}

export function splitRoute(path, progress) {
  if (!path.length || progress <= 0) return { travelled: [], remaining: path };
  let length = 0;
  for (let i = 1; i < path.length; i++) {
    const segment = distance(path[i - 1], path[i]);
    if (!segment) continue;
    if (length + segment >= progress) {
      const t = (progress - length) / segment;
      const point = path[i - 1].map((value, axis) => value + t * (path[i][axis] - value));
      return { travelled: [...path.slice(0, i), point], remaining: [point, ...path.slice(i)] };
    }
    length += segment;
  }
  return { travelled: path, remaining: [] };
}
