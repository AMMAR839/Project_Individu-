const meters = ([lat1, lon1], [lat2, lon2]) => {
  const longitudeScale = 111195 * Math.cos((lat1 + lat2) * Math.PI / 360);
  return Math.hypot((lat1 - lat2) * 111195, (lon1 - lon2) * longitudeScale);
};

export function buildCampusRouter(graph) {
  const nodes = new Map(Object.entries(graph.nodes));
  const links = new Map();
  function addLink(start, next, edge) {
    if (!links.has(start)) links.set(start, []);
    links.get(start).push({ next, ...edge });
  }

  for (const way of graph.ways) {
    for (let index = 1; index < way.nodes.length; index++) {
      const from = way.nodes[index - 1];
      const to = way.nodes[index];
      if (!nodes.has(from) || !nodes.has(to) || from === to) continue;
      const edge = {
        distance: meters(nodes.get(from), nodes.get(to)),
        restricted: way.restricted,
      };
      addLink(from, to, edge);
      addLink(to, from, edge);
    }
  }

  return (start, goal) => {
    if (!links.has(start) || !links.has(goal)) return null;

    const cost = new Map([[start, 0]]);
    const pending = new Set([start]);
    const cameFrom = new Map();
    while (pending.size > 0) {
      let current;
      for (const id of pending) {
        if (current === undefined || cost.get(id) < cost.get(current)) current = id;
      }
      if (current === goal) {
        let length = 0;
        let restricted = false;
        const path = [nodes.get(goal)];
        while (current !== start) {
          const edge = cameFrom.get(current);
          length += edge.distance;
          restricted ||= edge.restricted;
          current = edge.previous;
          path.push(nodes.get(current));
        }
        return { points: path.reverse(), length, restricted };
      }
      pending.delete(current);
      for (const edge of links.get(current)) {
        // Keep limited-access campus sections visible when no public connection exists.
        const candidate = cost.get(current) + edge.distance * (edge.restricted ? 2 : 1);
        if (candidate >= (cost.get(edge.next) ?? Infinity)) continue;
        cost.set(edge.next, candidate);
        cameFrom.set(edge.next, { ...edge, previous: current });
        pending.add(edge.next);
      }
    }
    return null;
  };
}
