// Subdivide only the displayed surface; the solver still uses the original nodes.
export function smoothFlexSurface(triangles, vertexCount) {
  const neighbors = Array.from({length:vertexCount}, () => new Set());
  const edges = new Map();
  const edge = (a, b, opposite) => {
    const key = a < b ? a + ":" + b : b + ":" + a;
    let item = edges.get(key);
    if (!item) {
      item = {a, b, id:vertexCount + edges.size, opposite:[]};
      edges.set(key, item);
      neighbors[a].add(b);
      neighbors[b].add(a);
    }
    item.opposite.push(opposite);
    return item.id;
  };
  const indices = new Uint32Array(triangles.length * 4);
  for (let i = 0; i < triangles.length; i += 3) {
    const [a, b, c] = triangles.subarray(i, i + 3);
    const ab = edge(a, b, c), bc = edge(b, c, a), ca = edge(c, a, b);
    indices.set([a, ab, ca, b, bc, ab, c, ca, bc, ab, bc, ca], i * 4);
  }
  const boundary = Array.from({length:vertexCount}, () => []);
  for (const {a, b, opposite} of edges.values()) {
    if (opposite.length !== 1) continue;
    boundary[a].push(b);
    boundary[b].push(a);
  }
  const weights = neighbors.map((adjacent, i) => {
    if (boundary[i].length === 2) return [[i, .75], ...boundary[i].map(j => [j, .125])];
    if (adjacent.size < 3 || boundary[i].length) return [[i, 1]];
    const beta = adjacent.size === 3 ? 3 / 16 : 3 / (8 * adjacent.size);
    return [[i, 1 - beta * adjacent.size], ...Array.from(adjacent, j => [j, beta])];
  });
  for (const {a, b, opposite} of edges.values()) {
    weights.push(opposite.length === 2
      ? [[a, .375], [b, .375], ...opposite.map(j => [j, .125])]
      : [[a, .5], [b, .5]]);
  }
  return {indices, weights};
}

export function updateFlexSurface(target, vertices, start, weights) {
  for (let i = 0; i < weights.length; i++) {
    let x = 0, y = 0, z = 0;
    for (const [index, weight] of weights[i]) {
      const offset = (start + index) * 3;
      x += vertices[offset] * weight;
      y += vertices[offset + 1] * weight;
      z += vertices[offset + 2] * weight;
    }
    target[i * 3] = x;
    target[i * 3 + 1] = y;
    target[i * 3 + 2] = z;
  }
}
