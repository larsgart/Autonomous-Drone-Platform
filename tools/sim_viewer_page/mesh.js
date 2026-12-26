// Builds flat-shaded triangle meshes from simple solids.
// Vertex layout: position x y z, normal x y z, alpha.

const VERTEX_FLOATS = 7;

const add = (a, b) => a.map((value, i) => value + b[i]);
const subtract = (a, b) => a.map((value, i) => value - b[i]);
const scale = (a, factor) => a.map(value => value * factor);
const cross = (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
const normalize = a => scale(a, 1 / (Math.hypot(...a) || 1));

class Mesh {
  constructor() {
    this.vertices = [];
  }

  // Normals may point either way: the renderer lights both sides.
  triangle(a, b, c, alpha = 1) {
    const normal = normalize(cross(subtract(b, a), subtract(c, a)));
    for (const point of [a, b, c]) this.vertices.push(...point, ...normal, alpha);
  }

  /** Convex polygon. */
  polygon(points, alpha = 1) {
    for (let i = 2; i < points.length; i++) this.triangle(points[0], points[i - 1], points[i], alpha);
  }

  /** Solid between two convex polygons with matching corners. */
  loft(bottom, top) {
    this.polygon(bottom);
    this.polygon(top);
    bottom.forEach((corner, i) => {
      const next = (i + 1) % bottom.length;
      this.polygon([corner, bottom[next], top[next], top[i]]);
    });
  }

  /** Horizontal plate: an outline of [x, z] corners, from height y0 to y1. */
  plate(outline, y0, y1) {
    this.loft(outline.map(([x, z]) => [x, y0, z]), outline.map(([x, z]) => [x, y1, z]));
  }

  /** Straight bar; its width can taper from one end to the other. */
  bar(from, to, height, startWidth, endWidth = startWidth) {
    const along = normalize(subtract(to, from));
    const side = normalize(cross(along, Math.abs(along[1]) > 0.99 ? [1, 0, 0] : [0, 1, 0]));
    const up = scale(cross(side, along), height / 2);
    const corners = (center, width) => {
      const half = scale(side, width / 2);
      return [
        add(add(center, half), up), subtract(add(center, half), up),
        subtract(subtract(center, half), up), add(subtract(center, half), up),
      ];
    };
    this.loft(corners(from, startWidth), corners(to, endWidth));
  }

  /** Upright cylinder. */
  cylinder([x, y, z], radius, height, sides = 20) {
    const outline = Array.from({ length: sides }, (_, i) => {
      const angle = 2 * Math.PI * i / sides;
      return [x + radius * Math.cos(angle), z + radius * Math.sin(angle)];
    });
    this.plate(outline, y, y + height);
  }

  /** Upright wall along an arc from `start` to `end` radians. */
  arcWall([x, y, z], radius, thickness, height, start, end, steps = 28) {
    const corner = (angle, r) => [x + r * Math.cos(angle), z + r * Math.sin(angle)];
    for (let i = 0; i < steps; i++) {
      const a = start + (end - start) * i / steps, b = start + (end - start) * (i + 1) / steps;
      const inner = radius - thickness;
      this.plate([corner(a, radius), corner(b, radius), corner(b, inner), corner(a, inner)], y, y + height);
    }
  }
}
