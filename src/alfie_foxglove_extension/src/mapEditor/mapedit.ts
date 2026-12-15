// The planning map's speck filter and hand edits, for the panel's live preview.
// A port of alfie_nav/mapedit.py (the map_filter node runs that one): the
// same rules, the same float operations, so the preview is what the node will
// publish. Keep the two in step.

export type EditClass = "free" | "wall" | "soft" | "raw";

export type RectEdit = { cls: EditClass; rect: [number, number, number, number] };
export type StrokeEdit = { cls: EditClass; stroke: [number, number][]; r: number };
export type Edit = RectEdit | StrokeEdit;

export const CLASSES: EditClass[] = ["free", "wall", "soft", "raw"];
export const CODES: Record<EditClass, number> = { free: 1, wall: 2, soft: 3, raw: 4 };

export const OCCUPIED = 50;
export const SOFT_VALUE = 70;
const EPS = 1e-9;

/** A nav_msgs/OccupancyGrid, row-major, row 0 at the bottom (origin corner). */
export type Grid = {
  data: Int8Array;
  width: number;
  height: number;
  resolution: number;
  ox: number;
  oy: number;
};

/** 8-connected components of the occupied cells: the component of each cell (0 = not occupied) and each component's size. */
export type Components = { comp: Int32Array; sizes: Int32Array };

export function components(grid: Grid, occupied = OCCUPIED): Components {
  const { data, width: w, height: h } = grid;
  const comp = new Int32Array(w * h);
  const sizes: number[] = [0];
  const stack = new Int32Array(w * h);
  for (let start = 0; start < w * h; start++) {
    if (comp[start] !== 0 || data[start]! < occupied) {
      continue;
    }
    const id = sizes.length;
    let size = 0;
    let top = 0;
    stack[top++] = start;
    comp[start] = id;
    while (top > 0) {
      const c = stack[--top]!;
      size++;
      const ci = c % w;
      const cj = (c - ci) / w;
      for (let dj = -1; dj <= 1; dj++) {
        const j = cj + dj;
        if (j < 0 || j >= h) {
          continue;
        }
        for (let di = -1; di <= 1; di++) {
          const i = ci + di;
          if (i < 0 || i >= w) {
            continue;
          }
          const n = j * w + i;
          if (comp[n] === 0 && data[n]! >= occupied) {
            comp[n] = id;
            stack[top++] = n;
          }
        }
      }
    }
    sizes.push(size);
  }
  return { comp, sizes: Int32Array.from(sizes) };
}

/** Speck cells (components of at most maxCells), and how many components that is. */
export function specks(c: Components, maxCells: number): { mask: Uint8Array; count: number } {
  const mask = new Uint8Array(c.comp.length);
  if (maxCells <= 0) {
    return { mask, count: 0 };
  }
  let count = 0;
  for (let k = 1; k < c.sizes.length; k++) {
    if (c.sizes[k]! <= maxCells) {
      count++;
    }
  }
  if (count > 0) {
    for (let n = 0; n < c.comp.length; n++) {
      const k = c.comp[n]!;
      if (k !== 0 && c.sizes[k]! <= maxCells) {
        mask[n] = 1;
      }
    }
  }
  return { mask, count };
}

function indexRange(lo: number, hi: number, o: number, res: number, n: number): [number, number] {
  const a = Math.max(0, Math.ceil((lo - o) / res - 0.5 - EPS));
  const b = Math.min(n - 1, Math.floor((hi - o) / res - 0.5 + EPS));
  return [a, b];
}

function paintSegment(
  p: [number, number],
  q: [number, number],
  r: number,
  g: Grid,
  out: Int8Array,
  code: number,
): void {
  const { ox, oy, resolution: res, width: w, height: h } = g;
  const [i0, i1] = indexRange(Math.min(p[0], q[0]) - r, Math.max(p[0], q[0]) + r, ox, res, w);
  const [j0, j1] = indexRange(Math.min(p[1], q[1]) - r, Math.max(p[1], q[1]) + r, oy, res, h);
  const dx = q[0] - p[0];
  const dy = q[1] - p[1];
  const ll = dx * dx + dy * dy;
  for (let j = j0; j <= j1; j++) {
    const cy = oy + (j + 0.5) * res;
    for (let i = i0; i <= i1; i++) {
      const cx = ox + (i + 0.5) * res;
      let t = 0;
      if (ll > 0) {
        t = Math.min(1, Math.max(0, ((cx - p[0]) * dx + (cy - p[1]) * dy) / ll));
      }
      const ex = cx - (p[0] + t * dx);
      const ey = cy - (p[1] + t * dy);
      if (ex * ex + ey * ey <= r * r + EPS) {
        out[j * w + i] = code;
      }
    }
  }
}

/** Paint one edit's class code into a label array (Int8Array, width*height). */
export function paintEdit(e: Edit, g: Grid, out: Int8Array): void {
  const code = CODES[e.cls];
  const { ox, oy, resolution: res, width: w, height: h } = g;
  if ("rect" in e) {
    const [x0, y0, x1, y1] = e.rect;
    const [i0, i1] = indexRange(Math.min(x0, x1), Math.max(x0, x1), ox, res, w);
    const [j0, j1] = indexRange(Math.min(y0, y1), Math.max(y0, y1), oy, res, h);
    for (let j = j0; j <= j1; j++) {
      out.fill(code, j * w + i0, j * w + i1 + 1);
    }
    return;
  }
  const pts = e.stroke;
  for (let k = 0; k < pts.length; k++) {
    const p = pts[k]!;
    if (k + 1 < pts.length) {
      paintSegment(p, pts[k + 1]!, e.r, g, out, code);
    } else if (pts.length === 1) {
      paintSegment(p, p, e.r, g, out, code);
    }
    const i = Math.floor((p[0] - ox) / res);
    const j = Math.floor((p[1] - oy) / res);
    if (i >= 0 && i < w && j >= 0 && j < h) {
      out[j * w + i] = code;
    }
  }
}

export function labelMap(edits: readonly Edit[], g: Grid): Int8Array {
  const labels = new Int8Array(g.width * g.height);
  for (const e of edits) {
    paintEdit(e, g, labels);
  }
  return labels;
}

/** The planning grid: speck filter, then the edits (by their label array). */
export function applyLabels(
  g: Grid,
  speckMask: Uint8Array,
  labels: Int8Array,
  softValue = SOFT_VALUE,
): Int8Array {
  const out = Int8Array.from(g.data);
  for (let n = 0; n < out.length; n++) {
    if (speckMask[n] === 1) {
      out[n] = 0;
    }
    switch (labels[n]) {
      case 1:
        out[n] = 0;
        break;
      case 2:
        out[n] = 100;
        break;
      case 3:
        out[n] = softValue;
        break;
      case 4:
        out[n] = g.data[n]!;
        break;
      case undefined:
      default:
        break;
    }
  }
  return out;
}

export function sameGeometry(a: Grid, b: Grid): boolean {
  return (
    a.width === b.width &&
    a.height === b.height &&
    Math.abs(a.resolution - b.resolution) < 1e-9 &&
    Math.abs(a.ox - b.ox) < 1e-6 &&
    Math.abs(a.oy - b.oy) < 1e-6
  );
}

export function round3(v: number): number {
  return Math.round(v * 1000) / 1000;
}
