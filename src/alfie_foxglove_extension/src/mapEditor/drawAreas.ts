// Rooms and no-go zones on the Map Editor's canvas, with the handles of the
// selected one, and which handle is under the pointer.

import { Area, Pt, Spot, labelPoint, ownName } from "./areas";

export type ToScreen = (x: number, y: number) => [number, number];

// No greens: painted-free floor and the robot are green. No reds: zones are.
const ROOM_HUES = [212, 280, 48, 322, 190, 245];
const ZONE = "232, 48, 48";
const HANDLE_PX = 9;
const SPOT_LEN_PX = 30;

/** "r, g, b" of an area: zones red, rooms by their place in the list. */
export function areaColor(a: Area, areas: readonly Area[]): string {
  if (a.kind === "zone") {
    return ZONE;
  }
  const k = areas.filter((b) => b.kind === "room").findIndex((b) => b.id === a.id);
  const h = ROOM_HUES[Math.max(0, k) % ROOM_HUES.length]!;
  const f = (n: number) => {
    const t = (n + h / 30) % 12;
    return Math.round(255 * (0.5 - 0.32 * Math.max(-1, Math.min(t - 3, 9 - t, 1))));
  };
  return `${f(0)}, ${f(8)}, ${f(4)}`;
}

function path(ctx: CanvasRenderingContext2D, pts: readonly Pt[], at: ToScreen): void {
  ctx.beginPath();
  pts.forEach((p, i) => {
    const [x, y] = at(p[0], p[1]);
    if (i === 0) {
      ctx.moveTo(x, y);
    } else {
      ctx.lineTo(x, y);
    }
  });
  ctx.closePath();
}

function hatch(ctx: CanvasRenderingContext2D, pts: readonly Pt[], at: ToScreen): void {
  const xy = pts.map((p) => at(p[0], p[1]));
  const x0 = Math.max(0, Math.min(...xy.map((p) => p[0])));
  const x1 = Math.min(ctx.canvas.clientWidth, Math.max(...xy.map((p) => p[0])));
  const y0 = Math.max(0, Math.min(...xy.map((p) => p[1])));
  const y1 = Math.min(ctx.canvas.clientHeight, Math.max(...xy.map((p) => p[1])));
  if (x1 <= x0 || y1 <= y0) {
    return;
  }
  ctx.save();
  path(ctx, pts, at);
  ctx.clip();
  ctx.strokeStyle = `rgba(${ZONE}, 0.55)`;
  ctx.lineWidth = 1.2;
  ctx.beginPath();
  const h = y1 - y0;
  // Lines on a fixed lattice, so they don't crawl while panning inside a big zone.
  for (let d = Math.floor((x0 - h + y0) / 10) * 10 - y0; d < x1; d += 10) {
    ctx.moveTo(d, y0);
    ctx.lineTo(d + h, y1);
  }
  ctx.stroke();
  ctx.restore();
}

function label(ctx: CanvasRenderingContext2D, text: string, x: number, y: number): void {
  ctx.font = "600 12.5px system-ui, sans-serif";
  ctx.textAlign = "center";
  ctx.textBaseline = "middle";
  ctx.lineWidth = 3.5;
  ctx.lineJoin = "round";
  ctx.strokeStyle = "rgba(255,255,255,0.9)";
  ctx.strokeText(text, x, y);
  ctx.fillStyle = "#14171c";
  ctx.fillText(text, x, y);
  ctx.textAlign = "start";
  ctx.textBaseline = "alphabetic";
}

export function drawSpot(
  ctx: CanvasRenderingContext2D,
  spot: Spot,
  at: ToScreen,
  color: string,
): void {
  const [x, y] = at(spot[0], spot[1]);
  const ex = x + SPOT_LEN_PX * Math.cos(spot[2]);
  const ey = y - SPOT_LEN_PX * Math.sin(spot[2]);
  const back = (da: number): [number, number] => [
    ex - 8 * Math.cos(spot[2] + da),
    ey + 8 * Math.sin(spot[2] + da),
  ];
  for (const [w, c] of [
    [5, "rgba(255,255,255,0.9)"],
    [2.2, `rgb(${color})`],
  ] as const) {
    ctx.strokeStyle = c;
    ctx.lineWidth = w;
    ctx.beginPath();
    ctx.moveTo(x, y);
    ctx.lineTo(ex, ey);
    ctx.moveTo(...back(0.5));
    ctx.lineTo(ex, ey);
    ctx.lineTo(...back(-0.5));
    ctx.stroke();
  }
  ctx.beginPath();
  ctx.arc(x, y, 5, 0, 2 * Math.PI);
  ctx.fillStyle = `rgb(${color})`;
  ctx.strokeStyle = "#fff";
  ctx.lineWidth = 1.5;
  ctx.fill();
  ctx.stroke();
}

export function drawAreas(
  ctx: CanvasRenderingContext2D,
  areas: readonly Area[],
  at: ToScreen,
  opts: { selected: number | undefined; corner: number | undefined; handles: boolean },
): void {
  // Zones last: where Alfie may not go must never be hidden by a room.
  const order = [...areas].sort((a, b) => (a.kind === b.kind ? 0 : a.kind === "zone" ? 1 : -1));
  for (const a of order) {
    const c = areaColor(a, areas);
    const sel = a.id === opts.selected;
    path(ctx, a.points, at);
    ctx.fillStyle = `rgba(${c}, ${a.kind === "zone" ? 0.16 : sel ? 0.3 : 0.2})`;
    ctx.fill();
    if (a.kind === "zone") {
      hatch(ctx, a.points, at);
      path(ctx, a.points, at);
    }
    ctx.strokeStyle = `rgb(${c})`;
    ctx.lineWidth = sel ? 3 : 1.8;
    ctx.stroke();
  }
  for (const a of order) {
    const c = areaColor(a, areas);
    if (a.spot) {
      drawSpot(ctx, a.spot, at, c);
    }
    const [lx, ly] = at(...labelPoint(a.points));
    label(ctx, ownName(a) === "" ? "(no name)" : ownName(a), lx, a.spot ? ly - 14 : ly);
    if (a.id !== opts.selected || !opts.handles) {
      continue;
    }
    a.points.forEach((p, k) => {
      const [x, y] = at(p[0], p[1]);
      const q = a.points[(k + 1) % a.points.length]!;
      const [x2, y2] = at(q[0], q[1]);
      if (Math.hypot(x2 - x, y2 - y) > 4 * HANDLE_PX) {
        ctx.beginPath();
        ctx.arc((x + x2) / 2, (y + y2) / 2, 3.5, 0, 2 * Math.PI);
        ctx.fillStyle = "rgba(255,255,255,0.85)";
        ctx.strokeStyle = `rgb(${c})`;
        ctx.lineWidth = 1.2;
        ctx.fill();
        ctx.stroke();
      }
    });
    a.points.forEach((p, k) => {
      const [x, y] = at(p[0], p[1]);
      ctx.fillStyle = k === opts.corner ? "#ffd400" : "#fff";
      ctx.strokeStyle = `rgb(${c})`;
      ctx.lineWidth = 2;
      ctx.fillRect(x - 4.5, y - 4.5, 9, 9);
      ctx.strokeRect(x - 4.5, y - 4.5, 9, 9);
    });
  }
}

/** The outline being drawn: its corners, the line to the pointer, the first corner to close on. */
export function drawDraft(
  ctx: CanvasRenderingContext2D,
  points: readonly Pt[],
  next: Pt | undefined,
  at: ToScreen,
  color: string,
): void {
  const xy = [...points, ...(next ? [next] : [])].map((p) => at(p[0], p[1]));
  ctx.strokeStyle = `rgb(${color})`;
  ctx.lineWidth = 2;
  ctx.setLineDash([6, 4]);
  ctx.beginPath();
  xy.forEach(([x, y], i) => {
    if (i === 0) {
      ctx.moveTo(x, y);
    } else {
      ctx.lineTo(x, y);
    }
  });
  ctx.stroke();
  ctx.setLineDash([]);
  points.forEach((p, i) => {
    const [x, y] = at(p[0], p[1]);
    ctx.beginPath();
    ctx.arc(x, y, i === 0 ? 6 : 3.5, 0, 2 * Math.PI);
    ctx.fillStyle = i === 0 ? "#ffd400" : "#fff";
    ctx.fill();
    ctx.stroke();
  });
}

export type Handle =
  { on: "spot" } | { on: "heading" } | { on: "corner"; k: number } | { on: "edge"; k: number };

/** The handle of the selected area under the pointer (screen pixels). */
export function handleAt(a: Area, sx: number, sy: number, at: ToScreen): Handle | undefined {
  const near = (x: number, y: number) => Math.hypot(sx - x, sy - y) <= HANDLE_PX;
  let best: number | undefined;
  let dist = HANDLE_PX;
  a.points.forEach((p, k) => {
    const [x, y] = at(p[0], p[1]);
    const d = Math.hypot(sx - x, sy - y);
    if (d <= dist) {
      best = k;
      dist = d;
    }
  });
  if (best != undefined) {
    return { on: "corner", k: best };
  }
  if (a.spot) {
    const [x, y] = at(a.spot[0], a.spot[1]);
    if (near(x, y)) {
      return { on: "spot" };
    }
    if (near(x + SPOT_LEN_PX * Math.cos(a.spot[2]), y - SPOT_LEN_PX * Math.sin(a.spot[2]))) {
      return { on: "heading" };
    }
  }
  for (let k = 0; k < a.points.length; k++) {
    const [x, y] = at(...a.points[k]!);
    const [x2, y2] = at(...a.points[(k + 1) % a.points.length]!);
    if (Math.hypot(x2 - x, y2 - y) > 4 * HANDLE_PX && near((x + x2) / 2, (y + y2) / 2)) {
      return { on: "edge", k };
    }
  }
  return undefined;
}
