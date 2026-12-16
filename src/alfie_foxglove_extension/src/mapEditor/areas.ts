// Rooms and no-go zones: named outlines on the map. Pure geometry and the
// rules of alfie_nav/rooms.py (validate_areas, split_names), so that what the
// panel calls fine is what the map_filter node will save. Keep them in step.

import { Grid, round3 } from "./mapedit";

export type Pt = [number, number];
export type AreaKind = "room" | "zone";
/** Where to stand in a room, if the user chose it: x, y, heading. */
export type Spot = [number, number, number];

export type Area = {
  /** Local to the panel; the robot knows areas by name. */
  id: number;
  kind: AreaKind;
  /** A room's may be several, "family room, living room": see namesOf. */
  name: string;
  points: Pt[];
  spot: Spot | null;
};

/** map_filter's state.areas. */
export type AreasState = {
  rooms: { name: string; points: Pt[]; spot: Spot | null }[];
  zones: { name: string; points: Pt[] }[];
  rooms_rev: number;
  zones_rev: string;
  warnings: string[];
  error: string | null;
};

export const MIN_AREA_M2 = 0.05;
const MAX_CORNERS = 500;
const RESERVED = ["all", "everything", "start", "previous", "pointed"];

let nextAreaId = 1;
export function newAreaId(): number {
  return nextAreaId++;
}

/** "The Family  Room" -> "family room" (alfie_nav places.normalize). */
export function normalizeName(name: string): string {
  const words = name
    .toLowerCase()
    .replace(/_/g, " ")
    .split(/\s+/)
    .filter((w) => w !== "");
  while (words.length > 0 && ["the", "a", "my", "our"].includes(words[0]!)) {
    words.shift();
  }
  return words.join(" ");
}

/** Every name of an area, its own first. Commas separate a room's names; a
 * zone has one. */
export function namesOf(a: Pick<Area, "kind" | "name">): string[] {
  const parts = a.kind === "room" ? a.name.split(",") : [a.name];
  return [...new Set(parts.map(normalizeName).filter((n) => n !== ""))];
}

/** What is typed, as the robot keeps it: "Family Room,the den" -> "family room, den". */
export function tidyName(kind: AreaKind, name: string): string {
  return namesOf({ kind, name }).join(", ");
}

/** What Alfie calls it: the first of its names. */
export function ownName(a: Pick<Area, "kind" | "name">): string {
  return namesOf(a)[0] ?? "";
}

export function fromState(s: AreasState): Area[] {
  return [
    ...s.rooms.map((r): Area => ({
      id: newAreaId(),
      kind: "room",
      name: r.name,
      points: r.points,
      spot: r.spot,
    })),
    ...s.zones.map((z): Area => ({
      id: newAreaId(),
      kind: "zone",
      name: z.name,
      points: z.points,
      spot: null,
    })),
  ];
}

/** Areas compared by what the robot would store, in any order. */
export function canonAreas(areas: readonly Area[]): string {
  return areas
    .map((a) => {
      const spot = a.kind === "room" && a.spot ? a.spot.join(",") : "-";
      return `${a.kind}|${tidyName(a.kind, a.name)}|${a.points.map((p) => p.join(",")).join(";")}|${spot}`;
    })
    .sort()
    .join("\n");
}

export function signedArea(p: readonly Pt[]): number {
  let s = 0;
  for (let i = 0; i < p.length; i++) {
    const a = p[i]!;
    const b = p[(i + 1) % p.length]!;
    s += a[0] * b[1] - b[0] * a[1];
  }
  return s / 2;
}

export function contains(p: readonly Pt[], x: number, y: number): boolean {
  let inside = false;
  for (let i = 0; i < p.length; i++) {
    const [x1, y1] = p[i]!;
    const [x2, y2] = p[(i + 1) % p.length]!;
    if (y1 > y !== y2 > y && x < x1 + ((y - y1) * (x2 - x1)) / (y2 - y1)) {
      inside = !inside;
    }
  }
  return inside;
}

function cross(o: Pt, a: Pt, b: Pt): number {
  return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0]);
}

export function crossesItself(p: readonly Pt[]): boolean {
  const n = p.length;
  for (let i = 0; i < n; i++) {
    const a = p[i]!;
    const b = p[(i + 1) % n]!;
    for (let j = i + 1; j < n; j++) {
      if ((j + 1) % n === i || (i + 1) % n === j) {
        continue;
      }
      const c = p[j]!;
      const d = p[(j + 1) % n]!;
      if (cross(a, b, c) * cross(a, b, d) < 0 && cross(c, d, a) * cross(c, d, b) < 0) {
        return true;
      }
    }
  }
  return false;
}

/** What stops each area from being saved, by id; the rules of validate_areas. */
export function problems(areas: readonly Area[]): Map<number, string> {
  const out = new Map<number, string>();
  const seen = new Set<string>();
  for (const a of areas) {
    const names = namesOf(a);
    const reserved = names.find((n) => RESERVED.includes(n));
    const taken = names.find((n) => seen.has(`${a.kind}|${n}`));
    if (names.length === 0) {
      out.set(a.id, "needs a name");
    } else if (reserved != undefined) {
      out.set(a.id, `"${reserved}" can't be a name: errands use that word`);
    } else if (taken != undefined) {
      const what = a.kind === "room" ? "room" : "no-go zone";
      out.set(a.id, `"${taken}" is also the name of another ${what}`);
    } else if (a.points.length < 3 || a.points.length > MAX_CORNERS) {
      out.set(a.id, `needs 3 to ${MAX_CORNERS} corners`);
    } else if (crossesItself(a.points)) {
      // Before the area: a figure eight can have none.
      out.set(a.id, "has an outline that crosses itself");
    } else if (Math.abs(signedArea(a.points)) < MIN_AREA_M2) {
      out.set(a.id, "is too small");
    } else if (a.spot && !contains(a.points, a.spot[0], a.spot[1])) {
      out.set(a.id, "has its spot outside the outline");
    }
    for (const n of names) {
      seen.add(`${a.kind}|${n}`);
    }
  }
  return out;
}

export function moved(a: Area, dx: number, dy: number): Area {
  return {
    ...a,
    points: a.points.map((p): Pt => [round3(p[0] + dx), round3(p[1] + dy)]),
    spot: a.spot ? [round3(a.spot[0] + dx), round3(a.spot[1] + dy), a.spot[2]] : null,
  };
}

export function withCorner(a: Area, k: number, p: Pt): Area {
  return { ...a, points: a.points.map((q, i) => (i === k ? p : q)) };
}

/** A new corner between k and k + 1. */
export function insertCorner(a: Area, k: number, p: Pt): Area {
  return { ...a, points: [...a.points.slice(0, k + 1), p, ...a.points.slice(k + 1)] };
}

export function withoutCorner(a: Area, k: number): Area {
  return { ...a, points: a.points.filter((_, i) => i !== k) };
}

export function boxPoints(a: Pt, b: Pt): Pt[] {
  const [x0, x1] = [round3(Math.min(a[0], b[0])), round3(Math.max(a[0], b[0]))];
  const [y0, y1] = [round3(Math.min(a[1], b[1])), round3(Math.max(a[1], b[1]))];
  return [
    [x0, y0],
    [x1, y0],
    [x1, y1],
    [x0, y1],
  ];
}

/** The area at a point: the smallest, so a pantry inside the kitchen can be picked. */
export function areaAt(areas: readonly Area[], x: number, y: number): Area | undefined {
  let best: Area | undefined;
  let size = Infinity;
  for (const a of areas) {
    const s = Math.abs(signedArea(a.points));
    if (s < size && contains(a.points, x, y)) {
      best = a;
      size = s;
    }
  }
  return best;
}

/** Where the name goes: the centroid, or the middle of the widest part if that is outside. */
export function labelPoint(p: readonly Pt[]): Pt {
  const s = signedArea(p);
  if (Math.abs(s) > 1e-9) {
    let cx = 0;
    let cy = 0;
    for (let i = 0; i < p.length; i++) {
      const a = p[i]!;
      const b = p[(i + 1) % p.length]!;
      const k = a[0] * b[1] - b[0] * a[1];
      cx += (a[0] + b[0]) * k;
      cy += (a[1] + b[1]) * k;
    }
    const c: Pt = [cx / (6 * s), cy / (6 * s)];
    if (contains(p, c[0], c[1])) {
      return c;
    }
  }
  const ys = p.map((q) => q[1]);
  const lo = Math.min(...ys);
  const hi = Math.max(...ys);
  let best: Pt = p[0] ?? [0, 0];
  let widest = 0;
  for (let k = 1; k < 12; k++) {
    const y = lo + ((hi - lo) * k) / 12;
    const xs: number[] = [];
    for (let i = 0; i < p.length; i++) {
      const [x1, y1] = p[i]!;
      const [x2, y2] = p[(i + 1) % p.length]!;
      if (y1 > y !== y2 > y) {
        xs.push(x1 + ((y - y1) * (x2 - x1)) / (y2 - y1));
      }
    }
    xs.sort((a, b) => a - b);
    for (let i = 0; i + 1 < xs.length; i += 2) {
      const w = xs[i + 1]! - xs[i]!;
      if (w > widest) {
        widest = w;
        best = [(xs[i]! + xs[i + 1]!) / 2, y];
      }
    }
  }
  return best;
}

/** "no-go 1", "no-go 2", ...: the first not taken. */
export function freeZoneName(areas: readonly Area[]): string {
  const taken = new Set(areas.filter((a) => a.kind === "zone").map((a) => normalizeName(a.name)));
  let n = 1;
  while (taken.has(`no-go ${n}`)) {
    n++;
  }
  return `no-go ${n}`;
}

/** Saved zones that Nav2's keepout mask has nothing of: drawn, but not in force. */
export function notInMask(zones: AreasState["zones"], mask: Grid | undefined): string[] {
  const out: string[] = [];
  for (const z of zones) {
    let found = false;
    if (mask) {
      for (let j = 0; j < mask.height && !found; j++) {
        const y = mask.oy + (j + 0.5) * mask.resolution;
        for (let i = 0; i < mask.width; i++) {
          if (
            mask.data[j * mask.width + i]! > 0 &&
            contains(z.points, mask.ox + (i + 0.5) * mask.resolution, y)
          ) {
            found = true;
            break;
          }
        }
      }
    }
    if (!found) {
      out.push(z.name);
    }
  }
  return out;
}
