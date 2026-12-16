// Map Editor: cleans Alfie's Nav2 planning map by hand, and draws the rooms and
// the no-go zones on it (areas.ts, drawAreas.ts, AreaList.tsx). Shows RTAB-Map's grid
// (/alfie/nav/map), previews the speck filter and the edits exactly as the
// map_filter node (alfie_nav) will apply them, and saves the edits to the
// robot over the bridge. 2D canvas only: no WebGL.

import {
  KeyboardEvent,
  PointerEvent,
  ReactElement,
  useCallback,
  useEffect,
  useLayoutEffect,
  useMemo,
  useRef,
  useState,
} from "react";
import { createPortal } from "react-dom";

import { AreaList } from "./AreaList";
import {
  Area,
  AreaKind,
  AreasState,
  MIN_AREA_M2,
  Pt,
  Spot,
  areaAt,
  boxPoints,
  canonAreas,
  contains,
  crossesItself,
  freeZoneName,
  fromState,
  insertCorner,
  moved,
  newAreaId,
  notInMask,
  problems,
  signedArea,
  withCorner,
  withoutCorner,
} from "./areas";
import { drawAreas, drawDraft, drawSpot, handleAt } from "./drawAreas";
import {
  CLASSES,
  Edit,
  EditClass,
  Grid,
  OCCUPIED,
  SOFT_VALUE,
  applyLabels,
  components,
  labelMap,
  paintEdit,
  round3,
  sameGeometry,
  specks,
} from "./mapedit";

export type BackendState = {
  map: string;
  file: string;
  exists: boolean;
  rev: number;
  saved: string | null;
  speck_max_cells: number;
  soft_value: number;
  occupied: number;
  edits: Edit[];
  applied: boolean;
  warnings: string[];
  error: string | null;
  stats: { speck_cells?: number; specks?: number; edited_cells?: number };
  stamp: number;
  grid: { resolution: number; origin: [number, number]; width: number; height: number } | null;
  /** Rooms and no-go zones; a map_filter older than 0.8.0 of this panel has none. */
  areas?: AreasState;
};

/** The localizer's word on whether Alfie knows where he is. */
export type Whereabouts = { state: string; why?: string; room?: string | null };

export type Reply = {
  id: string | null;
  ok: boolean;
  error?: string;
  rev?: number;
  goal?: Spot;
};

type RequestBody =
  | { action: "save"; edits: Edit[]; speck_max_cells: number; base_rev: number }
  | {
      action: "save_areas";
      rooms: { name: string; points: Pt[]; spot: Spot | null }[];
      zones: { name: string; points: Pt[] }[];
      rooms_rev: number;
      zones_rev: string;
    }
  | { action: "go"; room: string }
  | { action: "stop" }
  | { action: "localize" };
export type EditorRequest = RequestBody & { id: string };

export type Pose = { x: number; y: number; yaw: number; at: number };

type View = "raw" | "clean" | "diff";
type Tool = "pan" | "brush" | "rect" | "select" | "outline" | "box" | "spot";
type Snapshot = { edits: Edit[]; speck: number; areas: Area[] };
type Xform = { s: number; tx: number; ty: number };
type Drag =
  | { kind: "pan"; id: number; sx: number; sy: number; tx: number; ty: number }
  | { kind: "brush"; id: number; points: [number, number][] }
  | { kind: "rect"; id: number; i0: number; j0: number }
  | AreaDrag;
/** A change to one area under the pointer; ``live`` is what it would be now. */
type AreaDrag = {
  kind: "area";
  id: number;
  what: "corner" | "move" | "spot" | "heading" | "place" | "box";
  area: Area;
  k: number;
  x: number;
  y: number;
  sx: number;
  sy: number;
  live?: Area;
};
type Hover = {
  sx: number;
  sy: number;
  x: number;
  y: number;
  i: number;
  j: number;
  shift?: boolean;
};
type Toast = { id: number; text: string; bad: boolean };
type Ask = { title: string; body: string; confirm: string; run: () => void };

const BRUSHES = [1, 2, 3, 5, 8, 12, 20];
const SPECK_UI_MAX = 30;
const SAVE_TIMEOUT_MS = 6000;
const CLICK_PX = 3; // a press that moves less is a click
const SNAP_PX = 9; // a corner this near another room's corner takes its place
const MASK_GRACE_MS = 6000; // the guard republishes the keepout mask within a second or two
const POSE_STALE_MS = 3000;

const CLASS_INFO: Record<EditClass, { label: string; key: string; title: string }> = {
  free: { label: "Free", key: "1", title: "Erase: free floor (1)" },
  wall: { label: "Wall", key: "2", title: "A wall: lethal (2)" },
  soft: {
    label: "Soft",
    key: "3",
    title: "Furniture: a cost the planner avoids when there is room, not an obstacle (3)",
  },
  raw: {
    label: "Raw",
    key: "4",
    title: "As RTAB-Map has it: undoes edits and the speck filter here, e.g. a real chair leg (4)",
  },
};

type RGB = [number, number, number];
const COL: Record<string, RGB> = {
  unknown: [74, 80, 90],
  free: [228, 231, 235],
  wall: [22, 24, 28],
  soft: [236, 150, 40],
  removed: [232, 62, 52],
  added: [52, 120, 246],
  cleared: [32, 178, 160],
  freeEdit: [190, 232, 200],
  wallEdit: [30, 50, 120],
};

/** Edits compared by value (the node stores them rounded, as the panel sends them). */
function canon(edits: readonly Edit[], speck: number): string {
  const parts = edits.map((e) =>
    "rect" in e
      ? `${e.cls}:R:${e.rect.join(",")}`
      : `${e.cls}:S:${e.r}:${e.stroke.map((p) => p.join(",")).join(";")}`,
  );
  return `${speck}#${parts.join("|")}`;
}

function cellColor(v: number, soft: number): RGB {
  if (v < 0) {
    return COL.unknown!;
  }
  if (v === 0) {
    return COL.free!;
  }
  if (v >= 100) {
    return COL.wall!;
  }
  if (v === soft) {
    return COL.soft!;
  }
  const f = v / 100;
  const a = COL.free!;
  const b = COL.wall!;
  return [a[0] + (b[0] - a[0]) * f, a[1] + (b[1] - a[1]) * f, a[2] + (b[2] - a[2]) * f];
}

function fade(c: RGB): RGB {
  return [c[0] * 0.35 + 128 * 0.65, c[1] * 0.35 + 128 * 0.65, c[2] * 0.35 + 128 * 0.65];
}

type ImageInput = {
  view: View;
  grid: Grid;
  out: Int8Array;
  speckMask: Uint8Array;
  labels: Int8Array;
  showEdits: boolean;
  soft: number;
  occupied: number;
};

/** One pixel per cell, rows flipped (row 0 of the grid is at the bottom). */
function buildImage(inp: ImageInput): HTMLCanvasElement {
  const { view, grid, out, speckMask, labels, showEdits, soft, occupied } = inp;
  const { width: w, height: h, data: raw } = grid;
  const canvas = document.createElement("canvas");
  canvas.width = w;
  canvas.height = h;
  const ctx = canvas.getContext("2d");
  if (!ctx) {
    return canvas;
  }
  const img = ctx.createImageData(w, h);
  const px = img.data;
  for (let j = 0; j < h; j++) {
    const row = (h - 1 - j) * w;
    for (let i = 0; i < w; i++) {
      const n = j * w + i;
      const r = raw[n]!;
      const o = out[n]!;
      let c: RGB;
      if (view === "raw") {
        c = speckMask[n] === 1 ? COL.removed! : cellColor(r, -999);
      } else if (view === "clean") {
        c = cellColor(o, soft);
        if (showEdits) {
          const l = labels[n];
          if (l === 1 && o === 0) {
            c = COL.freeEdit!;
          } else if (l === 2) {
            c = COL.wallEdit!;
          }
        }
      } else if (r >= occupied && o < occupied) {
        c = COL.removed!;
      } else if (o === 100 && r !== 100) {
        c = COL.added!;
      } else if (o === soft && r !== soft) {
        c = COL.soft!;
      } else if (r < 0 && o === 0) {
        c = COL.cleared!;
      } else {
        c = fade(cellColor(o, soft));
      }
      const p = (row + i) * 4;
      px[p] = c[0];
      px[p + 1] = c[1];
      px[p + 2] = c[2];
      px[p + 3] = 255;
    }
  }
  ctx.putImageData(img, 0, 0);
  return canvas;
}

function keepoutImage(k: Grid): HTMLCanvasElement {
  const canvas = document.createElement("canvas");
  canvas.width = k.width;
  canvas.height = k.height;
  const ctx = canvas.getContext("2d");
  if (!ctx) {
    return canvas;
  }
  const img = ctx.createImageData(k.width, k.height);
  for (let j = 0; j < k.height; j++) {
    for (let i = 0; i < k.width; i++) {
      if (k.data[j * k.width + i]! > 0) {
        const p = ((k.height - 1 - j) * k.width + i) * 4;
        img.data[p] = 170;
        img.data[p + 1] = 60;
        img.data[p + 2] = 220;
        img.data[p + 3] = 110;
      }
    }
  }
  ctx.putImageData(img, 0, 0);
  return canvas;
}

function niceLength(pxPerMetre: number): number {
  for (const m of [0.1, 0.2, 0.5, 1, 2, 5, 10, 20, 50]) {
    if (m * pxPerMetre >= 60) {
      return m;
    }
  }
  return 100;
}

let nextId = 1;

export type MapEditorProps = {
  raw: Grid | undefined;
  planning: Grid | undefined;
  keepout: Grid | undefined;
  state: BackendState | undefined;
  pose: Pose | undefined;
  where: Whereabouts | undefined;
  /** Replies that arrived since the last render. */
  replies: Reply[];
  /** Publishes a request; undefined when the data source can't publish. */
  send: ((req: EditorRequest) => boolean) | undefined;
  /** Element above the panel; dialogs and toasts render there. */
  overlay: HTMLElement;
};

export function MapEditor({
  raw,
  planning,
  keepout,
  state,
  pose,
  where,
  replies,
  send,
  overlay,
}: MapEditorProps): ReactElement {
  const [view, setView] = useState<View>("clean");
  const [tool, setTool] = useState<Tool>("brush");
  const [cls, setCls] = useState<EditClass>("free");
  const [brush, setBrush] = useState(3);
  const [showAreas, setShowAreas] = useState(true);
  const [showList, setShowList] = useState(true);
  const [showEdits, setShowEdits] = useState(true);
  const [edits, setEdits] = useState<Edit[]>([]);
  const [speck, setSpeck] = useState(0);
  const [undo, setUndo] = useState<Snapshot[]>([]);
  const [redo, setRedo] = useState<Snapshot[]>([]);
  const [baseline, setBaseline] = useState<{ rev: number; key: string } | undefined>();
  const [remoteChanged, setRemoteChanged] = useState(false);
  const [live, setLive] = useState<Edit | undefined>();
  const [xf, setXf] = useState<Xform | undefined>();
  const [size, setSize] = useState({ w: 0, h: 0 });
  const [hover, setHover] = useState<Hover | undefined>();
  const [areas, setAreas] = useState<Area[]>([]);
  const [areasBase, setAreasBase] = useState<
    { roomsRev: number; zonesRev: string; key: string } | undefined
  >();
  const [areasChanged, setAreasChanged] = useState(false);
  const [selected, setSelected] = useState<number | undefined>();
  const [corner, setCorner] = useState<number | undefined>();
  const [areaKind, setAreaKind] = useState<AreaKind>("room");
  const [draft, setDraft] = useState<Pt[]>([]);
  const [liveArea, setLiveArea] = useState<Area | undefined>();
  const [naming, setNaming] = useState<number | undefined>();
  const [goal, setGoal] = useState<Spot | undefined>();
  const [busy, setBusy] = useState(0);
  const [toasts, setToasts] = useState<Toast[]>([]);
  const [ask, setAsk] = useState<Ask | undefined>();
  const [now, setNow] = useState(() => Date.now());

  const rootRef = useRef<HTMLDivElement>(null);
  const wrapRef = useRef<HTMLDivElement>(null);
  const canvasRef = useRef<HTMLCanvasElement>(null);
  const drag = useRef<Drag | undefined>();
  const spaceDown = useRef(false);
  const fittedFor = useRef<string | undefined>();
  const lastPaint = useRef<Tool>("brush");
  const ownView = useRef(false); // zoomed or panned by hand

  const soft = state?.soft_value ?? SOFT_VALUE;
  const occupied = state?.occupied ?? OCCUPIED;
  const res = raw?.resolution ?? 0.05;
  const radius = Math.round(((brush * res) / 2) * 1e4) / 1e4;

  const key = useMemo(() => canon(edits, speck), [edits, speck]);
  const dirtyMap = baseline != undefined && key !== baseline.key;
  const areasKey = useMemo(() => canonAreas(areas), [areas]);
  const dirtyAreas = areasBase != undefined && areasKey !== areasBase.key;
  const dirty = dirtyMap || dirtyAreas;
  const hasAreas = state?.areas != undefined;
  const wrong = useMemo(() => problems(areas), [areas]);

  useEffect(() => {
    const t = setInterval(() => {
      setNow(Date.now());
    }, 1000);
    return () => {
      clearInterval(t);
    };
  }, []);

  const toast = useCallback((text: string, bad = false) => {
    const id = nextId++;
    setToasts((ts) => [...ts.slice(-3), { id, text, bad }]);
    setTimeout(
      () => {
        setToasts((ts) => ts.filter((t) => t.id !== id));
      },
      bad ? 9000 : 4000,
    );
  }, []);

  // --- the backend's edits ---------------------------------------------------------

  // The latest local copy, for the state effect below (which must run only
  // when the backend's state changes).
  const mine = useRef({ key, dirtyMap, areasKey, dirtyAreas });
  mine.current = { key, dirtyMap, areasKey, dirtyAreas };

  // The map edits and the areas are saved apart, so each is taken over apart:
  // a zone added by voice arrives while walls are being painted. The undo
  // history then keeps only the side that still has changes.
  const adoptEdits = useCallback((s: BackendState) => {
    const [es, n] = [s.edits, s.speck_max_cells];
    setEdits(es);
    setSpeck(n);
    setBaseline({ rev: s.rev, key: canon(es, n) });
    const keep = (h: Snapshot[]) =>
      mine.current.dirtyAreas ? h.map((x) => ({ ...x, edits: es, speck: n })) : [];
    setUndo(keep);
    setRedo(keep);
    setRemoteChanged(false);
  }, []);

  const adoptAreas = useCallback((s: AreasState) => {
    const as = fromState(s);
    setAreas(as);
    setAreasBase({ roomsRev: s.rooms_rev, zonesRev: s.zones_rev, key: canonAreas(as) });
    const keep = (h: Snapshot[]) =>
      mine.current.dirtyMap ? h.map((x) => ({ ...x, areas: as })) : [];
    setUndo(keep);
    setRedo(keep);
    setSelected(undefined);
    setCorner(undefined);
    setAreasChanged(false);
  }, []);

  useEffect(() => {
    if (!state) {
      return;
    }
    const theirs = canon(state.edits, state.speck_max_cells);
    if (!mine.current.dirtyMap) {
      if (theirs !== mine.current.key || baseline == undefined) {
        adoptEdits(state);
      } else {
        setBaseline({ rev: state.rev, key: theirs });
      }
    } else if (theirs === mine.current.key) {
      // our save came back
      setBaseline({ rev: state.rev, key: theirs });
      setRemoteChanged(false);
    } else if (baseline != undefined && state.rev !== baseline.rev) {
      setRemoteChanged(true);
    }
    const a = state.areas;
    if (!a) {
      return;
    }
    const theirAreas = canonAreas(fromState(a));
    const base = { roomsRev: a.rooms_rev, zonesRev: a.zones_rev, key: theirAreas };
    if (!mine.current.dirtyAreas) {
      if (theirAreas !== mine.current.areasKey || areasBase == undefined) {
        adoptAreas(a);
      } else {
        setAreasBase(base);
      }
    } else if (theirAreas === mine.current.areasKey) {
      setAreasBase(base);
      setAreasChanged(false);
    } else if (areasBase != undefined && theirAreas !== areasBase.key) {
      setAreasChanged(true);
    }
    // eslint-disable-next-line react-hooks/exhaustive-deps
  }, [state]);

  // --- requests --------------------------------------------------------------------

  const pending = useRef(new Map<string, (r: Reply) => void>());

  const request = useCallback(
    (body: RequestBody, onOk: (r: Reply) => void) => {
      if (!send) {
        toast("This data source can't publish: connect Foxglove to the robot's bridge.", true);
        return;
      }
      const id = `${Date.now().toString(36)}-${nextId++}`;
      if (!send({ id, ...body })) {
        toast("Couldn't publish the request.", true);
        return;
      }
      const waiting = pending.current;
      waiting.set(id, onOk);
      setBusy(waiting.size);
      setTimeout(() => {
        if (waiting.delete(id)) {
          setBusy(waiting.size);
          toast("No reply from the map filter: is nav running?", true);
        }
      }, SAVE_TIMEOUT_MS);
    },
    [send, toast],
  );

  useEffect(() => {
    for (const r of replies) {
      const onOk = r.id == undefined ? undefined : pending.current.get(r.id);
      if (!onOk) {
        if (r.id == undefined && !r.ok) {
          toast(r.error ?? "request refused", true);
        }
        continue;
      }
      pending.current.delete(r.id!);
      setBusy(pending.current.size);
      if (r.ok) {
        onOk(r);
      } else {
        toast(r.error ?? "refused", true);
      }
    }
  }, [replies, toast]);

  // --- preview ---------------------------------------------------------------------

  const comps = useMemo(() => (raw ? components(raw, occupied) : undefined), [raw, occupied]);
  const sp = useMemo(
    () => (comps ? specks(comps, speck) : { mask: new Uint8Array(0), count: 0 }),
    [comps, speck],
  );
  const committedLabels = useMemo(() => (raw ? labelMap(edits, raw) : undefined), [raw, edits]);
  const labels = useMemo(() => {
    if (!raw || !committedLabels) {
      return undefined;
    }
    if (!live) {
      return committedLabels;
    }
    const l = Int8Array.from(committedLabels);
    paintEdit(live, raw, l);
    return l;
  }, [raw, committedLabels, live]);
  const out = useMemo(
    () => (raw && labels ? applyLabels(raw, sp.mask, labels, soft) : undefined),
    [raw, labels, sp, soft],
  );
  const speckCells = useMemo(() => sp.mask.reduce((a, b) => a + b, 0), [sp]);
  const editedCells = useMemo(
    () => (committedLabels ? committedLabels.reduce((a, b) => a + (b !== 0 ? 1 : 0), 0) : 0),
    [committedLabels],
  );

  const image = useMemo(
    () =>
      raw && out && labels
        ? buildImage({
            view,
            grid: raw,
            out,
            speckMask: sp.mask,
            labels,
            showEdits,
            soft,
            occupied,
          })
        : undefined,
    [view, raw, out, sp, labels, showEdits, soft, occupied],
  );
  const keepoutImg = useMemo(() => (keepout ? keepoutImage(keepout) : undefined), [keepout]);

  // What the node published, against what this preview says it should be.
  const mismatch = useMemo(() => {
    if (dirtyMap || live || !raw || !out || !planning || state?.applied !== true) {
      return 0;
    }
    if (!sameGeometry(raw, planning)) {
      return -1;
    }
    let n = 0;
    for (let k = 0; k < out.length; k++) {
      if (out[k] !== planning.data[k]) {
        n++;
      }
    }
    return n;
  }, [dirtyMap, live, raw, out, planning, state]);

  // Zones the robot has saved but Nav2 was not given: they stop nobody.
  const zonesAt = useRef({ rev: "", at: 0 });
  if (state?.areas && state.areas.zones_rev !== zonesAt.current.rev) {
    zonesAt.current = { rev: state.areas.zones_rev, at: Date.now() };
  }
  const unguarded = useMemo(
    () => (state?.areas ? notInMask(state.areas.zones, keepout) : []),
    [state, keepout],
  );

  // --- view transform --------------------------------------------------------------

  useLayoutEffect(() => {
    const el = wrapRef.current;
    if (!el) {
      return;
    }
    const ro = new ResizeObserver(() => {
      setSize({ w: el.clientWidth, h: el.clientHeight });
    });
    ro.observe(el);
    setSize({ w: el.clientWidth, h: el.clientHeight });
    return () => {
      ro.disconnect();
    };
  }, []);

  const fit = useCallback(() => {
    if (!raw || size.w === 0 || size.h === 0) {
      return;
    }
    ownView.current = false;
    const s = Math.max(0.05, Math.min(size.w / raw.width, size.h / raw.height) * 0.95);
    setXf({ s, tx: (size.w - raw.width * s) / 2, ty: (size.h - raw.height * s) / 2 });
  }, [raw, size]);

  // Fit each new map, and while nobody has zoomed or panned, each new size (the
  // banners of the first second come and go).
  useEffect(() => {
    if (!raw || size.w === 0) {
      return;
    }
    const g = `${raw.width}x${raw.height}@${raw.ox},${raw.oy}`;
    if (fittedFor.current !== g || !ownView.current) {
      fittedFor.current = g;
      fit();
    }
  }, [raw, size, fit]);

  const toWorld = useCallback(
    (sx: number, sy: number): Hover | undefined => {
      if (!raw || !xf) {
        return undefined;
      }
      const ci = (sx - xf.tx) / xf.s;
      const cj = raw.height - (sy - xf.ty) / xf.s;
      return {
        sx,
        sy,
        x: raw.ox + ci * raw.resolution,
        y: raw.oy + cj * raw.resolution,
        i: Math.floor(ci),
        j: Math.floor(cj),
      };
    },
    [raw, xf],
  );

  const toScreen = useCallback(
    (x: number, y: number): [number, number] =>
      raw && xf
        ? [
            xf.tx + ((x - raw.ox) / raw.resolution) * xf.s,
            xf.ty + (raw.height - (y - raw.oy) / raw.resolution) * xf.s,
          ]
        : [0, 0],
    [raw, xf],
  );

  /** A corner where the pointer is: on another area's corner if one is near,
   * and with Shift straight across or up from ``from``. */
  const cornerAt = useCallback(
    (w: Hover, from: Pt | undefined, shift: boolean, skip?: number): Pt => {
      let best: Pt = [round3(w.x), round3(w.y)];
      if (shift && from) {
        const across = Math.abs(w.x - from[0]) > Math.abs(w.y - from[1]);
        return across ? [best[0], from[1]] : [from[0], best[1]];
      }
      let dist = SNAP_PX;
      for (const a of areas) {
        if (a.id === skip) {
          continue;
        }
        for (const p of a.points) {
          const [x, y] = toScreen(p[0], p[1]);
          const d = Math.hypot(x - w.sx, y - w.sy);
          if (d < dist) {
            best = p;
            dist = d;
          }
        }
      }
      return best;
    },
    [areas, toScreen],
  );

  /** The areas as drawn: with the one being dragged where it is now. */
  const shown = useMemo(() => {
    if (!liveArea) {
      return areas;
    }
    return areas.some((a) => a.id === liveArea.id)
      ? areas.map((a) => (a.id === liveArea.id ? liveArea : a))
      : [...areas, liveArea];
  }, [areas, liveArea]);

  // Wheel zoom about the cursor (a native listener: React's wheel handler is passive).
  useEffect(() => {
    const c = canvasRef.current;
    if (!c) {
      return;
    }
    const onWheel = (e: WheelEvent) => {
      e.preventDefault();
      const rect = c.getBoundingClientRect();
      const mx = e.clientX - rect.left;
      const my = e.clientY - rect.top;
      ownView.current = true;
      const f = Math.exp(-e.deltaY * (e.deltaMode === 1 ? 0.05 : 0.0015));
      setXf((x) => {
        if (!x) {
          return x;
        }
        const s = Math.min(200, Math.max(0.05, x.s * f));
        const k = s / x.s;
        return { s, tx: mx - (mx - x.tx) * k, ty: my - (my - x.ty) * k };
      });
    };
    c.addEventListener("wheel", onWheel, { passive: false });
    return () => {
      c.removeEventListener("wheel", onWheel);
    };
  }, []);

  // --- drawing ---------------------------------------------------------------------

  useEffect(() => {
    const c = canvasRef.current;
    const ctx = c?.getContext("2d");
    if (!c || !ctx) {
      return;
    }
    const dpr = window.devicePixelRatio > 0 ? window.devicePixelRatio : 1;
    if (c.width !== Math.round(size.w * dpr) || c.height !== Math.round(size.h * dpr)) {
      c.width = Math.round(size.w * dpr);
      c.height = Math.round(size.h * dpr);
    }
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    ctx.clearRect(0, 0, size.w, size.h);
    if (!raw || !image || !xf) {
      return;
    }
    const { s, tx, ty } = xf;
    ctx.imageSmoothingEnabled = false;
    ctx.drawImage(image, tx, ty, raw.width * s, raw.height * s);

    // The mask Nav2 has now: only where it can differ from the zones drawn here.
    if (showAreas && (dirtyAreas || !hasAreas) && keepout && keepoutImg) {
      const [kx, ky] = toScreen(keepout.ox, keepout.oy + keepout.height * keepout.resolution);
      const k = (keepout.resolution / raw.resolution) * s;
      ctx.drawImage(keepoutImg, kx, ky, keepout.width * k, keepout.height * k);
    }

    // cell grid when zoomed in
    if (s >= 14) {
      ctx.strokeStyle = "rgba(128,128,128,0.25)";
      ctx.lineWidth = 1;
      ctx.beginPath();
      const i0 = Math.max(0, Math.floor(-tx / s));
      const i1 = Math.min(raw.width, Math.ceil((size.w - tx) / s));
      const j0 = Math.max(0, Math.floor(-ty / s));
      const j1 = Math.min(raw.height, Math.ceil((size.h - ty) / s));
      for (let i = i0; i <= i1; i++) {
        ctx.moveTo(Math.round(tx + i * s) + 0.5, ty + j0 * s);
        ctx.lineTo(Math.round(tx + i * s) + 0.5, ty + j1 * s);
      }
      for (let j = j0; j <= j1; j++) {
        ctx.moveTo(tx + i0 * s, Math.round(ty + j * s) + 0.5);
        ctx.lineTo(tx + i1 * s, Math.round(ty + j * s) + 0.5);
      }
      ctx.stroke();
    }

    if (showAreas) {
      drawAreas(ctx, shown, toScreen, { selected, corner, handles: tool === "select" });
      if (draft.length > 0) {
        const last = draft[draft.length - 1];
        const next = hover ? cornerAt(hover, last, hover.shift === true) : undefined;
        drawDraft(ctx, draft, next, toScreen, areaKind === "zone" ? "232, 48, 48" : "47, 111, 224");
      }
    }
    if (goal) {
      drawSpot(ctx, goal, toScreen, "20, 160, 70");
    }

    // the robot
    if (pose) {
      const [px, py] = toScreen(pose.x, pose.y);
      const len = Math.max(14, (0.35 / raw.resolution) * s);
      const stale = now - pose.at > POSE_STALE_MS;
      ctx.save();
      ctx.translate(px, py);
      ctx.rotate(-pose.yaw);
      ctx.beginPath();
      ctx.moveTo(len * 0.6, 0);
      ctx.lineTo(-len * 0.4, len * 0.35);
      ctx.lineTo(-len * 0.2, 0);
      ctx.lineTo(-len * 0.4, -len * 0.35);
      ctx.closePath();
      ctx.fillStyle = stale ? "rgba(140,140,140,0.8)" : "rgba(30,200,90,0.9)";
      ctx.strokeStyle = "#0b3d1d";
      ctx.lineWidth = 1.5;
      ctx.fill();
      ctx.stroke();
      ctx.restore();
    }

    // the brush or the rectangle being drawn
    if (live && "rect" in live) {
      const [x0, y0, x1, y1] = live.rect;
      const [ax, ay] = toScreen(Math.min(x0, x1), Math.max(y0, y1));
      const [bx, by] = toScreen(Math.max(x0, x1), Math.min(y0, y1));
      ctx.strokeStyle = "#ffd400";
      ctx.lineWidth = 1.5;
      ctx.setLineDash([5, 4]);
      ctx.strokeRect(ax, ay, bx - ax, by - ay);
      ctx.setLineDash([]);
    }
    if (hover && tool === "brush" && !spaceDown.current) {
      ctx.strokeStyle = "#ffd400";
      ctx.lineWidth = 1.5;
      if (brush === 1) {
        const [ax, ay] = toScreen(
          raw.ox + hover.i * raw.resolution,
          raw.oy + (hover.j + 1) * raw.resolution,
        );
        ctx.strokeRect(ax, ay, s, s);
      } else {
        ctx.beginPath();
        ctx.arc(hover.sx, hover.sy, (radius / raw.resolution) * s, 0, 2 * Math.PI);
        ctx.stroke();
      }
    }

    // scale bar
    const m = niceLength(s / raw.resolution);
    const bar = (m / raw.resolution) * s;
    ctx.fillStyle = "rgba(0,0,0,0.55)";
    ctx.fillRect(8, size.h - 26, bar + 16, 20);
    ctx.fillStyle = "#fff";
    ctx.fillRect(16, size.h - 12, bar, 3);
    ctx.font = "11px system-ui, sans-serif";
    ctx.fillText(m >= 1 ? `${m} m` : `${Math.round(m * 100)} cm`, 16, size.h - 15);
  }, [
    raw,
    image,
    xf,
    size,
    keepout,
    keepoutImg,
    showAreas,
    dirtyAreas,
    hasAreas,
    shown,
    selected,
    corner,
    draft,
    areaKind,
    goal,
    toScreen,
    cornerAt,
    pose,
    now,
    live,
    hover,
    tool,
    brush,
    radius,
  ]);

  // --- editing ---------------------------------------------------------------------

  const commit = useCallback(
    (op: Edit) => {
      setUndo((u) => [...u.slice(-199), { edits, speck, areas }]);
      setRedo([]);
      setEdits((es) => [...es, op]);
    },
    [edits, speck, areas],
  );

  const changeAreas = useCallback(
    (next: Area[]) => {
      setUndo((u) => [...u.slice(-199), { edits, speck, areas }]);
      setRedo([]);
      setAreas(next);
    },
    [edits, speck, areas],
  );

  const doUndo = useCallback(() => {
    const last = undo[undo.length - 1];
    if (!last) {
      return;
    }
    setRedo((r) => [...r, { edits, speck, areas }]);
    setUndo(undo.slice(0, -1));
    setEdits(last.edits);
    setSpeck(last.speck);
    setAreas(last.areas);
    setCorner(undefined);
  }, [undo, edits, speck, areas]);

  const doRedo = useCallback(() => {
    const next = redo[redo.length - 1];
    if (!next) {
      return;
    }
    setUndo((u) => [...u, { edits, speck, areas }]);
    setRedo(redo.slice(0, -1));
    setEdits(next.edits);
    setSpeck(next.speck);
    setAreas(next.areas);
    setCorner(undefined);
  }, [redo, edits, speck, areas]);

  // A run of speck changes (dragging the slider) is one undo step.
  const speckRun = useRef(false);
  const changeSpeck = useCallback(
    (n: number) => {
      const v = Math.max(0, Math.min(1000, Math.round(n)));
      if (!Number.isFinite(v) || v === speck) {
        return;
      }
      if (!speckRun.current) {
        setUndo((u) => [...u.slice(-199), { edits, speck, areas }]);
      }
      speckRun.current = true;
      setRedo([]);
      setSpeck(v);
    },
    [edits, speck, areas],
  );

  const save = useCallback(() => {
    if (!state || !baseline) {
      toast("No map filter on the robot yet (it runs in nav_helpers, with Nav2).", true);
      return;
    }
    const bad = areas.find((a) => wrong.has(a.id));
    if (dirtyAreas && bad) {
      setSelected(bad.id);
      setShowList(true);
      const what = bad.kind === "room" ? "room" : "no-go zone";
      toast(`Not saved: the ${what} "${bad.name || "(no name)"}" ${wrong.get(bad.id) ?? ""}`, true);
      return;
    }
    if (dirtyMap) {
      request({ action: "save", edits, speck_max_cells: speck, base_rev: baseline.rev }, (r) => {
        toast(`Saved (rev ${r.rev ?? "?"}): /alfie/nav/map_planning republished`);
      });
    }
    if (dirtyAreas) {
      const rooms = areas.filter((a) => a.kind === "room");
      const zones = areas.filter((a) => a.kind === "zone");
      request(
        {
          action: "save_areas",
          rooms: rooms.map(({ name, points, spot }) => ({ name, points, spot })),
          zones: zones.map(({ name, points }) => ({ name, points })),
          rooms_rev: areasBase.roomsRev,
          zones_rev: areasBase.zonesRev,
        },
        () => {
          toast(`Saved ${rooms.length} room(s) and ${zones.length} no-go zone(s)`);
        },
      );
    }
  }, [
    state,
    baseline,
    areas,
    wrong,
    dirtyAreas,
    dirtyMap,
    areasBase,
    edits,
    speck,
    request,
    toast,
  ]);

  const revert = useCallback(() => {
    if (!state) {
      return;
    }
    const run = () => {
      setDraft([]);
      mine.current = { ...mine.current, dirtyMap: false, dirtyAreas: false };
      adoptEdits(state);
      if (state.areas) {
        adoptAreas(state.areas);
      }
    };
    if (!dirty) {
      run();
      return;
    }
    setAsk({
      title: "Revert to what is saved?",
      body: "Your unsaved changes to the map, the rooms and the no-go zones are lost; the editor goes back to what the robot has.",
      confirm: "Revert",
      run,
    });
  }, [state, dirty, adoptEdits, adoptAreas]);

  // --- rooms and no-go zones ---------------------------------------------------------

  const chooseTool = useCallback((t: Tool) => {
    setTool(t);
    if (t === "brush" || t === "rect") {
      lastPaint.current = t;
    }
    setDraft([]);
    setCorner(undefined);
    if (t !== "pan" && t !== "brush" && t !== "rect") {
      setShowAreas(true);
    }
  }, []);

  /** Free, Wall, ... only mean something to Brush and Rect: picking one while
   * drawing rooms goes back to painting, not on with a room. */
  const pickClass = (c: EditClass) => {
    setCls(c);
    if (tool !== "brush" && tool !== "rect") {
      chooseTool(lastPaint.current);
    }
  };

  const addArea = useCallback(
    (points: Pt[]) => {
      if (crossesItself(points)) {
        toast("The outline crosses itself: take back corners with Backspace.", true);
        return;
      }
      if (Math.abs(signedArea(points)) < MIN_AREA_M2) {
        toast("Too small: drag a bigger box, or click the corners one by one with Outline.", true);
        return;
      }
      const a: Area = {
        id: newAreaId(),
        kind: areaKind,
        name: areaKind === "zone" ? freeZoneName(areas) : "",
        points,
        spot: null,
      };
      changeAreas([...areas, a]);
      chooseTool("select");
      setSelected(a.id);
      setShowList(true);
      if (a.kind === "room") {
        setNaming(a.id);
      }
    },
    [areas, areaKind, changeAreas, chooseTool, toast],
  );

  const replaceArea = useCallback(
    (a: Area) => {
      changeAreas(areas.map((b) => (b.id === a.id ? a : b)));
    },
    [areas, changeAreas],
  );

  const deleteArea = useCallback(
    (id: number) => {
      changeAreas(areas.filter((a) => a.id !== id));
      setSelected(undefined);
      setCorner(undefined);
    },
    [areas, changeAreas],
  );

  /** Delete: the picked corner, or else the selected area. */
  const deletePicked = () => {
    const a = areas.find((b) => b.id === selected);
    if (!a) {
      return;
    }
    if (corner == undefined) {
      deleteArea(a.id);
    } else if (a.points.length <= 3) {
      toast(
        "An outline needs three corners. Esc lets go of the corner; Delete then deletes it all.",
      );
    } else {
      replaceArea(withoutCorner(a, corner));
      setCorner(undefined);
    }
  };

  const onNamed = useCallback(() => {
    setNaming(undefined);
  }, []);

  const lostBecause =
    where == undefined || where.state === "ok" || where.state === "off"
      ? undefined
      : where.state === "lost"
        ? `he doesn't know where he is${where.why ? `: ${where.why}` : ""}`
        : where.state === "moved"
          ? "he is being carried"
          : "he is working out where he is";
  const noGo = !send
    ? "This data source can't publish"
    : dirtyAreas
      ? "Save first: he goes by what the robot has"
      : lostBecause != undefined
        ? `Not now: ${lostBecause}`
        : undefined;

  const go = (room: string) => {
    setAsk({
      title: `Send Alfie to the ${room}?`,
      body: "He starts driving at once. Stop, above the list, ends it.",
      confirm: "Go",
      run: () => {
        request({ action: "go", room }, (r) => {
          setGoal(r.goal);
          toast(`On his way to the ${room}`);
        });
      },
    });
  };

  const stop = () => {
    request({ action: "stop" }, () => {
      setGoal(undefined);
      toast("Stopped: his goals are cancelled");
    });
  };

  // He is there (or someone sent him elsewhere and he passed it): no marker.
  useEffect(() => {
    if (goal && pose && Math.hypot(goal[0] - pose.x, goal[1] - pose.y) < 0.4) {
      setGoal(undefined);
    }
  }, [goal, pose]);

  const rectFor = useCallback(
    (i0: number, j0: number, i1: number, j1: number): Edit | undefined => {
      if (!raw) {
        return undefined;
      }
      const r = raw.resolution;
      return {
        cls,
        rect: [
          round3(raw.ox + Math.min(i0, i1) * r),
          round3(raw.oy + Math.min(j0, j1) * r),
          round3(raw.ox + (Math.max(i0, i1) + 1) * r),
          round3(raw.oy + (Math.max(j0, j1) + 1) * r),
        ],
      };
    },
    [raw, cls],
  );

  const onPointerDown = (e: PointerEvent<HTMLCanvasElement>) => {
    rootRef.current?.focus({ preventScroll: true });
    if (!raw || !xf || ask) {
      return;
    }
    const rect = e.currentTarget.getBoundingClientRect();
    const sx = e.clientX - rect.left;
    const sy = e.clientY - rect.top;
    const w = toWorld(sx, sy);
    if (!w) {
      return;
    }
    e.currentTarget.setPointerCapture(e.pointerId);
    const panning = e.button === 1 || e.button === 2 || tool === "pan" || spaceDown.current;
    if (panning) {
      drag.current = { kind: "pan", id: e.pointerId, sx, sy, tx: xf.tx, ty: xf.ty };
    } else if (e.button === 0 && tool === "brush") {
      const p: [number, number] = [round3(w.x), round3(w.y)];
      drag.current = { kind: "brush", id: e.pointerId, points: [p] };
      setLive({ cls, stroke: [p], r: radius });
    } else if (e.button === 0 && tool === "rect") {
      drag.current = { kind: "rect", id: e.pointerId, i0: w.i, j0: w.j };
      setLive(rectFor(w.i, w.j, w.i, w.j));
    } else if (e.button === 0 && hasAreas) {
      areaPointerDown(e, w);
    }
  };

  const areaPointerDown = (e: PointerEvent<HTMLCanvasElement>, w: Hover) => {
    const { sx, sy } = w;
    const sel = areas.find((a) => a.id === selected);
    const start = (what: AreaDrag["what"], area: Area, k = 0) => {
      drag.current = { kind: "area", id: e.pointerId, what, area, k, x: w.x, y: w.y, sx, sy };
    };
    if (tool === "outline") {
      const near = (p: Pt | undefined) => {
        const [x, y] = p ? toScreen(p[0], p[1]) : [-1e9, -1e9];
        return Math.hypot(x - sx, y - sy) < SNAP_PX;
      };
      const last = draft[draft.length - 1];
      if (near(draft[0]) || near(last)) {
        // Back at the first corner, or a double click: done.
        if (draft.length >= 3) {
          addArea(draft);
        }
      } else {
        setDraft([...draft, cornerAt(w, last, e.shiftKey)]);
      }
    } else if (tool === "box") {
      const p = cornerAt(w, undefined, false);
      const area: Area = { id: -1, kind: areaKind, name: "", points: boxPoints(p, p), spot: null };
      start("box", area);
      const d = drag.current as AreaDrag;
      [d.x, d.y] = p;
    } else if (tool === "spot") {
      if (sel?.kind !== "room" || !contains(sel.points, w.x, w.y)) {
        toast("The spot has to be inside the room's outline.", true);
        return;
      }
      const area: Area = { ...sel, spot: [round3(w.x), round3(w.y), sel.spot?.[2] ?? 0] };
      start("place", area);
      (drag.current as AreaDrag).live = area;
      setLiveArea(area);
    } else if (tool === "select") {
      const h = sel ? handleAt(sel, sx, sy, toScreen) : undefined;
      if (sel && h) {
        if (h.on === "corner") {
          setCorner(h.k);
          start("corner", sel, h.k);
        } else if (h.on === "edge") {
          setCorner(undefined);
          start("corner", insertCorner(sel, h.k, [round3(w.x), round3(w.y)]), h.k + 1);
        } else {
          start(h.on, sel);
        }
        return;
      }
      const a = showAreas ? areaAt(areas, w.x, w.y) : undefined;
      setSelected(a?.id);
      setCorner(undefined);
      if (a) {
        start("move", a);
      } else if (xf) {
        drag.current = { kind: "pan", id: e.pointerId, sx, sy, tx: xf.tx, ty: xf.ty };
      }
    }
  };

  const areaPointerMove = (d: AreaDrag, w: Hover, shift: boolean) => {
    if (d.live == undefined && Math.hypot(w.sx - d.sx, w.sy - d.sy) < CLICK_PX) {
      return;
    }
    const a = d.area;
    const spot = a.spot ?? [w.x, w.y, 0];
    const p: Pt = [round3(w.x), round3(w.y)];
    let next: Area = a;
    if (d.what === "corner") {
      const n = a.points.length;
      next = withCorner(a, d.k, cornerAt(w, a.points[(d.k + n - 1) % n], shift, a.id));
    } else if (d.what === "move") {
      next = moved(a, w.x - d.x, w.y - d.y);
    } else if (d.what === "spot") {
      next = { ...a, spot: [p[0], p[1], spot[2]] };
    } else if (d.what === "heading" || d.what === "place") {
      const far = Math.hypot(w.sx - d.sx, w.sy - d.sy) >= CLICK_PX * 2;
      const yaw = Math.atan2(w.y - spot[1], w.x - spot[0]);
      next = far ? { ...a, spot: [spot[0], spot[1], round3(yaw)] } : a;
    } else {
      next = { ...a, points: boxPoints([d.x, d.y], cornerAt(w, undefined, false)) };
    }
    d.live = next;
    setLiveArea(next);
  };

  const onPointerMove = (e: PointerEvent<HTMLCanvasElement>) => {
    const rect = e.currentTarget.getBoundingClientRect();
    const sx = e.clientX - rect.left;
    const sy = e.clientY - rect.top;
    const w = toWorld(sx, sy);
    setHover(w ? { ...w, shift: e.shiftKey } : w);
    const d = drag.current;
    if (d?.id !== e.pointerId || !w) {
      return;
    }
    if (d.kind === "pan") {
      ownView.current = true;
      setXf((x) => (x ? { ...x, tx: d.tx + sx - d.sx, ty: d.ty + sy - d.sy } : x));
    } else if (d.kind === "brush") {
      const last = d.points[d.points.length - 1]!;
      const step = Math.max(radius * 0.5, res * 0.5);
      if (Math.hypot(w.x - last[0], w.y - last[1]) >= step) {
        d.points = [...d.points, [round3(w.x), round3(w.y)]];
        setLive({ cls, stroke: d.points, r: radius });
      }
    } else if (d.kind === "rect") {
      setLive(rectFor(d.i0, d.j0, w.i, w.j));
    } else {
      areaPointerMove(d, w, e.shiftKey);
    }
  };

  const endDrag = (e: PointerEvent<HTMLCanvasElement>, cancel: boolean) => {
    const d = drag.current;
    if (d?.id !== e.pointerId) {
      return;
    }
    drag.current = undefined;
    if (d.kind === "area") {
      setLiveArea(undefined);
      if (cancel || !d.live) {
        return;
      }
      if (d.what === "box") {
        addArea(d.live.points);
        return;
      }
      const [x, y] = d.live.spot ?? [0, 0];
      if (d.what === "spot" && !contains(d.live.points, x, y)) {
        toast("The spot has to be inside the room's outline.", true);
        return;
      }
      replaceArea(d.live);
      if (d.what === "corner") {
        setCorner(d.k);
      } else if (d.what === "place") {
        chooseTool("select");
      }
      return;
    }
    if (!cancel && live && d.kind !== "pan") {
      commit(live);
    }
    setLive(undefined);
  };

  // --- keyboard --------------------------------------------------------------------
  // Keys only count while focus is inside this panel. Handled keys stop here so
  // Foxglove's own shortcuts don't fire as well.

  const onKeyDown = (e: KeyboardEvent<HTMLDivElement>) => {
    if (ask) {
      if (e.key === "Escape") {
        setAsk(undefined);
        e.stopPropagation();
      }
      return;
    }
    const tag = (e.target as HTMLElement).tagName;
    if (tag === "INPUT" || tag === "SELECT" || tag === "TEXTAREA") {
      return;
    }
    const mod = e.ctrlKey || e.metaKey;
    const k = e.key.toLowerCase();
    let handled = true;
    if (k === " ") {
      spaceDown.current = true;
    } else if (mod && k === "z" && !e.shiftKey) {
      doUndo();
    } else if (mod && (k === "y" || (k === "z" && e.shiftKey))) {
      doRedo();
    } else if (mod && k === "s") {
      save();
    } else if (mod) {
      handled = false;
    } else if (k === "b") {
      chooseTool("brush");
    } else if (k === "r") {
      chooseTool("rect");
    } else if (k === "h" || k === "p") {
      chooseTool("pan");
    } else if (hasAreas && k === "s") {
      chooseTool("select");
    } else if (hasAreas && k === "o") {
      chooseTool("outline");
    } else if (hasAreas && k === "x") {
      chooseTool("box");
    } else if (hasAreas && k === "n") {
      setAreaKind((a) => (a === "room" ? "zone" : "room"));
    } else if (k === "enter" && draft.length >= 3) {
      addArea(draft);
    } else if (k === "backspace" && draft.length > 0) {
      setDraft(draft.slice(0, -1));
    } else if ((k === "delete" || k === "backspace") && tool === "select") {
      deletePicked();
    } else if (k === "1" || k === "2" || k === "3" || k === "4") {
      pickClass(CLASSES[Number(k) - 1]!);
    } else if (k === "[") {
      setBrush((b) => BRUSHES[Math.max(0, BRUSHES.indexOf(b) - 1)] ?? b);
    } else if (k === "]") {
      setBrush((b) => BRUSHES[Math.min(BRUSHES.length - 1, BRUSHES.indexOf(b) + 1)] ?? b);
    } else if (k === "v") {
      setView((v) => (v === "raw" ? "clean" : v === "clean" ? "diff" : "raw"));
    } else if (k === "f") {
      fit();
    } else if (k === "k") {
      setShowAreas((s) => !s);
    } else if (k === "escape") {
      if (drag.current || draft.length > 0) {
        drag.current = undefined;
        setLive(undefined);
        setLiveArea(undefined);
        setDraft([]);
      } else if (tool === "spot") {
        chooseTool("select");
      } else if (corner != undefined) {
        setCorner(undefined);
      } else {
        setSelected(undefined);
      }
    } else {
      handled = false;
    }
    if (handled) {
      e.preventDefault();
      e.stopPropagation();
    }
  };

  const onKeyUp = (e: KeyboardEvent<HTMLDivElement>) => {
    if (e.key === " ") {
      spaceDown.current = false;
      e.preventDefault();
      e.stopPropagation();
    }
  };

  // --- render ----------------------------------------------------------------------

  const hoverRaw =
    hover && raw && hover.i >= 0 && hover.i < raw.width && hover.j >= 0 && hover.j < raw.height
      ? hover.j * raw.width + hover.i
      : undefined;
  const painting = tool === "brush" || tool === "rect";
  const outlining = tool === "outline" || tool === "box";
  const zoneCount = areas.filter((a) => a.kind === "zone").length;
  const fmt = (v: number | undefined) => (v == undefined ? "" : v < 0 ? "unknown" : String(v));

  const banners: { text: string; bad: boolean }[] = [];
  if (!state) {
    banners.push({
      bad: false,
      text:
        "Waiting for the map filter on /alfie/nav/map_editor/state. It runs inside nav_helpers " +
        "when Nav2 runs (alfie@nav); you can look but not save until it answers.",
    });
  }
  if (!raw) {
    banners.push({ bad: false, text: "Waiting for RTAB-Map's grid on /alfie/nav/map." });
  }
  if (!send) {
    banners.push({
      bad: false,
      text: "This data source can't publish: viewing only. Connect to the robot's bridge to save.",
    });
  }
  if (state?.error) {
    banners.push({ bad: true, text: `Edits file: ${state.error}` });
  }
  for (const w of state?.warnings ?? []) {
    banners.push({ bad: state?.applied === false, text: w });
  }
  if (remoteChanged) {
    banners.push({
      bad: true,
      text: "The edits changed on the robot since you loaded them. Revert to see them (your changes are lost), or keep editing: saving will be refused.",
    });
  }
  if (state && !hasAreas) {
    banners.push({
      bad: false,
      text: "The map filter on the robot is older than this panel: rooms and no-go zones need the alfie_nav of the same change.",
    });
  }
  if (state?.areas?.error != undefined) {
    banners.push({ bad: true, text: `Rooms file: ${state.areas.error}` });
  }
  for (const w of state?.areas?.warnings ?? []) {
    banners.push({ bad: true, text: w });
  }
  if (areasChanged) {
    banners.push({
      bad: true,
      text: "The rooms or no-go zones changed on the robot since you loaded them. Revert to see them (your changes are lost); saving yours will be refused.",
    });
  }
  if (unguarded.length > 0 && now - zonesAt.current.at > MASK_GRACE_MS) {
    banners.push({
      bad: true,
      text: `Not in force: Nav2's keepout mask doesn't have the no-go zone(s) ${unguarded.join(", ")}. Is nav running?`,
    });
  }
  if (mismatch > 0) {
    banners.push({
      bad: true,
      text: `The published planning map differs from this preview in ${mismatch} cells: the node and the panel disagree (or the map just changed).`,
    });
  }

  return (
    <div className="me-app" ref={rootRef} tabIndex={-1} onKeyDown={onKeyDown} onKeyUp={onKeyUp}>
      <div className="me-bar">
        <div className="me-group" title="What the canvas shows (V)">
          {(["raw", "clean", "diff"] as View[]).map((v) => (
            <button
              key={v}
              className={`me-btn${view === v ? " on" : ""}`}
              onClick={() => {
                setView(v);
              }}
            >
              {v === "raw" ? "Raw" : v === "clean" ? "Cleaned" : "Diff"}
            </button>
          ))}
        </div>
        <div className="me-group">
          <button
            className={`me-btn${tool === "pan" ? " on" : ""}`}
            title="Pan (H); or drag with the middle/right button, or hold Space"
            onClick={() => {
              chooseTool("pan");
            }}
          >
            Pan
          </button>
        </div>
        <div className="me-sect">
          <span className="me-sect-name" title="Erase phantom obstacles, add walls and furniture">
            Clean map
          </span>
          <div className="me-group">
            {(["brush", "rect"] as Tool[]).map((t) => (
              <button
                key={t}
                className={`me-btn${tool === t ? " on" : ""}`}
                title={t === "brush" ? "Paint with a brush (B)" : "Paint a rectangle (R)"}
                onClick={() => {
                  chooseTool(t);
                }}
              >
                {t === "brush" ? "Brush" : "Rect"}
              </button>
            ))}
          </div>
          <div className="me-group" title="What Brush and Rect paint">
            {CLASSES.map((c) => (
              <button
                key={c}
                className={`me-btn me-cls-${c}${painting ? (cls === c ? " on" : "") : " me-idle"}`}
                title={CLASS_INFO[c].title}
                onClick={() => {
                  pickClass(c);
                }}
              >
                <span className="me-swatch" />
                {CLASS_INFO[c].label}
              </button>
            ))}
          </div>
          <label
            className={`me-field${tool === "brush" ? "" : " me-idle"}`}
            title="Brush diameter in cells ([ and ])"
          >
            Size
            <select
              value={brush}
              onChange={(e) => {
                setBrush(Number(e.target.value));
              }}
            >
              {BRUSHES.map((b) => (
                <option key={b} value={b}>
                  {b} ({Math.round(b * res * 100)} cm)
                </option>
              ))}
            </select>
          </label>
          <label
            className="me-field"
            title="Speck filter: occupied 8-connected blobs of at most this many cells become free (0 = off). Red in Raw and Diff."
          >
            Specks ≤
            <input
              type="range"
              min={0}
              max={SPECK_UI_MAX}
              value={Math.min(speck, SPECK_UI_MAX)}
              onChange={(e) => {
                changeSpeck(Number(e.target.value));
              }}
              onPointerUp={() => {
                speckRun.current = false;
              }}
              onKeyUp={() => {
                speckRun.current = false;
              }}
              onBlur={() => {
                speckRun.current = false;
              }}
            />
            <input
              type="number"
              className="me-num"
              min={0}
              max={1000}
              value={speck}
              onChange={(e) => {
                speckRun.current = false;
                changeSpeck(Number(e.target.value));
              }}
            />
            <span className="me-muted">
              {speck === 0 ? "off" : `${sp.count} specks, ${speckCells} cells`}
            </span>
          </label>
        </div>
        <div className="me-sect">
          <span className="me-sect-name">Rooms &amp; zones</span>
          <div className="me-group" title="Rooms and no-go zones">
            {(
              [
                ["select", "Select", "Select, move and reshape rooms and no-go zones (S)"],
                [
                  "outline",
                  "Outline",
                  "Click the corners; click the first one again, double-click or press Enter to finish (O). Shift keeps the line straight.",
                ],
                ["box", "Box", "Drag a box (X)"],
              ] as [Tool, string, string][]
            ).map(([t, text, title]) => (
              <button
                key={t}
                className={`me-btn${tool === t ? " on" : ""}`}
                title={title}
                disabled={!hasAreas}
                onClick={() => {
                  chooseTool(t);
                }}
              >
                {text}
              </button>
            ))}
          </div>
          <div className="me-group" title="What Outline and Box draw (N)">
            {(["room", "zone"] as AreaKind[]).map((a) => (
              <button
                key={a}
                className={`me-btn me-kind-${a}${outlining ? (areaKind === a ? " on" : "") : " me-idle"}`}
                disabled={!hasAreas}
                onClick={() => {
                  setAreaKind(a);
                  if (tool !== "outline" && tool !== "box") {
                    chooseTool("outline");
                  }
                }}
              >
                <span className="me-swatch" />
                {a === "room" ? "Room" : "No-go"}
              </button>
            ))}
          </div>
        </div>
        <div className="me-group">
          <button
            className="me-btn"
            disabled={undo.length === 0}
            title="Undo (Ctrl+Z)"
            onClick={doUndo}
          >
            Undo
          </button>
          <button
            className="me-btn"
            disabled={redo.length === 0}
            title="Redo (Ctrl+Shift+Z)"
            onClick={doRedo}
          >
            Redo
          </button>
          <button
            className="me-btn"
            disabled={!state}
            title="Back to what is saved on the robot"
            onClick={revert}
          >
            Revert
          </button>
          <button
            className="me-btn primary"
            disabled={!dirty || busy > 0 || !send || !state}
            title="Save to the robot (Ctrl+S): the map edits, the rooms and the no-go zones, in force at once"
            onClick={save}
          >
            {busy > 0 && dirty ? "Saving…" : "Save"}
          </button>
        </div>
        <div className="me-group">
          <button className="me-btn" title="Fit the map (F)" onClick={fit}>
            Fit
          </button>
          <label className="me-check" title="Show the rooms and no-go zones (K)">
            <input
              type="checkbox"
              checked={showAreas}
              onChange={(e) => {
                setShowAreas(e.target.checked);
              }}
            />
            Rooms
          </label>
          <label className="me-check" title="The list of rooms and no-go zones">
            <input
              type="checkbox"
              checked={showList}
              onChange={(e) => {
                setShowList(e.target.checked);
              }}
            />
            List
          </label>
          <label className="me-check" title="Tint edited cells in the Cleaned view">
            <input
              type="checkbox"
              checked={showEdits}
              onChange={(e) => {
                setShowEdits(e.target.checked);
              }}
            />
            Edits
          </label>
        </div>
      </div>

      {banners.length > 0 && (
        <div className="me-banners">
          {banners.map((b, i) => (
            <div key={i} className={`me-banner${b.bad ? " bad" : ""}`}>
              {b.text}
            </div>
          ))}
        </div>
      )}

      <div className="me-main">
        <div className="me-canvas-wrap" ref={wrapRef}>
          <canvas
            ref={canvasRef}
            className={`me-canvas tool-${tool}`}
            onMouseDown={(e) => {
              // The press focuses the panel itself (onPointerDown); left to the
              // browser it would take the focus back from a new room's name.
              e.preventDefault();
            }}
            onPointerDown={onPointerDown}
            onPointerMove={onPointerMove}
            onPointerUp={(e) => {
              endDrag(e, false);
            }}
            onPointerCancel={(e) => {
              endDrag(e, true);
            }}
            onPointerLeave={() => {
              setHover(undefined);
            }}
            onContextMenu={(e) => {
              e.preventDefault();
            }}
          />
          <Legend view={view} painted={showEdits && edits.length > 0} />
          {draft.length > 0 && (
            <div className="me-hint">
              {draft.length < 3
                ? "Click the next corner. Shift: straight. Backspace: back. Esc: cancel."
                : "Click the first corner, double-click or press Enter to finish."}
            </div>
          )}
          {outlining && hasAreas && draft.length === 0 && !liveArea && (
            <div className="me-hint">
              New {areaKind === "room" ? "room" : "no-go zone"}:{" "}
              {tool === "box" ? "drag a box." : "click its corners one by one."} To erase obstacles,
              pick Free instead.
            </div>
          )}
          {tool === "spot" && (
            <div className="me-hint">
              Press where he should stand and drag the way he should face. Esc: cancel.
            </div>
          )}
        </div>
        {showList && (hasAreas || !state) && (
          <div className="me-side">
            <div className="me-where">
              <span className={lostBecause != undefined ? "me-dirty" : ""}>
                {where == undefined || where.state === "off"
                  ? "Alfie"
                  : lostBecause != undefined
                    ? `Alfie: ${lostBecause}`
                    : where.room
                      ? `Alfie is in the ${where.room}`
                      : "Alfie knows where he is"}
              </span>
              <div className="me-area-btns">
                <button
                  className="me-btn danger"
                  disabled={!send}
                  title="Cancel where he is going"
                  onClick={stop}
                >
                  Stop
                </button>
                <button
                  className="me-btn"
                  disabled={!send}
                  title="Have him compare what he sees with the map; he may look all the way round"
                  onClick={() => {
                    request({ action: "localize" }, () => {
                      toast("Checking where he is");
                    });
                  }}
                >
                  Check position
                </button>
              </div>
            </div>
            <AreaList
              areas={shown}
              selected={selected}
              problems={wrong}
              naming={naming}
              noGo={noGo}
              placingSpot={tool === "spot"}
              onNamed={onNamed}
              onSelect={(id) => {
                chooseTool("select");
                setSelected(id);
              }}
              onRename={(id, name) => {
                const a = areas.find((b) => b.id === id);
                if (a) {
                  replaceArea({ ...a, name });
                }
              }}
              onDelete={deleteArea}
              onPlaceSpot={() => {
                chooseTool(tool === "spot" ? "select" : "spot");
              }}
              onClearSpot={(id) => {
                const a = areas.find((b) => b.id === id);
                if (a) {
                  replaceArea({ ...a, spot: null });
                }
              }}
              onGo={go}
            />
          </div>
        )}
      </div>

      <div className="me-status">
        <span>
          <b>{state?.map ?? "map"}</b>
          {state
            ? state.saved != undefined
              ? `: map edits rev ${state.rev}, saved ${state.saved}`
              : ": no map edits saved"
            : ""}
          {dirty ? <span className="me-dirty"> unsaved changes</span> : ""}
        </span>
        <span className="me-muted">
          {edits.length} edits, {editedCells} cells · {areas.length - zoneCount} rooms, {zoneCount}{" "}
          no-go zones
          {raw ? ` · ${raw.width}x${raw.height} @ ${Math.round(raw.resolution * 100)} cm` : ""}
        </span>
        {hover && hoverRaw != undefined && raw && out && (
          <span className="me-muted me-mono">
            ({hover.x.toFixed(2)}, {hover.y.toFixed(2)}) m · cell {hover.i},{hover.j} · raw{" "}
            {fmt(raw.data[hoverRaw])} → {fmt(out[hoverRaw])}
          </span>
        )}
      </div>

      {ask &&
        createPortal(
          <div className="me-modal-bg">
            <div className="me-modal" role="dialog" aria-modal="true">
              <h3>{ask.title}</h3>
              <p>{ask.body}</p>
              <div className="me-modal-btns">
                <button
                  className="me-btn"
                  onClick={() => {
                    setAsk(undefined);
                  }}
                >
                  Cancel
                </button>
                <button
                  className="me-btn danger"
                  autoFocus
                  onClick={() => {
                    const run = ask.run;
                    setAsk(undefined);
                    run();
                  }}
                >
                  {ask.confirm}
                </button>
              </div>
            </div>
          </div>,
          overlay,
        )}
      {createPortal(
        <div className="me-toasts">
          {toasts.map((t) => (
            <div key={t.id} className={`me-toast${t.bad ? " bad" : ""}`}>
              {t.text}
            </div>
          ))}
        </div>,
        overlay,
      )}
    </div>
  );
}

function Legend({ view, painted }: { view: View; painted: boolean }): ReactElement {
  const items: [string, RGB][] =
    view === "diff"
      ? [
          ["removed", COL.removed!],
          ["added wall", COL.added!],
          ["soft", COL.soft!],
          ["unknown → free", COL.cleared!],
        ]
      : view === "raw"
        ? [
            ["wall", COL.wall!],
            ["free", COL.free!],
            ["unknown", COL.unknown!],
            ["speck (filtered)", COL.removed!],
          ]
        : [
            ["wall", COL.wall!],
            ["soft", COL.soft!],
            ["free", COL.free!],
            ["unknown", COL.unknown!],
            ...(painted
              ? ([
                  ["painted free", COL.freeEdit!],
                  ["painted wall", COL.wallEdit!],
                ] as [string, RGB][])
              : []),
          ];
  return (
    <div className="me-legend">
      {items.map(([label, c]) => (
        <span key={label}>
          <i style={{ background: `rgb(${c[0]},${c[1]},${c[2]})` }} />
          {label}
        </span>
      ))}
    </div>
  );
}
