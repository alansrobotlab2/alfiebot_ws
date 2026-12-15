// REST + SSE client, types and helpers for the gesture editor panel.
//
// The backend is the gesture_editor node in alfie_gestures
// (alfie_gestures/editor/editor_node.py, http_server.py). It plans and checks
// every edit with the same code the gesture node plays clips with, so what the
// panel previews is what the robot does. Safety lives on the node: control
// ownership, the operator deadman, refusing plans that collide.

import { useEffect, useState } from "react";

// --- clips ---------------------------------------------------------------------

export type Key = { t: number; q: number[]; ease: string };
export type ClipTrack = { relative: boolean; keys: Key[] };

export type Clip = {
  name: string;
  description: string;
  tags: string[];
  spoken: boolean;
  /** Where the arms finish: "start" (their posture before), or a posture name. */
  end: string;
  while_driving: boolean;
  /** Seconds to reach the first key; null: at the default lead speed. */
  lead: number | null;
  /** Seconds back to rest after the last key; null: default. */
  return: number | null;
  tracks: Record<string, ClipTrack>;
};

export type ClipSummary = {
  name: string;
  description?: string;
  tags?: string[];
  spoken?: boolean;
  length?: number;
  tracks?: string[];
  /** Set when the file does not load. */
  error?: string;
};

// --- /api/meta -------------------------------------------------------------------

export type Visual = {
  mesh: string;
  scale: [number, number, number];
  xyz: [number, number, number];
  rpy: [number, number, number];
  material: string;
  color: number[];
};

export type UrdfJoint = {
  name: string;
  type: string;
  parent: string;
  child: string;
  xyz: [number, number, number];
  rpy: [number, number, number];
  axis: [number, number, number];
};

export type Tree = {
  root: string;
  links: Record<string, Visual[]>;
  joints: UrdfJoint[];
  /** track -> URDF joint names, in the track's value order. */
  urdf_names: Record<string, string[]>;
  /** track -> [lower, upper] per value. */
  limits: Record<string, [number[], number[]]>;
};

export type Meta = {
  tree: Tree;
  tracks: string[];
  joints: Record<string, string[]>;
  max_speed: Record<string, number | null>;
  /** posture -> arm -> joint values. */
  postures: Record<string, Record<string, number[]>>;
  min_back: Record<string, number>;
  eases: string[];
  ends: string[];
  relative_default: Record<string, boolean>;
  clips_dir: string;
  writable: boolean;
};

// --- /api/plan -------------------------------------------------------------------

export type Issue = {
  kind: string; // limit | speed | body | arms | floor
  track?: string;
  t0: number;
  t1: number;
  what: string;
};

export type Plan = {
  ok: true;
  name: string;
  dt: number;
  t: number[];
  tracks: Record<string, number[][]>;
  start_pose: Record<string, number[]>;
  /** Plan clock: the clip's t = 0 is at `lead`. */
  lead: number;
  clip_end: number;
  duration: number;
  key_times: Record<string, number[]>;
  end_postures: Record<string, string>;
  issues: Issue[];
  ms: number;
};

/** Collisions and floor contact: the robot refuses these. */
export const BLOCKING = ["body", "arms", "floor"];

// --- /api/stream -----------------------------------------------------------------

export type Snapshot = {
  live: Record<string, number[]> | null;
  torqued: Record<string, boolean>;
  postures: Record<string, string | null>;
  estop: boolean;
  control: boolean;
  /** track -> what the editor is playing or holding there. */
  lanes: Record<string, string>;
  /** track -> higher mux sources publishing there. */
  busy: Record<string, string[]>;
  message: string | null;
};

// --- REST ------------------------------------------------------------------------

export type Result = { ok: boolean; error?: string; message?: string };
export type ClipResult = Result & { clip?: Clip };
export type PlanResult = Plan | { ok: false; error: string };

export type Api = {
  base: string;
  meta: () => Promise<Meta>;
  clips: () => Promise<ClipSummary[]>;
  clip: (name: string) => Promise<ClipResult>;
  plan: (body: { clip: Clip; start: string }) => Promise<PlanResult>;
  save: (clip: Clip, oldName: string | undefined) => Promise<ClipResult>;
  remove: (name: string) => Promise<Result>;
  heartbeat: () => Promise<Result>;
  robot: (action: string, extra?: Record<string, unknown>) => Promise<Result>;
  meshUrl: (file: string) => string;
};

/** A client for the gesture_editor node at `base` (e.g. http://alfiebot.local:7890). */
export function makeApi(base: string): Api {
  const root = base.replace(/\/+$/, "");

  async function get<T>(path: string): Promise<T> {
    const res = await fetch(root + path, { cache: "no-store" });
    if (!res.ok && res.status !== 404) {
      throw new Error(`${res.status} ${res.statusText}`);
    }
    return (await res.json()) as T;
  }

  async function post<T extends Result>(path: string, body: unknown): Promise<T> {
    try {
      const res = await fetch(root + path, {
        method: "POST",
        headers: { "Content-Type": "application/json" },
        body: JSON.stringify(body ?? {}),
      });
      return (await res.json()) as T;
    } catch (err) {
      return { ok: false, error: String(err) } as T;
    }
  }

  return {
    base: root,
    meta: async () => await get<Meta>("/api/meta"),
    clips: async () => await get<ClipSummary[]>("/api/clips"),
    clip: async (name) => await get<ClipResult>(`/api/clips/${encodeURIComponent(name)}`),
    plan: async (body) => await post<PlanResult>("/api/plan", body),
    save: async (clip, oldName) => await post<ClipResult>("/api/save", { clip, old_name: oldName }),
    remove: async (name) => await post<Result>("/api/delete", { name }),
    heartbeat: async () => await post<Result>("/api/heartbeat", {}),
    robot: async (action, extra) => await post<Result>("/api/robot", { action, ...extra }),
    meshUrl: (file) => `${root}/meshes/${encodeURIComponent(file)}`,
  };
}

// --- live state ------------------------------------------------------------------

/** The node's SSE state stream. EventSource reconnects on its own. */
export function useSnapshot(api: Api): { snapshot: Snapshot | undefined; connected: boolean } {
  const [snapshot, setSnapshot] = useState<Snapshot | undefined>();
  const [connected, setConnected] = useState(false);

  useEffect(() => {
    setSnapshot(undefined);
    setConnected(false);
    const source = new EventSource(`${api.base}/api/stream`);
    source.onopen = () => {
      setConnected(true);
    };
    source.onerror = () => {
      setConnected(false);
    };
    source.onmessage = (event: MessageEvent<string>) => {
      setConnected(true);
      try {
        setSnapshot(JSON.parse(event.data) as Snapshot);
      } catch {
        // a truncated frame is not worth tearing the stream down for
      }
    };
    return () => {
      source.close();
    };
  }, [api]);

  return { snapshot, connected };
}

/** Operator deadman: while in control the panel keeps heartbeating, or the node releases. */
export function useHeartbeat(api: Api, active: boolean, periodMs: number): void {
  useEffect(() => {
    if (!active) {
      return undefined;
    }
    void api.heartbeat();
    const id = setInterval(() => void api.heartbeat(), periodMs);
    return () => {
      clearInterval(id);
    };
  }, [api, active, periodMs]);
}

// --- units -----------------------------------------------------------------------
// Angles are radians in clips, degrees on screen; the back is metres in clips,
// centimetres on screen; the eyes are raw PWM duty.

export type Unit = {
  name: string;
  toUi: (v: number) => number;
  fromUi: (v: number) => number;
  digits: number;
  step: number;
};

export function unitOf(track: string): Unit {
  if (track === "back") {
    return { name: "cm", toUi: (v) => v * 100, fromUi: (v) => v / 100, digits: 1, step: 0.1 };
  }
  if (track === "eyes") {
    return { name: "pwm", toUi: (v) => v, fromUi: (v) => v, digits: 0, step: 1 };
  }
  return {
    name: "°",
    toUi: (v) => (v * 180) / Math.PI,
    fromUi: (v) => (v * Math.PI) / 180,
    digits: 1,
    step: 0.5,
  };
}

export const TRACK_LABEL: Record<string, string> = {
  left_arm: "Left arm",
  right_arm: "Right arm",
  head: "Head",
  back: "Back",
  eyes: "Eyes",
};

export const TRACK_COLOR: Record<string, string> = {
  left_arm: "#4da3ff",
  right_arm: "#ff8a4d",
  head: "#3ddc97",
  back: "#c08bff",
  eyes: "#e0b400",
};

export const JOINT_COLORS = ["#4da3ff", "#ff8a4d", "#3ddc97", "#c08bff", "#e0b400", "#ff5c8a"];

export const clamp = (v: number, lo: number, hi: number): number => Math.max(lo, Math.min(hi, v));
export const round = (v: number, digits = 4): number => Math.round(v * 10 ** digits) / 10 ** digits;

/** Linear sample of a plan track at plan time t (s). */
export function sampleTrack(
  plan: Plan | undefined,
  track: string,
  t: number,
): number[] | undefined {
  const v = plan?.tracks[track];
  if (!plan || !v || v.length === 0) {
    return undefined;
  }
  const f = clamp(t / plan.dt, 0, v.length - 1);
  const i = Math.floor(f);
  const a = f - i;
  const lo = v[i] ?? [];
  const hi = v[Math.min(i + 1, v.length - 1)] ?? lo;
  return lo.map((x, k) => x * (1 - a) + (hi[k] ?? x) * a);
}

/** The pose at plan time t: the plan's tracks, the rest from the start pose. */
export function poseAt(plan: Plan | undefined, t: number): Record<string, number[]> | undefined {
  if (!plan) {
    return undefined;
  }
  const pose: Record<string, number[]> = {};
  for (const [track, start] of Object.entries(plan.start_pose)) {
    pose[track] = sampleTrack(plan, track, t) ?? start;
  }
  return pose;
}
