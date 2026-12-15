// Gesture editor: author Alfie's gesture clips.
//
// The clip being edited lives here; every change goes to /api/plan, which
// plans and checks it with the same code the gesture node runs, and the answer
// (sampled joint values, key times on the plan clock, problems) drives the 3D
// preview, the timeline and the curves.

import {
  KeyboardEvent,
  ReactElement,
  useCallback,
  useEffect,
  useMemo,
  useRef,
  useState,
} from "react";
import { createPortal } from "react-dom";

import { Selection, Timeline, Curves } from "./Timeline";
import { Viewport, issueLinks } from "./Viewport";
import {
  Api,
  BLOCKING,
  Clip,
  ClipSummary,
  Meta,
  Plan,
  poseAt,
  round,
  sampleTrack,
  useHeartbeat,
  useSnapshot,
} from "./api";
import { ClipPanel, Confirm, ConfirmProps, KeyPanel, RobotPanel } from "./panels";

const HEARTBEAT_MS = 400;
const PLAN_DEBOUNCE_MS = 180;
const META_RETRY_MS = 3000;
const TOAST_MS = 4500;

const EMPTY_CLIP: Clip = {
  name: "new_gesture",
  description: "",
  tags: [],
  spoken: false,
  end: "start",
  while_driving: false,
  lead: null,
  return: null,
  tracks: {},
};

const clone = <T,>(x: T): T => JSON.parse(JSON.stringify(x)) as T;
const ARMS = ["left_arm", "right_arm"];
const ARM_MIRROR = [-1, 1, 1, 1, -1, 1];
const HEAD_MIRROR = [-1, 1, -1];
const otherArm = (t: string) => (t === "left_arm" ? "right_arm" : "left_arm");
const label = (t: string) => t.replace("_", " ");

function mirrorValues(track: string, q: readonly number[]): number[] {
  if (ARMS.includes(track)) {
    return q.map((v, i) => v * (ARM_MIRROR[i] ?? 1));
  }
  if (track === "head") {
    return q.map((v, i) => v * (HEAD_MIRROR[i] ?? 1));
  }
  if (track === "eyes") {
    return [q[1] ?? 0, q[0] ?? 0];
  }
  return [...q];
}

/** Sort a track's keys by time; returns where the key at `keep` ended up. */
function sortKeys(tr: Clip["tracks"][string], keep = -1): number {
  const tagged = tr.keys.map((k, i) => ({ k, i }));
  tagged.sort((a, b) => a.k.t - b.k.t);
  tr.keys = tagged.map((x) => x.k);
  return tagged.findIndex((x) => x.i === keep);
}

type Undo = { past: string[]; future: string[]; lastTag?: string; lastAt: number };
const freshUndo = (): Undo => ({ past: [], future: [], lastAt: 0 });

export function GestureEditor({
  api,
  serverUrl,
  overlay,
  dark,
}: {
  api: Api;
  serverUrl: string;
  /** Element above the scrolling panel body; dialogs and toasts render there. */
  overlay: HTMLElement;
  dark: boolean;
}): ReactElement {
  const [meta, setMeta] = useState<Meta | undefined>();
  const [metaError, setMetaError] = useState<string | undefined>();
  const [list, setList] = useState<ClipSummary[]>([]);
  const [clip, setClipState] = useState<Clip>(() => clone(EMPTY_CLIP));
  const clipRef = useRef(clip);
  const [saved, setSaved] = useState<string | undefined>(); // the clip as on disk (JSON)
  const [oldName, setOldName] = useState<string | undefined>();
  const [sel, setSel] = useState<Selection | undefined>();
  const [plan, setPlan] = useState<Plan | undefined>();
  const [planError, setPlanError] = useState<string | undefined>();
  const [playhead, setPlayhead] = useState(0);
  const [playing, setPlaying] = useState(false);
  const [loop, setLoop] = useState(true);
  const [previewStart, setPreviewStart] = useState("folded");
  const [showLive, setShowLive] = useState(true);
  const [toast, setToast] = useState<{ msg: string; id: number } | undefined>();
  const [confirm, setConfirm] = useState<
    (ConfirmProps & { resolve: (yes: boolean) => void }) | undefined
  >();
  const undo = useRef<Undo>(freshUndo());
  const clipboard = useRef<{ track: string; q: number[] } | undefined>();

  const { snapshot: snap, connected } = useSnapshot(api);
  useHeartbeat(api, snap?.control === true, HEARTBEAT_MS);

  const say = useCallback((msg: string) => {
    setToast({ msg, id: Date.now() });
  }, []);
  useEffect(() => {
    if (!toast) {
      return undefined;
    }
    const id = setTimeout(() => {
      setToast(undefined);
    }, TOAST_MS);
    return () => {
      clearTimeout(id);
    };
  }, [toast]);

  const ask = useCallback(
    async (props: ConfirmProps) =>
      await new Promise<boolean>((resolve) => {
        setConfirm({ ...props, resolve });
      }),
    [],
  );

  // --- loading --------------------------------------------------------------------

  const refreshList = useCallback(async () => {
    try {
      setList(await api.clips());
    } catch (err) {
      say(`Cannot list clips: ${String(err)}`);
    }
  }, [api, say]);

  useEffect(() => {
    let cancelled = false;
    let timer: ReturnType<typeof setTimeout> | undefined;
    const load = async () => {
      try {
        const m = await api.meta();
        if (!cancelled) {
          setMeta(m);
          setMetaError(undefined);
          void refreshList();
        }
      } catch (err) {
        if (!cancelled) {
          setMetaError(String(err));
          timer = setTimeout(() => void load(), META_RETRY_MS);
        }
      }
    };
    void load();
    return () => {
      cancelled = true;
      if (timer != undefined) {
        clearTimeout(timer);
      }
    };
  }, [api, refreshList]);

  // --- editing with undo ----------------------------------------------------------
  // The clip is kept in a ref as well, so an edit computes from the latest
  // value and can return a result (a key's new index) synchronously.

  const setClip = useCallback((next: Clip) => {
    clipRef.current = next;
    setClipState(next);
  }, []);

  const edit = useCallback(
    <R,>(fn: (c: Clip) => R, tag?: string): R => {
      const prev = clipRef.current;
      const next = clone(prev);
      const result = fn(next);
      const u = undo.current;
      const now = Date.now();
      if (!(tag != undefined && u.lastTag === tag && now - u.lastAt < 800)) {
        u.past.push(JSON.stringify(prev));
        if (u.past.length > 200) {
          u.past.shift();
        }
      }
      u.future = [];
      u.lastTag = tag;
      u.lastAt = now;
      setClip(next);
      return result;
    },
    [setClip],
  );

  const doUndo = () => {
    const u = undo.current;
    const prev = u.past.pop();
    if (prev == undefined) {
      return;
    }
    u.future.push(JSON.stringify(clipRef.current));
    u.lastTag = undefined;
    setClip(JSON.parse(prev) as Clip);
  };
  const doRedo = () => {
    const u = undo.current;
    const next = u.future.pop();
    if (next == undefined) {
      return;
    }
    u.past.push(JSON.stringify(clipRef.current));
    u.lastTag = undefined;
    setClip(JSON.parse(next) as Clip);
  };

  // --- planning (debounced; a late answer for an older clip is dropped) -----------

  const planSeq = useRef(0);
  useEffect(() => {
    const seq = ++planSeq.current;
    const id = setTimeout(() => {
      void api.plan({ clip, start: previewStart }).then((res) => {
        if (seq !== planSeq.current) {
          return;
        }
        if (res.ok) {
          setPlan(res);
          setPlanError(undefined);
        } else {
          setPlanError(res.error);
        }
      });
    }, PLAN_DEBOUNCE_MS);
    return () => {
      clearTimeout(id);
    };
  }, [api, clip, previewStart]);

  // --- preview playback -----------------------------------------------------------

  useEffect(() => {
    if (!playing || !plan) {
      return undefined;
    }
    let raf = 0;
    let last = performance.now();
    const step = (now: number) => {
      const dt = (now - last) / 1000;
      last = now;
      setPlayhead((t) => {
        const n = t + dt;
        if (n <= plan.duration) {
          return n;
        }
        if (loop) {
          return 0;
        }
        setPlaying(false);
        return plan.duration;
      });
      raf = requestAnimationFrame(step);
    };
    raf = requestAnimationFrame(step);
    return () => {
      cancelAnimationFrame(raf);
    };
  }, [playing, plan, loop]);

  // --- clip library ---------------------------------------------------------------

  const dirty =
    saved == undefined ? Object.keys(clip.tracks).length > 0 : JSON.stringify(clip) !== saved;

  const discardOk = async () =>
    !dirty ||
    (await ask({
      title: "Discard unsaved changes?",
      body: `${clip.name} has changes that are not saved.`,
      confirm: "Discard",
      danger: true,
    }));

  const loaded = (c: Clip) => {
    const full = { ...clone(EMPTY_CLIP), ...c };
    setClip(full);
    setSaved(JSON.stringify(full));
    setOldName(full.name);
    return full;
  };

  const open = async (name: string) => {
    if (!(await discardOk())) {
      return;
    }
    const res = await api.clip(name);
    if (!res.ok || !res.clip) {
      say(res.error ?? `Cannot open ${name}`);
      return;
    }
    loaded(res.clip);
    setSel(undefined);
    setPlayhead(0);
    setPlaying(false);
    undo.current = freshUndo();
  };

  const newClip = async (from?: Clip) => {
    // A duplicate carries the edits into the copy, so only New can lose them.
    if (!from && !(await discardOk())) {
      return;
    }
    setClip(from ? { ...clone(from), name: `${from.name}_copy` } : clone(EMPTY_CLIP));
    setSaved(undefined);
    setOldName(undefined);
    setSel(undefined);
    setPlayhead(0);
  };

  const save = async () => {
    const c = clipRef.current;
    if (
      oldName !== c.name &&
      list.some((x) => x.name === c.name) &&
      !(await ask({
        title: `Overwrite ${c.name}?`,
        body: "A clip with this name is already in the library.",
        confirm: "Overwrite",
        danger: true,
      }))
    ) {
      return;
    }
    const res = await api.save(c, oldName);
    if (!res.ok || !res.clip) {
      say(`Not saved: ${res.error ?? "no answer"}`);
      return;
    }
    const full = loaded(res.clip);
    say(`Saved ${full.name}: the gesture node plays the new version from now on`);
    void refreshList();
  };

  const remove = async () => {
    if (
      oldName == undefined ||
      !(await ask({
        title: `Delete ${oldName}?`,
        body: "The clip file is removed from the library on the robot.",
        confirm: "Delete",
        danger: true,
      }))
    ) {
      return;
    }
    const res = await api.remove(oldName);
    if (!res.ok) {
      say(res.error ?? "Not deleted");
      return;
    }
    say(`Deleted ${oldName}`);
    setSaved(undefined);
    setOldName(undefined);
    void refreshList();
  };

  // --- key operations -------------------------------------------------------------

  const startOf = (track: string) => plan?.start_pose[track];

  const defaultQ = (track: string): number[] => {
    if (ARMS.includes(track)) {
      return [...(meta?.postures.folded?.[track] ?? [0, 0, 0, 0, 0, 0])];
    }
    if (track === "eyes") {
      return [1, 1];
    }
    return new Array<number>(meta?.joints[track]?.length ?? 1).fill(0);
  };

  /** The value a new key at plan time tp gets: the plan's, in the track's terms. */
  const valueAt = (track: string, tp: number): number[] => {
    const tr = clipRef.current.tracks[track];
    const abs = sampleTrack(plan, track, tp);
    if (!abs) {
      return defaultQ(track);
    }
    if (tr?.relative === true) {
      const s = startOf(track);
      return abs.map((v, i) => round(v - (s?.[i] ?? 0), 4));
    }
    return abs.map((v) => round(v, 4));
  };

  const addKey = (track: string, tp: number) => {
    const t = Math.max(0, Math.round((tp - (plan?.lead ?? 0)) / 0.05) * 0.05);
    const keys = clipRef.current.tracks[track]?.keys ?? [];
    const there = keys.findIndex((k) => Math.abs(k.t - t) < 0.02);
    if (there >= 0) {
      setSel({ track, index: there }); // one key per time
      return;
    }
    const q = valueAt(track, tp);
    const index = edit((c) => {
      const tr = (c.tracks[track] ??= {
        relative: meta?.relative_default[track] ?? false,
        keys: [],
      });
      tr.keys.push({ t: round(t, 3), q, ease: "smooth" });
      return sortKeys(tr, tr.keys.length - 1);
    });
    setSel({ track, index });
  };

  const addTrack = (track: string) => {
    edit((c) => {
      c.tracks[track] = {
        relative: meta?.relative_default[track] ?? false,
        keys: [{ t: 0, q: defaultQ(track), ease: "smooth" }],
      };
    });
    setSel({ track, index: 0 });
  };

  const removeTrack = async (track: string) => {
    if (
      !(await ask({
        title: `Remove the ${label(track)} track?`,
        body: "Its keys go with it (Ctrl+Z brings them back).",
        confirm: "Remove",
        danger: true,
      }))
    ) {
      return;
    }
    edit((c) => {
      delete c.tracks[track];
    });
    if (sel?.track === track) {
      setSel(undefined);
    }
  };

  const moveKey = (track: string, index: number, t: number): number => {
    const keys = clipRef.current.tracks[track]?.keys ?? [];
    if (keys[index]?.t === t || keys.some((k, i) => i !== index && Math.abs(k.t - t) < 0.02)) {
      return index; // unchanged, or another key is there
    }
    return edit((c) => {
      const tr = c.tracks[track];
      const key = tr?.keys[index];
      if (!tr || !key) {
        return index;
      }
      key.t = round(t, 3);
      return sortKeys(tr, index);
    }, `move-${track}`);
  };

  const setKey = (
    track: string,
    index: number,
    patch: { t?: number; q?: number[]; ease?: string },
  ) => {
    if (patch.t != undefined) {
      const t = patch.t;
      const keys = clipRef.current.tracks[track]?.keys ?? [];
      if (keys.some((k, i) => i !== index && Math.abs(k.t - t) < 0.02)) {
        say(`There is already a key at ${t.toFixed(2)} s`);
        return;
      }
    }
    const idx = edit(
      (c) => {
        const tr = c.tracks[track];
        const key = tr?.keys[index];
        if (!tr || !key) {
          return index;
        }
        Object.assign(key, patch);
        return patch.t != undefined ? sortKeys(tr, index) : index;
      },
      `key-${track}-${index}-${Object.keys(patch).join()}`,
    );
    if (idx !== index) {
      setSel({ track, index: idx });
    }
  };

  const deleteKey = (track: string, index: number) => {
    edit((c) => {
      const tr = c.tracks[track];
      if (!tr) {
        return;
      }
      tr.keys.splice(index, 1);
      if (tr.keys.length === 0) {
        delete c.tracks[track];
      }
    });
    setSel(undefined);
  };

  const copyOther = (track: string, index: number) => {
    const key = clipRef.current.tracks[track]?.keys[index];
    if (!key) {
      return;
    }
    const dest = otherArm(track);
    edit((c) => {
      const tr = (c.tracks[dest] ??= { relative: false, keys: [] });
      const q = mirrorValues(track, key.q).map((v) => round(v, 4));
      const at = tr.keys.findIndex((k) => Math.abs(k.t - key.t) < 1e-3);
      const existing = tr.keys[at];
      if (existing) {
        existing.q = q;
      } else {
        tr.keys.push({ t: key.t, q, ease: key.ease });
        sortKeys(tr);
      }
    });
    say(`Mirrored onto the ${label(dest)} at ${key.t.toFixed(2)} s`);
  };

  const fromRobot = (track: string, index: number) => {
    const live = snap?.live?.[track];
    const tr = clipRef.current.tracks[track];
    if (!live || !tr) {
      return;
    }
    const s = startOf(track);
    const q = tr.relative
      ? live.map((v, i) => round(v - (s?.[i] ?? 0), 4))
      : live.map((v) => round(v, 4));
    setKey(track, index, { q });
  };

  const toPosture = (track: string, index: number, name: string) => {
    const q = meta?.postures[name]?.[track];
    if (q) {
      setKey(track, index, { q: [...q] });
    }
  };

  const setRelative = (track: string, relative: boolean) => {
    edit((c) => {
      const tr = c.tracks[track];
      if (!tr) {
        return;
      }
      const s = startOf(track) ?? [];
      for (const k of tr.keys) {
        k.q = k.q.map((v, i) => round(relative ? v - (s[i] ?? 0) : v + (s[i] ?? 0), 4));
      }
      tr.relative = relative;
    });
  };

  const mirrorClip = () => {
    edit((c) => {
      const out: Clip["tracks"] = {};
      for (const [track, tr] of Object.entries(c.tracks)) {
        const dest = ARMS.includes(track) ? otherArm(track) : track;
        out[dest] = { ...tr, keys: tr.keys.map((k) => ({ ...k, q: mirrorValues(track, k.q) })) };
      }
      c.tracks = out;
    });
  };

  // --- robot ----------------------------------------------------------------------

  const robot = async (action: string, arg?: string) => {
    let res;
    if (action === "play") {
      res = await api.robot("play", { clip: clipRef.current });
    } else if (action === "limp" && arg != undefined) {
      if (
        !(await ask({
          title: `Torque the ${label(arg)} off?`,
          body: "It drops at once if nothing holds it: support it first.",
          confirm: "Limp",
          danger: true,
        }))
      ) {
        return;
      }
      res = await api.robot("limp", { track: arg });
    } else if (action === "pose_playhead") {
      const pose = poseAt(plan, playhead);
      const sub: Record<string, number[]> = {};
      for (const t of Object.keys(clipRef.current.tracks)) {
        const q = pose?.[t];
        if (q) {
          sub[t] = q;
        }
      }
      res = await api.robot("pose", { pose: sub });
    } else {
      res = await api.robot(action);
    }
    if (!res.ok) {
      say(res.error ?? `${action} failed`);
    }
  };

  const poseKey = async (track: string, index: number) => {
    const tp = plan?.key_times[track]?.[index];
    const v = tp != undefined ? sampleTrack(plan, track, tp) : undefined;
    if (tp == undefined || !v) {
      return;
    }
    setPlaying(false);
    setPlayhead(tp);
    const res = await api.robot("pose", { pose: { [track]: v } });
    if (!res.ok) {
      say(res.error ?? "pose failed");
    }
  };

  // --- keyboard -------------------------------------------------------------------
  // Keys only count while focus is inside this panel. Handled keys stop here so
  // Foxglove's own shortcuts (Space plays the data source) don't fire as well.

  const onKeyDown = (e: KeyboardEvent<HTMLDivElement>) => {
    if (confirm) {
      return;
    }
    const tag = (e.target as HTMLElement).tagName;
    if (tag === "INPUT" || tag === "SELECT" || tag === "TEXTAREA") {
      return;
    }
    const mod = e.ctrlKey || e.metaKey;
    const k = e.key.toLowerCase();
    const selKey = sel ? clipRef.current.tracks[sel.track]?.keys[sel.index] : undefined;
    let handled = true;
    if (k === " " && !mod) {
      setPlaying((p) => !p);
    } else if ((k === "delete" || k === "backspace") && sel && !mod) {
      deleteKey(sel.track, sel.index);
    } else if (mod && k === "s") {
      void save();
    } else if (mod && k === "z" && !e.shiftKey) {
      doUndo();
    } else if (mod && (k === "y" || (k === "z" && e.shiftKey))) {
      doRedo();
    } else if (mod && k === "c" && sel && selKey) {
      clipboard.current = { track: sel.track, q: [...selKey.q] };
      say("Key values copied");
    } else if (mod && k === "v" && sel && selKey && clipboard.current) {
      if (clipboard.current.q.length === selKey.q.length) {
        setKey(sel.track, sel.index, { q: [...clipboard.current.q] });
      }
    } else if (k === "arrowright" && !mod) {
      setPlayhead((t) => Math.min(plan?.duration ?? 0, t + 0.05));
    } else if (k === "arrowleft" && !mod) {
      setPlayhead((t) => Math.max(0, t - 0.05));
    } else if (k === "home") {
      setPlayhead(0);
    } else {
      handled = false;
    }
    if (handled) {
      e.preventDefault();
      e.stopPropagation();
    }
  };

  // --- render ---------------------------------------------------------------------

  const pose = useMemo(() => poseAt(plan, playhead), [plan, playhead]);
  const highlight = useMemo(
    () => (meta && plan ? issueLinks(plan.issues, playhead, meta.tree) : new Set<string>()),
    [plan, playhead, meta],
  );
  const meshUrl = useCallback((file: string) => api.meshUrl(file), [api]);

  if (!meta) {
    return (
      <div className="boot">
        {metaError != undefined ? (
          <div className="boot-error">
            <p>
              Cannot reach the gesture editor at <code>{serverUrl}</code>
            </p>
            <p className="hint mono">{metaError}</p>
            <p className="hint">
              Is the <code>gesture_editor</code> service running (Alfie Services panel, or{" "}
              <code>alfie start gesture_editor</code>), and the URL right in the panel settings?
              Retrying…
            </p>
          </div>
        ) : (
          "Loading the gesture editor…"
        )}
      </div>
    );
  }

  const issues = plan?.issues ?? [];
  const blocking = issues.some((i) => BLOCKING.includes(i.kind));
  const live = snap?.live ?? undefined;

  return (
    <div className="app" tabIndex={-1} onKeyDown={onKeyDown}>
      <header className="top">
        <h2>Gesture Editor</h2>
        <select
          value={oldName ?? ""}
          onChange={(e) => {
            if (e.target.value) {
              void open(e.target.value);
            }
          }}
        >
          <option value="">{oldName != undefined ? "" : "Open a clip…"}</option>
          {list.map((c) => (
            <option key={c.name} value={c.name}>
              {c.name}
              {c.error != undefined ? " (broken)" : ""}
            </option>
          ))}
        </select>
        <button type="button" className="btn" onClick={() => void newClip()}>
          New
        </button>
        <button type="button" className="btn" onClick={() => void newClip(clipRef.current)}>
          Duplicate
        </button>
        <button
          type="button"
          className="btn"
          disabled={oldName == undefined}
          onClick={() => void remove()}
        >
          Delete
        </button>
        <span className="spacer" />
        <span className="hint mono" title="The clip library on the robot">
          {meta.clips_dir}
        </span>
      </header>
      <main className="body">
        <div className="left">
          <Viewport
            tree={meta.tree}
            meshUrl={meshUrl}
            pose={pose}
            live={live}
            showLive={showLive}
            highlight={highlight}
            dark={dark}
          />
          <div className="view-bar">
            <button
              type="button"
              className="btn primary"
              onClick={() => {
                setPlaying((p) => !p);
              }}
            >
              {playing ? "Pause" : "Play"}
            </button>
            <button
              type="button"
              className="btn"
              title="To the start"
              onClick={() => {
                setPlayhead(0);
              }}
            >
              ⏮
            </button>
            <label>
              <input
                type="checkbox"
                checked={loop}
                onChange={(e) => {
                  setLoop(e.target.checked);
                }}
              />{" "}
              loop
            </label>
            <label>
              start{" "}
              <select
                value={previewStart}
                onChange={(e) => {
                  setPreviewStart(e.target.value);
                }}
              >
                {Object.keys(meta.postures).map((p) => (
                  <option key={p} value={p}>
                    {p}
                  </option>
                ))}
                <option value="live" disabled={!live}>
                  live robot
                </option>
              </select>
            </label>
            <label title="Faint overlay of the real robot">
              <input
                type="checkbox"
                checked={showLive}
                onChange={(e) => {
                  setShowLive(e.target.checked);
                }}
              />{" "}
              live overlay
            </label>
            <span className="time mono">
              {playhead.toFixed(2)} / {plan ? plan.duration.toFixed(2) : "–"} s
            </span>
          </div>
          <Timeline
            meta={meta}
            clip={clip}
            plan={plan}
            playhead={playhead}
            setPlayhead={(t) => {
              setPlaying(false);
              setPlayhead(t);
            }}
            sel={sel}
            setSel={setSel}
            onMoveKey={moveKey}
            onAddKey={addKey}
            onAddTrack={addTrack}
            onRemoveTrack={(t) => void removeTrack(t)}
          />
          <Curves meta={meta} plan={plan} clip={clip} sel={sel} playhead={playhead} />
          <div className="issues">
            {planError != undefined && <div className="issue-row bad">{planError}</div>}
            {planError == undefined && issues.length === 0 && (
              <div className="issue-row ok">
                No problems: within limits, no collisions
                {plan ? ` (checked in ${plan.ms} ms)` : ""}.
              </div>
            )}
            {issues.map((i, k) => (
              <div
                key={k}
                className={`issue-row ${i.kind}`}
                onClick={() => {
                  setPlaying(false);
                  setPlayhead(i.t0);
                }}
              >
                <b>
                  {i.t0.toFixed(2)}–{i.t1.toFixed(2)} s
                </b>{" "}
                {i.what}
                {BLOCKING.includes(i.kind) ? " (refused on the robot)" : ""}
              </div>
            ))}
          </div>
        </div>
        <aside className="right">
          <ClipPanel
            clip={clip}
            ends={meta.ends}
            dirty={dirty}
            writable={meta.writable}
            oldName={oldName}
            setField={(key, value) => {
              edit((c) => {
                c[key] = value;
              }, `field-${key}`);
            }}
            onSave={() => void save()}
            onRevert={() => {
              if (saved != undefined) {
                edit((c) => {
                  Object.assign(c, JSON.parse(saved) as Clip);
                });
              }
            }}
            onMirrorClip={mirrorClip}
          />
          <KeyPanel
            meta={meta}
            clip={clip}
            sel={sel}
            plan={plan}
            live={live != undefined}
            control={snap?.control === true}
            onKey={setKey}
            onDelete={deleteKey}
            onCopyOther={copyOther}
            onFromRobot={fromRobot}
            onPosture={toPosture}
            onRelative={setRelative}
            onPoseRobot={(t, i) => void poseKey(t, i)}
          />
          <RobotPanel
            snap={snap}
            connected={connected}
            previewStart={previewStart}
            blocking={blocking}
            onAction={(a, arg) => void robot(a, arg)}
          />
        </aside>
      </main>
      {toast &&
        createPortal(
          <div className="toast" key={toast.id}>
            {toast.msg}
          </div>,
          overlay,
        )}
      {confirm &&
        createPortal(
          <Confirm
            title={confirm.title}
            body={confirm.body}
            confirm={confirm.confirm}
            danger={confirm.danger}
            onAnswer={(yes) => {
              confirm.resolve(yes);
              setConfirm(undefined);
            }}
          />,
          overlay,
        )}
    </div>
  );
}
