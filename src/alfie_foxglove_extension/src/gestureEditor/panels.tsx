// Side panels: the clip's properties, the selected key's values, the robot;
// and the confirm dialog.

import { ReactElement, ReactNode, useEffect, useRef, useState } from "react";

import { Selection } from "./Timeline";
import { Clip, Meta, Plan, Snapshot, TRACK_COLOR, TRACK_LABEL, clamp, round, unitOf } from "./api";

const show = (value: number | null | undefined, digits: number) =>
  value == undefined ? "" : value.toFixed(digits);

/** A number field that commits on Enter or blur; empty commits null. */
function Num({
  value,
  onChange,
  digits = 2,
  min,
  max,
  placeholder,
  width = 70,
}: {
  value: number | null | undefined;
  onChange: (v: number | null) => void;
  digits?: number;
  min?: number;
  max?: number;
  placeholder?: string;
  width?: number;
}): ReactElement {
  const [text, setText] = useState(show(value, digits));
  useEffect(() => {
    setText(show(value, digits));
  }, [value, digits]);
  const commit = () => {
    if (text.trim() === "") {
      onChange(null);
      return;
    }
    const v = parseFloat(text);
    if (Number.isFinite(v)) {
      onChange(min != undefined && max != undefined ? clamp(v, min, max) : v);
    } else {
      setText(show(value, digits));
    }
  };
  return (
    <input
      className="num"
      style={{ width }}
      value={text}
      placeholder={placeholder}
      onChange={(e) => {
        setText(e.target.value);
      }}
      onBlur={commit}
      onKeyDown={(e) => {
        if (e.key === "Enter") {
          commit();
          e.currentTarget.blur();
        }
      }}
    />
  );
}

export function ClipPanel({
  clip,
  ends,
  dirty,
  writable,
  oldName,
  setField,
  onSave,
  onRevert,
  onMirrorClip,
}: {
  clip: Clip;
  ends: string[];
  dirty: boolean;
  writable: boolean;
  oldName: string | undefined;
  setField: <K extends keyof Clip>(key: K, value: Clip[K]) => void;
  onSave: () => void;
  onRevert: () => void;
  onMirrorClip: () => void;
}): ReactElement {
  return (
    <section className="card">
      <h3>Clip {dirty && <span className="dirty">unsaved</span>}</h3>
      <label className="row">
        Name
        <input
          value={clip.name}
          onChange={(e) => {
            setField("name", e.target.value.toLowerCase().replace(/[^a-z0-9_]/g, "_"));
          }}
        />
      </label>
      <label className="col">
        Description
        <textarea
          rows={2}
          value={clip.description}
          placeholder="What it means, in a line: the agent reads this"
          onChange={(e) => {
            setField("description", e.target.value);
          }}
        />
      </label>
      <label className="row">
        Tags
        <input
          value={clip.tags.join(", ")}
          onChange={(e) => {
            setField(
              "tags",
              e.target.value
                .split(",")
                .map((s) => s.trim())
                .filter(Boolean),
            );
          }}
        />
      </label>
      <div className="row wrap">
        <label title={`The agent may put <g:${clip.name}> in a spoken reply`}>
          <input
            type="checkbox"
            checked={clip.spoken}
            onChange={(e) => {
              setField("spoken", e.target.checked);
            }}
          />{" "}
          spoken
        </label>
        <label title="May play while the base is moving">
          <input
            type="checkbox"
            checked={clip.while_driving}
            onChange={(e) => {
              setField("while_driving", e.target.checked);
            }}
          />{" "}
          while driving
        </label>
      </div>
      <div className="row wrap">
        <label>
          Ends{" "}
          <select
            value={clip.end}
            onChange={(e) => {
              setField("end", e.target.value);
            }}
          >
            {ends.map((e) => (
              <option key={e} value={e}>
                {e === "start" ? "where it started" : e}
              </option>
            ))}
          </select>
        </label>
        <label title="Seconds to reach the first key (blank: at the default lead speed)">
          Lead{" "}
          <Num
            value={clip.lead}
            onChange={(v) => {
              setField("lead", v);
            }}
            placeholder="auto"
            width={52}
          />
        </label>
        <label title="Seconds back to rest after the last key (blank: default)">
          Return{" "}
          <Num
            value={clip.return}
            onChange={(v) => {
              setField("return", v);
            }}
            placeholder="auto"
            width={52}
          />
        </label>
      </div>
      <div className="row wrap">
        <button
          type="button"
          className="btn primary"
          disabled={!writable}
          onClick={onSave}
          title={writable ? "Ctrl+S" : "the clip folder on the robot is read-only"}
        >
          Save
        </button>
        <button
          type="button"
          className="btn"
          disabled={!dirty || oldName == undefined}
          onClick={onRevert}
        >
          Revert
        </button>
        <button type="button" className="btn" onClick={onMirrorClip} title="Swap left and right">
          Mirror clip
        </button>
      </div>
    </section>
  );
}

export function KeyPanel({
  meta,
  clip,
  sel,
  plan,
  live,
  control,
  onKey,
  onDelete,
  onCopyOther,
  onFromRobot,
  onPosture,
  onRelative,
  onPoseRobot,
}: {
  meta: Meta;
  clip: Clip;
  sel: Selection | undefined;
  plan: Plan | undefined;
  live: boolean;
  control: boolean;
  onKey: (track: string, index: number, patch: { t?: number; q?: number[]; ease?: string }) => void;
  onDelete: (track: string, index: number) => void;
  onCopyOther: (track: string, index: number) => void;
  onFromRobot: (track: string, index: number) => void;
  onPosture: (track: string, index: number, posture: string) => void;
  onRelative: (track: string, relative: boolean) => void;
  onPoseRobot: (track: string, index: number) => void;
}): ReactElement {
  const tr = sel ? clip.tracks[sel.track] : undefined;
  const key = sel ? tr?.keys[sel.index] : undefined;
  if (!sel || !tr || !key) {
    return (
      <section className="card">
        <h3>Key</h3>
        <p className="hint">
          Click a key on the timeline. Double-click a lane to add one; + adds a track.
        </p>
        <p className="hint">
          Space plays the preview, Del deletes a key, Ctrl+Z undoes, Ctrl+S saves (while the panel
          has focus).
        </p>
      </section>
    );
  }
  const { track, index } = sel;
  const unit = unitOf(track);
  const joints = meta.joints[track] ?? [];
  const [lo = [], hi = []] = meta.tree.limits[track] ?? [];
  const start = plan?.start_pose[track];
  const range = (j: number): [number, number] => {
    const a = lo[j] ?? -Math.PI;
    const b = hi[j] ?? Math.PI;
    if (track === "eyes") {
      return [0, 64];
    }
    if (!tr.relative) {
      return [a, b];
    }
    const s = start?.[j] ?? 0;
    if (track === "back") {
      return [a - s, b - s];
    }
    return [Math.max(a - s, -1.6), Math.min(b - s, 1.6)];
  };
  const setQ = (j: number, v: number) => {
    onKey(track, index, { q: key.q.map((x, k) => (k === j ? v : x)) });
  };
  const isArm = track.endsWith("arm");
  return (
    <section className="card">
      <h3 style={{ color: TRACK_COLOR[track] }}>
        {TRACK_LABEL[track] ?? track} · key {index + 1}/{tr.keys.length}
      </h3>
      <div className="row wrap">
        <label>
          Time{" "}
          <Num
            value={key.t}
            digits={2}
            width={60}
            onChange={(v) => {
              if (v != undefined) {
                onKey(track, index, { t: Math.max(0, v) });
              }
            }}
          />{" "}
          s
        </label>
        <label>
          Reach by{" "}
          <select
            value={key.ease}
            onChange={(e) => {
              onKey(track, index, { ease: e.target.value });
            }}
          >
            {meta.eases.map((e) => (
              <option key={e} value={e}>
                {e}
              </option>
            ))}
          </select>
        </label>
        {!isArm && (
          <label title="Offsets from where it is when the gesture starts">
            <input
              type="checkbox"
              checked={tr.relative}
              onChange={(e) => {
                onRelative(track, e.target.checked);
              }}
            />{" "}
            relative
          </label>
        )}
      </div>
      <div className="joints">
        {joints.map((name, j) => {
          const [a, b] = range(j);
          const value = key.q[j] ?? 0;
          return (
            <div className="joint" key={name}>
              <span className="jname">{name.replace("_", " ")}</span>
              <input
                type="range"
                min={unit.toUi(a)}
                max={unit.toUi(b)}
                step={unit.step}
                value={unit.toUi(value)}
                onChange={(e) => {
                  setQ(j, round(unit.fromUi(Number(e.target.value)), 4));
                }}
              />
              <Num
                value={unit.toUi(value)}
                digits={unit.digits}
                width={62}
                onChange={(v) => {
                  if (v != undefined) {
                    setQ(j, round(unit.fromUi(v), 4));
                  }
                }}
              />
              <span className="unit">{unit.name}</span>
            </div>
          );
        })}
      </div>
      <div className="row wrap">
        {isArm &&
          Object.keys(meta.postures).map((p) => (
            <button
              type="button"
              className="btn"
              key={p}
              title={`Set this key to the ${p} posture`}
              onClick={() => {
                onPosture(track, index, p);
              }}
            >
              {p}
            </button>
          ))}
        {isArm && (
          <button
            type="button"
            className="btn"
            title="Same key, mirrored, on the other arm"
            onClick={() => {
              onCopyOther(track, index);
            }}
          >
            → other arm
          </button>
        )}
        <button
          type="button"
          className="btn"
          disabled={!live}
          title="Copy the measured pose into this key"
          onClick={() => {
            onFromRobot(track, index);
          }}
        >
          From robot
        </button>
        <button
          type="button"
          className="btn"
          disabled={!control}
          title="Move the robot to this key and hold"
          onClick={() => {
            onPoseRobot(track, index);
          }}
        >
          Pose robot
        </button>
        <button
          type="button"
          className="btn danger-text"
          onClick={() => {
            onDelete(track, index);
          }}
        >
          Delete
        </button>
      </div>
    </section>
  );
}

export function RobotPanel({
  snap,
  connected,
  previewStart,
  blocking,
  onAction,
}: {
  snap: Snapshot | undefined;
  connected: boolean;
  previewStart: string;
  blocking: boolean;
  onAction: (action: string, arg?: string) => void;
}): ReactElement {
  const live = snap?.live;
  const control = snap?.control === true;
  const estop = snap?.estop === true;
  const arm = (side: "left_arm" | "right_arm") =>
    `${snap?.postures[side] ?? "away from rest"}${snap?.torqued[side] === true ? "" : " (limp)"}`;
  const lanes = Object.entries(snap?.lanes ?? {});
  const busy = Object.entries(snap?.busy ?? {});
  return (
    <section className="card robot">
      <h3>
        Robot <span className={`dot ${connected && live ? "ok" : "bad"}`} />
        <span className="hint">
          {!connected ? "not connected" : live ? "live" : "no robot state"}
        </span>
      </h3>
      <div className="row wrap">
        <button
          type="button"
          className="btn estop"
          onClick={() => {
            onAction("estop");
          }}
        >
          E-STOP
        </button>
        {estop && (
          <button
            type="button"
            className="btn"
            onClick={() => {
              onAction("estop_reset");
            }}
          >
            Reset e-stop
          </button>
        )}
        {!control ? (
          <button
            type="button"
            className="btn primary"
            disabled={!live || estop}
            onClick={() => {
              onAction("take");
            }}
          >
            Take control
          </button>
        ) : (
          <button
            type="button"
            className="btn"
            title="Everything to rest, then limp"
            onClick={() => {
              onAction("release");
            }}
          >
            Release
          </button>
        )}
      </div>
      {control && (
        <>
          <div className="row wrap">
            <button
              type="button"
              className="btn primary"
              disabled={blocking}
              title={
                blocking
                  ? "This clip collides somewhere: the robot refuses it"
                  : "From where the robot is, ending at rest"
              }
              onClick={() => {
                onAction("play");
              }}
            >
              Play on robot
            </button>
            <button
              type="button"
              className="btn"
              title="Move to the preview pose at the playhead and hold"
              onClick={() => {
                onAction("pose_playhead");
              }}
            >
              Pose at playhead
            </button>
            <button
              type="button"
              className="btn"
              onClick={() => {
                onAction("stop");
              }}
            >
              Stop
            </button>
          </div>
          <div className="row wrap">
            {(["left_arm", "right_arm"] as const).map((side) => (
              <button
                key={side}
                type="button"
                className="btn warn"
                title="Torque off now: the arm drops"
                onClick={() => {
                  onAction("limp", side);
                }}
              >
                Limp {side === "left_arm" ? "left" : "right"}
              </button>
            ))}
          </div>
        </>
      )}
      {snap && (
        <div className="status">
          {estop && <div className="bad">E-stop latched</div>}
          {live && (
            <div>
              Arms: left {arm("left_arm")}, right {arm("right_arm")}; back{" "}
              {((live.back?.[0] ?? 0) * 100).toFixed(1)} cm
            </div>
          )}
          {lanes.length > 0 && <div>Driving: {lanes.map(([t, n]) => `${t} ${n}`).join(", ")}</div>}
          {busy.length > 0 && (
            <div className="warn-text">
              Held by: {busy.map(([t, s]) => `${t} (${s.join(", ")})`).join("; ")}
            </div>
          )}
          {snap.message != undefined && snap.message !== "" && (
            <div className="hint">{snap.message}</div>
          )}
        </div>
      )}
      <p className="hint">
        Preview starts {previewStart === "live" ? "from the live pose" : `from ${previewStart}`}.
        Play on robot always starts from the live pose.
      </p>
    </section>
  );
}

export type ConfirmProps = {
  title: string;
  body: ReactNode;
  confirm: string;
  danger?: boolean;
};

export function Confirm({
  title,
  body,
  confirm,
  danger = false,
  onAnswer,
}: ConfirmProps & { onAnswer: (yes: boolean) => void }): ReactElement {
  // Destructive dialogs focus Cancel, so a stray Enter never deletes anything.
  const okRef = useRef<HTMLButtonElement>(null);
  const cancelRef = useRef<HTMLButtonElement>(null);
  useEffect(() => {
    (danger ? cancelRef : okRef).current?.focus();
  }, [danger]);
  return (
    <div
      className="modal-back"
      onClick={() => {
        onAnswer(false);
      }}
      onKeyDown={(e) => {
        // Keep keys inside the dialog; the panel's shortcuts must not fire under it.
        e.stopPropagation();
        if (e.key === "Escape") {
          onAnswer(false);
        }
      }}
    >
      <div
        className="modal card"
        role="dialog"
        aria-modal="true"
        onClick={(e) => {
          e.stopPropagation();
        }}
      >
        <h3>{title}</h3>
        <div className="modal-body">{body}</div>
        <div className="modal-actions">
          <button
            type="button"
            ref={cancelRef}
            className="btn"
            onClick={() => {
              onAnswer(false);
            }}
          >
            Cancel
          </button>
          <button
            type="button"
            ref={okRef}
            className={`btn ${danger ? "danger" : "primary"}`}
            onClick={() => {
              onAnswer(true);
            }}
          >
            {confirm}
          </button>
        </div>
      </div>
    </div>
  );
}
