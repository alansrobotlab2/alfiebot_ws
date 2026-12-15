// Timeline: one lane per track, keys as diamonds on the plan clock (the
// lead-in and the return to rest are shaded), problems as red / amber bands.
//   click            move the playhead (drag to scrub)
//   click a key      select it; drag to retime (snaps to 0.05 s)
//   double-click     add a key there (values from the plan at that time)
// Below it, Curves: the selected track's joints over the plan.

import { PointerEvent, ReactElement, RefObject, useEffect, useRef, useState } from "react";

import { Clip, JOINT_COLORS, Meta, Plan, TRACK_COLOR, TRACK_LABEL, clamp } from "./api";

const LANE_H = 30;
const RULER_H = 32; // tick labels on top, lead-in / to rest under them
const LABEL_W = 92;
const SNAP = 0.05;

export type Selection = { track: string; index: number };

function useWidth(ref: RefObject<HTMLDivElement>): number {
  const [width, setWidth] = useState(800);
  useEffect(() => {
    const el = ref.current;
    if (!el) {
      return undefined;
    }
    const ro = new ResizeObserver(() => {
      setWidth(el.clientWidth);
    });
    ro.observe(el);
    return () => {
      ro.disconnect();
    };
  }, [ref]);
  return width;
}

/** The time axis both views share: long enough for the plan and the clip's keys. */
function span(clip: Clip, plan: Plan | undefined): number {
  const lead = plan?.lead ?? 0;
  const clipLen = Math.max(
    0,
    ...Object.values(clip.tracks).map((tr) => tr.keys[tr.keys.length - 1]?.t ?? 0),
  );
  return Math.max(plan?.duration ?? 0, lead + clipLen + 0.5, 2.0) + 0.2;
}

type Drag = { kind: "scrub" } | { kind: "key"; track: string; index: number };

export function Timeline({
  meta,
  clip,
  plan,
  playhead,
  setPlayhead,
  sel,
  setSel,
  onMoveKey,
  onAddKey,
  onAddTrack,
  onRemoveTrack,
}: {
  meta: Meta;
  clip: Clip;
  plan: Plan | undefined;
  playhead: number;
  setPlayhead: (t: number) => void;
  sel: Selection | undefined;
  setSel: (sel: Selection) => void;
  onMoveKey: (track: string, index: number, t: number) => number;
  onAddKey: (track: string, planTime: number) => void;
  onAddTrack: (track: string) => void;
  onRemoveTrack: (track: string) => void;
}): ReactElement {
  const box = useRef<HTMLDivElement>(null);
  const width = useWidth(box);
  const drag = useRef<Drag | undefined>();
  const lead = plan?.lead ?? 0;
  const dur = span(clip, plan);
  const pps = Math.max(1, width - LABEL_W - 12) / dur;
  const x = (t: number) => LABEL_W + t * pps;
  const tAt = (px: number) => clamp((px - LABEL_W) / pps, 0, dur);
  const tracks = meta.tracks;
  const height = RULER_H + tracks.length * LANE_H + 6;

  const svgPoint = (ev: { clientX: number; clientY: number }) => {
    const r = box.current?.querySelector("svg")?.getBoundingClientRect();
    return { px: ev.clientX - (r?.left ?? 0), py: ev.clientY - (r?.top ?? 0) };
  };
  const onBgDown = (ev: PointerEvent<SVGSVGElement>) => {
    if (ev.button !== 0) {
      return;
    }
    setPlayhead(tAt(svgPoint(ev).px));
    drag.current = { kind: "scrub" };
    ev.currentTarget.setPointerCapture(ev.pointerId);
  };
  const onKeyDown = (ev: PointerEvent<SVGPolygonElement>, track: string, index: number) => {
    ev.stopPropagation();
    if (ev.button !== 0) {
      return;
    }
    setSel({ track, index });
    drag.current = { kind: "key", track, index };
    ev.currentTarget.ownerSVGElement?.setPointerCapture(ev.pointerId);
  };
  const onMove = (ev: PointerEvent<SVGSVGElement>) => {
    const d = drag.current;
    if (!d) {
      return;
    }
    const { px } = svgPoint(ev);
    if (d.kind === "scrub") {
      setPlayhead(tAt(px));
      return;
    }
    const t = Math.max(0, Math.round((tAt(px) - lead) / SNAP) * SNAP);
    const idx = onMoveKey(d.track, d.index, t);
    if (idx !== d.index) {
      d.index = idx;
      setSel({ track: d.track, index: idx });
    }
  };
  const onUp = () => {
    drag.current = undefined;
  };
  // On the svg, not the lane: pointer capture (scrub, key drag) retargets the
  // click and dblclick that follow a pointerdown to the svg itself.
  const onDouble = (ev: { clientX: number; clientY: number }) => {
    const { px, py } = svgPoint(ev);
    const track = tracks[Math.floor((py - RULER_H) / LANE_H)];
    if (px >= LABEL_W && py >= RULER_H && track != undefined) {
      onAddKey(track, tAt(px));
    }
  };

  const step = dur > 8 ? 1 : 0.5;
  const ticks: number[] = [];
  for (let t = 0; t <= dur; t += step) {
    ticks.push(t);
  }
  const issues = plan?.issues ?? [];

  return (
    <div className="timeline" ref={box}>
      <svg
        width={width}
        height={height}
        onPointerDown={onBgDown}
        onPointerMove={onMove}
        onPointerUp={onUp}
        onPointerCancel={onUp}
        onDoubleClick={onDouble}
      >
        {plan && (
          <g>
            <rect x={x(0)} y={0} width={lead * pps} height={height} className="shade" />
            <rect
              x={x(plan.clip_end)}
              y={0}
              width={Math.max(0, (plan.duration - plan.clip_end) * pps)}
              height={height}
              className="shade"
            />
            <text x={x(0) + 3} y={RULER_H - 6} className="shade-label">
              {lead * pps > 46 ? "lead-in" : ""}
            </text>
            <text x={x(plan.clip_end) + 3} y={RULER_H - 6} className="shade-label">
              {(plan.duration - plan.clip_end) * pps > 46 ? "to rest" : ""}
            </text>
          </g>
        )}
        {ticks.map((t) => (
          <g key={t}>
            <line x1={x(t)} x2={x(t)} y1={RULER_H - 18} y2={height} className="tick" />
            <text x={x(t) + 3} y={RULER_H - 20} className="tick-label">
              {t.toFixed(1)}
            </text>
          </g>
        ))}
        {tracks.map((track, row) => {
          const y = RULER_H + row * LANE_H;
          const tr = clip.tracks[track];
          const laneIssues = issues.filter(
            (i) => i.track === track || (i.track == undefined && track.endsWith("arm")),
          );
          const cy = y + LANE_H / 2;
          return (
            <g key={track}>
              <rect
                x={LABEL_W}
                y={y + 2}
                width={Math.max(0, width - LABEL_W - 12)}
                height={LANE_H - 4}
                className={tr ? "lane" : "lane empty"}
              />
              {laneIssues.map((i, k) => (
                <rect
                  key={k}
                  x={x(i.t0) - 1}
                  y={y + 2}
                  width={Math.max(3, (i.t1 - i.t0) * pps + 2)}
                  height={LANE_H - 4}
                  className={`issue ${i.kind}`}
                >
                  <title>{i.what}</title>
                </rect>
              ))}
              <text
                x={8}
                y={cy + 4}
                className={tr ? "lane-label" : "lane-label dim"}
                fill={TRACK_COLOR[track]}
              >
                {TRACK_LABEL[track] ?? track}
                {tr?.relative === true ? " Δ" : ""}
              </text>
              <text
                x={LABEL_W - 16}
                y={cy + 5}
                className={tr ? "lane-btn" : "lane-btn add"}
                onPointerDown={(ev) => {
                  ev.stopPropagation();
                  if (tr) {
                    onRemoveTrack(track);
                  } else {
                    onAddTrack(track);
                  }
                }}
              >
                <title>{tr ? "Remove this track" : "Add this track"}</title>
                {tr ? "×" : "+"}
              </text>
              {tr?.keys.map((k, i) => {
                const cx = x(lead + k.t);
                const r = 7;
                const on = sel?.track === track && sel.index === i;
                return (
                  <polygon
                    key={i}
                    className={on ? "key on" : "key"}
                    points={`${cx},${cy - r} ${cx + r},${cy} ${cx},${cy + r} ${cx - r},${cy}`}
                    fill={TRACK_COLOR[track]}
                    onPointerDown={(ev) => {
                      onKeyDown(ev, track, i);
                    }}
                  >
                    <title>{`${k.t.toFixed(2)} s, ${k.ease}`}</title>
                  </polygon>
                );
              })}
            </g>
          );
        })}
        <line x1={x(playhead)} x2={x(playhead)} y1={0} y2={height} className="playhead" />
      </svg>
    </div>
  );
}

/** The selected track's joints over the plan, each scaled to its limits. */
export function Curves({
  meta,
  plan,
  clip,
  sel,
  playhead,
}: {
  meta: Meta;
  plan: Plan | undefined;
  clip: Clip;
  sel: Selection | undefined;
  playhead: number;
}): ReactElement {
  const box = useRef<HTMLDivElement>(null);
  const width = useWidth(box);
  const H = 110;
  const track = sel?.track;
  const vals = track != undefined ? plan?.tracks[track] : undefined;
  if (!plan || track == undefined || !vals) {
    return (
      <div className="curves" ref={box}>
        <div className="curves-empty">Select a key to see its track&apos;s curves</div>
      </div>
    );
  }
  const dur = span(clip, plan);
  const pps = Math.max(1, width - LABEL_W - 12) / dur;
  const x = (t: number) => LABEL_W + t * pps;
  const [lo = [], hi = []] = meta.tree.limits[track] ?? [];
  const joints = meta.joints[track] ?? [];
  return (
    <div className="curves" ref={box}>
      <svg width={width} height={H}>
        <rect
          x={LABEL_W}
          y={3}
          width={Math.max(0, width - LABEL_W - 12)}
          height={H - 6}
          className="lane"
        />
        {joints.map((name, j) => {
          let a = lo[j] ?? NaN;
          let b = hi[j] ?? NaN;
          if (!Number.isFinite(a) || !Number.isFinite(b) || track === "eyes") {
            const col = vals.map((v) => v[j] ?? 0);
            a = Math.min(...col) - 1;
            b = Math.max(...col) + 1;
          }
          const pts = vals
            .map((v, i) => {
              const y = H - 6 - (((v[j] ?? 0) - a) / (b - a === 0 ? 1 : b - a)) * (H - 12);
              return `${x(i * plan.dt).toFixed(1)},${y.toFixed(1)}`;
            })
            .join(" ");
          return (
            <polyline
              key={name}
              points={pts}
              fill="none"
              stroke={JOINT_COLORS[j % JOINT_COLORS.length]}
              strokeWidth={1.6}
            />
          );
        })}
        {joints.map((name, j) => (
          <text
            key={name}
            x={6}
            y={14 + j * 15}
            className="curve-label"
            fill={JOINT_COLORS[j % JOINT_COLORS.length]}
          >
            {name.replace("_", " ")}
          </text>
        ))}
        {(plan.key_times[track] ?? []).map((t, i) => (
          <line
            key={i}
            x1={x(t)}
            x2={x(t)}
            y1={3}
            y2={H - 3}
            className={sel?.index === i ? "key-line on" : "key-line"}
          />
        ))}
        <line x1={x(playhead)} x2={x(playhead)} y1={0} y2={H} className="playhead" />
      </svg>
    </div>
  );
}
