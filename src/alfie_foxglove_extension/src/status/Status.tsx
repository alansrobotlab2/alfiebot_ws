// Alfie Status: is he OK, and what is he doing? Everything comes from one
// latched topic, /alfie/status, which health_monitor (alfie_bringup, hw group)
// publishes once a second; this file only draws it. The one control is the
// E-STOP button.

import { ReactElement, ReactNode, useEffect, useRef, useState } from "react";

export type Level = "ok" | "info" | "warn" | "bad";

export type Issue = { level: Level; key: string; text: string; since: number };
export type LogEvent = { t: number; level: Level; src: string; text: string; n: number };

type Task = {
  what: string;
  origin?: string | null;
  elapsed_s?: number;
  stage?: string | null;
  limit_s?: number;
};

export type Agent = {
  group?: string;
  task?: Task | null;
  policy?: { task?: string } | null;
  plan?: string | null;
  head?: string | null;
  holding?: boolean | null;
  watches?: { who: string; place?: string; left_s: number }[] | null;
  timers?: { label: string; remaining_s: number; runs?: string | null }[] | null;
  turn?: boolean | null;
  speaking?: boolean | null;
  llm_ready?: boolean | null;
  conversation_open?: boolean | null;
  generating?: boolean | null;
  vad?: boolean | null;
  heard?: { text: string; speaker?: string; ago: number | null };
  said?: { text: string; ago: number | null };
};

export type Servo = {
  name: string;
  enabled: boolean;
  temp: number;
  volt: number;
  load: number;
  current: number;
  status: number;
  flags: string[];
  level: Level;
  pos: number;
};

export type Pico = {
  name: string;
  label: string;
  age: number | null;
  level: Level;
  present?: boolean;
  port?: string | null;
  resets: number;
  resetting?: boolean;
  gave_up?: boolean;
};

export type Status = {
  stamp: number;
  level: Level;
  headline: string;
  activity: { kind: string; text: string };
  issues: Issue[];
  events: LogEvent[];
  bringup?: string | null;
  estop?: boolean | null;
  owners?: Record<string, string | null> | null;
  agent?: Agent | null;
  groot?: {
    group?: string | null;
    server?: string | null;
    ready?: boolean | null;
    state?: string;
    active?: boolean;
    task?: string;
    run_s?: number | null;
    connected?: boolean;
    latency_ms?: number;
    takeover?: { task?: string; takeover_s?: number; ago: number | null };
  } | null;
  nav?: {
    group?: string | null;
    room?: string | null;
    goal?: boolean | null;
    localization?: { state?: string; by?: string; why?: string; room?: string };
  } | null;
  gesture?: {
    playing?: string[];
    postures?: Record<string, string>;
    limp?: Record<string, boolean>;
    refused?: { name?: string; why?: string; at?: number };
  } | null;
  recording?: string | null;
  gpu_mode?: { mode?: string; why?: string } | null;
  picos?: Pico[] | null;
  servos?: Servo[] | null;
  back?: {
    calibrated?: boolean;
    fault_latched?: boolean;
    error?: string;
    stall_count?: number;
    position?: number;
    board_temp?: number;
    limit?: boolean;
  } | null;
  imu?: { streaming?: boolean; reliable?: boolean } | null;
  base?: { board_temp?: number; cmd?: number[]; cur?: number[] } | null;
  jetson?: {
    cpu_pct?: number;
    gpu_pct?: number;
    cpu_temp?: number;
    gpu_temp?: number;
    power_w?: number;
    power_mode?: string;
    disk_pct?: number;
    disk_free_gb?: number;
    fan_pct?: number;
    wifi_connected?: boolean;
    wifi_ssid?: string;
    wifi_dbm?: number | null;
    uptime_s?: number;
  } | null;
  memory?: {
    total_gb?: number;
    available_gb?: number;
    swap_total_gb?: number;
    swap_used_gb?: number;
  } | null;
  services?: {
    groups: Record<string, string>;
    counts: Record<string, number>;
    failed: string[];
    restarted: string[];
  } | null;
};

const STALE_MS = 5000;

const PARTS: [string, string][] = [
  ["base", "Base"],
  ["back", "Back"],
  ["head", "Head"],
  ["left_arm", "Left arm"],
  ["right_arm", "Right arm"],
  ["eyes", "Eyes"],
];

const SOURCE_LABEL: Record<string, string> = {
  vr: "VR",
  tool: "Servo Tool",
  editor: "Gesture Editor",
  groot: "GR00T",
  init: "robot_init",
  joy: "joystick",
  nav: "Nav2",
  hold: "agent (holding)",
  gesture: "gesture",
  agent: "agent",
  idle: "idle",
};

export function ago(seconds: number | null | undefined): string {
  if (seconds == undefined) {
    return "";
  }
  const s = Math.max(0, Math.round(seconds));
  if (s < 60) {
    return `${s} s`;
  }
  const m = Math.floor(s / 60);
  if (m < 60) {
    return `${m} min`;
  }
  const h = Math.floor(m / 60);
  if (h < 48) {
    return `${h} h ${m % 60} min`;
  }
  return `${Math.floor(h / 24)} d ${h % 24} h`;
}

/** "4s", "12m", "3h", "2d": for the event log's narrow column. */
export function shortAgo(seconds: number): string {
  const s = Math.max(0, Math.round(seconds));
  if (s < 60) {
    return `${s}s`;
  }
  if (s < 3600) {
    return `${Math.floor(s / 60)}m`;
  }
  if (s < 172800) {
    return `${Math.floor(s / 3600)}h`;
  }
  return `${Math.floor(s / 86400)}d`;
}

const SERVO_SHORT: Record<string, string> = {
  "shoulder yaw": "sh yaw",
  "shoulder pitch": "sh pitch",
  elbow: "elbow",
  "wrist pitch": "wr pitch",
  "wrist roll": "wr roll",
  gripper: "grip",
  yaw: "yaw",
  pitch: "pitch",
  roll: "roll",
};

function fixed(v: number | null | undefined, digits = 0, unit = ""): string {
  return v == undefined || Number.isNaN(v) ? "–" : `${v.toFixed(digits)}${unit}`;
}

function Dot({ level }: { level: Level | "off" }): ReactElement {
  return <span className={`st-dot ${level}`} />;
}

function Card({
  title,
  right,
  off,
  className,
  children,
}: {
  title: string;
  right?: ReactNode;
  off?: string;
  className?: string;
  children?: ReactNode;
}): ReactElement {
  return (
    <section className={`st-card ${off != undefined ? "off" : ""} ${className ?? ""}`}>
      <header>
        <span className="st-card-title">{title}</span>
        {right != undefined && <span className="st-card-right">{right}</span>}
      </header>
      {off != undefined ? <div className="muted">{off}</div> : children}
    </section>
  );
}

function Row({ k, children }: { k: string; children: ReactNode }): ReactElement {
  return (
    <div className="st-row">
      <span className="st-k">{k}</span>
      <span className="st-v">{children}</span>
    </div>
  );
}

function Bar({ pct, level }: { pct: number | undefined; level?: Level }): ReactElement {
  const p = Math.max(0, Math.min(100, pct ?? 0));
  return (
    <span className="st-bar">
      <span className={`st-bar-fill ${level ?? "ok"}`} style={{ width: `${p}%` }} />
    </span>
  );
}

function pctLevel(p: number | undefined, warn: number, bad: number): Level {
  if (p == undefined) {
    return "ok";
  }
  return p >= bad ? "bad" : p >= warn ? "warn" : "ok";
}

function groupOff(name: string, state: string | null | undefined): string | undefined {
  if (state == undefined || state === "running" || state === "done") {
    return undefined;
  }
  return `The ${name} group is ${state}.`;
}

// ------------------------------------------------------------------- strip

function Strip({
  status,
  stale,
  staleFor,
  onEstop,
  note,
}: {
  status: Status | undefined;
  stale: boolean;
  staleFor: number | undefined;
  onEstop: (() => void) | undefined;
  note: string | undefined;
}): ReactElement {
  const j = status?.jetson;
  const loc = status?.nav?.localization;
  const level: Level | "off" = stale || status == undefined ? "off" : status.level;
  return (
    <div className={`st-strip ${level}`}>
      <Dot level={level} />
      <div className="st-headline">
        {status == undefined
          ? "Waiting for /alfie/status (health_monitor, hw group)"
          : stale
            ? `No status for ${ago(staleFor)}: is the hw group running?`
            : status.headline}
        {status != undefined && !stale && status.headline !== status.activity.text && (
          <span className="st-activity"> · {status.activity.text}</span>
        )}
      </div>
      <div className="st-chips">
        {status?.bringup != undefined && status.bringup !== "ready" && (
          <span className="st-chip warn">{status.bringup.replace("_", " ")}</span>
        )}
        {(status?.nav?.room ?? loc?.room) != undefined && (
          <span className="st-chip" title="room">
            {status?.nav?.room ?? loc?.room}
          </span>
        )}
        {loc?.state != undefined && loc.state !== "ok" && (
          <span className={`st-chip ${loc.state === "lost" ? "warn" : ""}`} title="localization">
            {loc.state}
          </span>
        )}
        {j?.power_w != undefined && (
          <span className="st-chip" title="Jetson power draw">
            {fixed(j.power_w, 0, " W")}
          </span>
        )}
        {j != undefined && (
          <span
            className={`st-chip ${j.wifi_dbm != undefined && j.wifi_dbm < -75 ? "warn" : ""}`}
            title={j.wifi_ssid ?? ""}
          >
            {j.wifi_connected === true ? `Wi-Fi ${j.wifi_dbm ?? ""} dBm` : "no Wi-Fi"}
          </span>
        )}
      </div>
      {note != undefined && <span className="st-estop-note">{note}</span>}
      {status?.estop === true ? (
        <span
          className="st-estopped"
          title="Reset with the reSpeaker button (it holds its own stop), by asking Alfie, or from the Gesture Editor panel."
        >
          E-STOPPED
        </span>
      ) : (
        <button
          type="button"
          className="st-estop"
          disabled={onEstop == undefined}
          title={
            onEstop == undefined
              ? "This data source can't publish: connect Foxglove to the robot's bridge."
              : "Latch command_mux's e-stop: arms and head go limp, the base stops, the back holds."
          }
          onClick={onEstop}
        >
          E-STOP
        </button>
      )}
    </div>
  );
}

function Issues({ issues, now }: { issues: Issue[]; now: number }): ReactElement | null {
  if (issues.length === 0) {
    return null;
  }
  return (
    <div className="st-issues">
      {issues.map((i) => (
        <div key={i.key} className={`st-issue ${i.level}`}>
          <Dot level={i.level} />
          <span>{i.text}</span>
          <span className="muted st-issue-age">{ago(now - i.since)}</span>
        </div>
      ))}
    </div>
  );
}

// ------------------------------------------------------------------- cards

function BodyCard({ status }: { status: Status }): ReactElement {
  const owners = status.owners;
  const g = status.gesture;
  return (
    <Card
      title="Who drives what"
      right={status.estop === true ? <span className="bad-text">e-stopped</span> : undefined}
    >
      {owners == undefined ? (
        <div className="muted">command_mux says nothing (mux/state).</div>
      ) : (
        <div className="st-owners">
          {PARTS.map(([part, label]) => {
            const src = owners[part];
            return (
              <div key={part} className="st-owner">
                <span className="st-k">{label}</span>
                <span className={`st-src ${src ?? "none"}`}>
                  {src == undefined ? "—" : (SOURCE_LABEL[src] ?? src)}
                </span>
              </div>
            );
          })}
        </div>
      )}
      {g?.postures != undefined && (
        <Row k="Arms at rest">
          {Object.entries(g.postures)
            .map(
              ([arm, p]) =>
                `${arm.replace("_arm", "")} ${p}${g.limp?.[arm] === true ? " (limp)" : ""}`,
            )
            .join(", ")}
        </Row>
      )}
      {g?.refused != undefined && (
        <Row k="Refused">
          {g.refused.name}: {g.refused.why}
        </Row>
      )}
    </Card>
  );
}

function DoingCard({ status }: { status: Status }): ReactElement {
  const a = status.agent;
  const off = groupOff("agent", a?.group);
  const t = a?.task;
  const talk =
    a?.speaking === true
      ? "speaking"
      : a?.generating === true || a?.turn === true
        ? "thinking"
        : a?.vad === true
          ? "hearing speech"
          : a?.conversation_open === true
            ? "listening"
            : "waiting for the wake word";
  return (
    <Card
      title="Agent"
      off={off}
      right={a?.llm_ready === false ? <span className="warn-text">LLM loading</span> : undefined}
    >
      {t != undefined ? (
        <div className="st-task">
          <div className="st-task-what">{t.what}</div>
          {t.stage != undefined && <div className="muted">now: {t.stage}</div>}
          {t.origin != undefined && <div className="muted">because {t.origin}</div>}
          {t.elapsed_s != undefined && t.limit_s != undefined && (
            <div className="st-task-time">
              <Bar pct={(100 * t.elapsed_s) / t.limit_s} />
              <span className="muted">
                {ago(t.elapsed_s)} of {ago(t.limit_s)}
              </span>
            </div>
          )}
        </div>
      ) : a?.policy != undefined ? (
        <div className="st-task">
          <div className="st-task-what">GR00T policy: {a.policy.task ?? "?"}</div>
          <div className="muted">started from outside, not by a skill</div>
        </div>
      ) : (
        <div className="muted">No task.</div>
      )}
      {a?.plan != undefined && <Row k="Plan">{a.plan}</Row>}
      {a?.holding === true && <Row k="Holding">something</Row>}
      {(a?.watches ?? []).map((w) => (
        <Row key={`w-${w.who}`} k="Watching for">
          {w.who}
          {w.place != undefined ? ` (${w.place})` : ""}, {ago(w.left_s)} left
        </Row>
      ))}
      {(a?.timers ?? []).map((tm) => (
        <Row key={`t-${tm.label}`} k="Timer">
          {tm.label} in {ago(tm.remaining_s)}
          {tm.runs != undefined ? ` → ${tm.runs}` : ""}
        </Row>
      ))}
      <Row k="Conversation">
        <span className={talk === "waiting for the wake word" ? "muted" : "accent-text"}>
          {talk}
        </span>
      </Row>
      {a?.heard != undefined && (
        <Row k="Heard">
          {a.heard.speaker != undefined && a.heard.speaker !== "" && <b>{a.heard.speaker}: </b>}“
          {a.heard.text}” <span className="muted">· {ago(a.heard.ago)} ago</span>
        </Row>
      )}
      {a?.said != undefined && (
        <Row k="Said">
          “{a.said.text}” <span className="muted">· {ago(a.said.ago)} ago</span>
        </Row>
      )}
    </Card>
  );
}

function GrootCard({ status }: { status: Status }): ReactElement {
  const g = status.groot;
  const off = groupOff("groot", g?.group);
  return (
    <Card
      title="GR00T"
      off={off}
      right={
        g?.active === true ? (
          <span className="accent-text">running {ago(g.run_s)}</span>
        ) : (
          <span className="muted">{g?.state?.toLowerCase() ?? ""}</span>
        )
      }
    >
      <Row k="Server">
        {g?.server ?? "?"}
        {g?.connected === true ? ", connected" : ""}
        {g?.latency_ms != undefined && g.latency_ms > 0 ? `, ${g.latency_ms.toFixed(0)} ms` : ""}
      </Row>
      <Row k="Task">{g?.task ?? "–"}</Row>
      {g?.takeover != undefined && (
        <Row k="Last takeover">
          {ago(g.takeover.ago)} ago
          {g.takeover.takeover_s != undefined ? `, ${g.takeover.takeover_s.toFixed(0)} s in` : ""}
        </Row>
      )}
      {status.recording != undefined && status.recording.toUpperCase() !== "STOPPED" && (
        <Row k="Recording">
          <span className="bad-text">{status.recording.toLowerCase()}</span>
        </Row>
      )}
    </Card>
  );
}

function NavCard({ status }: { status: Status }): ReactElement {
  const n = status.nav;
  const loc = n?.localization;
  const off = groupOff("nav", n?.group);
  return (
    <Card title="Navigation" off={off}>
      <Row k="Where">
        {loc?.state == undefined ? (
          <span className="muted">no word from the localizer</span>
        ) : (
          <span className={loc.state === "ok" ? "" : "warn-text"}>
            {loc.state}
            {loc.by != undefined && loc.state === "ok" ? ` (by ${loc.by})` : ""}
            {loc.why != undefined && loc.state !== "ok" ? `: ${loc.why}` : ""}
          </span>
        )}
      </Row>
      <Row k="Room">{n?.room ?? loc?.room ?? "–"}</Row>
      <Row k="Goal">{n?.goal === true ? "driving to a goal" : "none"}</Row>
      {status.gpu_mode?.mode != undefined && (
        <Row k="GPU mode">
          {status.gpu_mode.mode}
          {status.gpu_mode.why != undefined && status.gpu_mode.why !== ""
            ? ` (${status.gpu_mode.why})`
            : ""}
        </Row>
      )}
    </Card>
  );
}

function BoardsCard({ status }: { status: Status }): ReactElement {
  const picos = status.picos;
  return (
    <Card title="Boards (Picos)">
      {picos == undefined ? (
        <div className="muted">pico_link_monitor says nothing (low/pico_links).</div>
      ) : (
        <div className="st-boards">
          {picos.map((p) => (
            <div
              key={p.name}
              className={`st-board ${p.level}`}
              title={`port ${p.port ?? "?"}${p.resets > 0 ? `, ${p.resets} USB reset(s)` : ""}${
                p.resetting === true ? ", reset in progress" : ""
              }`}
            >
              <div className="st-board-name">{p.label}</div>
              <div className="st-board-age">
                {p.present === false
                  ? "not on USB"
                  : p.age == undefined
                    ? "not heard"
                    : p.age < 1
                      ? "live"
                      : `${p.age.toFixed(0)} s`}
              </div>
              {p.resets > 0 && <div className="st-board-resets">{p.resets} reset</div>}
            </div>
          ))}
        </div>
      )}
    </Card>
  );
}

function ServoCell({ s }: { s: Servo }): ReactElement {
  const short = s.name.replace(/^[LR] /, "").replace("head ", "");
  const tip = [
    s.name,
    `${s.temp} °C, ${s.volt.toFixed(1)} V`,
    `load ${s.load}, current ${s.current}`,
    `position ${s.pos.toFixed(2)} rad`,
    s.enabled ? "torque on" : "torque off",
    s.flags.length > 0 ? `status: ${s.flags.join(", ")}` : "",
  ]
    .filter((x) => x !== "")
    .join("\n");
  return (
    <div className={`st-servo ${s.level} ${s.enabled ? "on" : ""}`} title={tip}>
      <span className="st-servo-t">{s.temp}°</span>
      <span className="st-servo-n">{SERVO_SHORT[short] ?? short}</span>
    </div>
  );
}

function ServosCard({ status }: { status: Status }): ReactElement {
  const s = status.servos;
  const volts = (s ?? []).map((x) => x.volt).filter((v) => v > 0);
  const groups: [string, Servo[]][] =
    s == undefined
      ? []
      : [
          ["Left arm", s.slice(0, 6)],
          ["Right arm", s.slice(6, 12)],
          ["Head", s.slice(12, 15)],
        ];
  return (
    <Card
      title="Servos"
      className="wide"
      right={
        volts.length > 0 ? (
          <span className="muted">
            bus {Math.min(...volts).toFixed(1)}–{Math.max(...volts).toFixed(1)} V · lit = torque on
          </span>
        ) : undefined
      }
    >
      {s == undefined ? (
        <div className="muted">No robot state.</div>
      ) : (
        groups.map(([label, list]) => (
          <div key={label} className="st-servo-row">
            <span className="st-k">{label}</span>
            <div className="st-servo-cells">
              {list.map((x) => (
                <ServoCell key={x.name} s={x} />
              ))}
            </div>
          </div>
        ))
      )}
    </Card>
  );
}

function BackBaseCard({ status }: { status: Status }): ReactElement {
  const b = status.back;
  const base = status.base;
  const imu = status.imu;
  const v = (a: number[] | undefined) =>
    a == undefined ? "–" : `${fixed(a[0], 2)} / ${fixed(a[1], 2)} m/s, ${fixed(a[2], 2)} rad/s`;
  return (
    <Card title="Back and base">
      {b != undefined && (
        <>
          <Row k="Back">
            {fixed(b.position, 3, " m")}
            {b.calibrated === false && <span className="warn-text"> · not calibrated</span>}
            {b.fault_latched === true && <span className="bad-text"> · fault latched</span>}
            {b.error != undefined && b.error !== "" && (
              <span className="warn-text"> · {b.error}</span>
            )}
          </Row>
          <Row k="Back board">
            {fixed(b.board_temp, 0, " °C")}
            {(b.stall_count ?? 0) > 0 ? `, ${b.stall_count ?? 0} stalls` : ""}
          </Row>
        </>
      )}
      {base != undefined && (
        <>
          <Row k="Drive board">{fixed(base.board_temp, 0, " °C")}</Row>
          <Row k="Base asked">{v(base.cmd)}</Row>
          <Row k="Base sent">{v(base.cur)}</Row>
        </>
      )}
      {imu != undefined && (
        <Row k="IMU">
          {imu.streaming === true ? "streaming" : <span className="warn-text">all zero</span>}
        </Row>
      )}
      {b == undefined && base == undefined && <div className="muted">No robot state.</div>}
    </Card>
  );
}

function ComputeCard({ status }: { status: Status }): ReactElement {
  const j = status.jetson;
  const m = status.memory;
  const memUsed =
    m?.total_gb != undefined && m.available_gb != undefined
      ? (100 * (m.total_gb - m.available_gb)) / m.total_gb
      : undefined;
  return (
    <Card
      title="Jetson"
      right={
        j?.power_mode != undefined ? (
          <span className={j.power_mode === "MAXN" ? "muted" : "warn-text"}>{j.power_mode}</span>
        ) : undefined
      }
    >
      {j == undefined && m == undefined ? (
        <div className="muted">No Jetson stats.</div>
      ) : (
        <>
          <Row k="CPU">
            <Bar pct={j?.cpu_pct} />
            {fixed(j?.cpu_pct, 0, "%")} · {fixed(j?.cpu_temp, 0, " °C")}
          </Row>
          <Row k="GPU">
            <Bar pct={j?.gpu_pct} />
            {fixed(j?.gpu_pct, 0, "%")} · {fixed(j?.gpu_temp, 0, " °C")}
          </Row>
          <Row k="Memory">
            <Bar pct={memUsed} level={pctLevel(memUsed, 94, 97)} />
            <span title={`${fixed(m?.total_gb, 0)} GB in all`}>
              {fixed(m?.available_gb, 1)} GB free
            </span>
          </Row>
          <Row k="Swap">
            {fixed(m?.swap_used_gb, 1)} of {fixed(m?.swap_total_gb, 0)} GB
          </Row>
          <Row k="Disk">
            <Bar pct={j?.disk_pct} level={pctLevel(j?.disk_pct, 90, 97)} />
            {fixed(j?.disk_free_gb, 0)} GB free
          </Row>
          <Row k="Power">
            {fixed(j?.power_w, 1, " W")} · fan {fixed(j?.fan_pct, 0, "%")}
          </Row>
          <Row k="Up">{ago(j?.uptime_s)}</Row>
        </>
      )}
    </Card>
  );
}

function ServicesCard({ status }: { status: Status }): ReactElement {
  const s = status.services;
  return (
    <Card
      title="Services"
      right={<span className="muted">start / stop: Alfie Services panel</span>}
    >
      {s == undefined ? (
        <div className="muted">No service status (service_manager, foxglove group).</div>
      ) : (
        <div className="st-groups">
          {Object.entries(s.groups).map(([g, st]) => (
            <span
              key={g}
              className={`st-group ${st} ${s.restarted.includes(g) ? "restarted" : ""}`}
              title={`${g}: ${st}${s.restarted.includes(g) ? ", restarted lately" : ""}`}
            >
              {g}
            </span>
          ))}
        </div>
      )}
    </Card>
  );
}

function EventsCard({ events, now }: { events: LogEvent[]; now: number }): ReactElement {
  const [warnOnly, setWarnOnly] = useState(false);
  const shown = events
    .filter((e) => !warnOnly || e.level === "warn" || e.level === "bad")
    .slice()
    .reverse();
  return (
    <Card
      title="Events"
      className="wide events"
      right={
        <label className="st-toggle">
          <input
            type="checkbox"
            checked={warnOnly}
            onChange={(e) => {
              setWarnOnly(e.target.checked);
            }}
          />
          warnings only
        </label>
      }
    >
      {shown.length === 0 ? (
        <div className="muted">Nothing lately.</div>
      ) : (
        <div className="st-events">
          {shown.map((e, i) => (
            <div key={`${e.t}-${i}`} className={`st-event ${e.level}`}>
              <span className="st-event-age muted" title={new Date(e.t * 1000).toLocaleString()}>
                {shortAgo(now - e.t)}
              </span>
              <Dot level={e.level} />
              <span className="st-event-src">{e.src.replace(/^alfie\./, "")}</span>
              <span className="st-event-text">
                {e.text}
                {e.n > 1 && <span className="st-event-n"> ×{e.n}</span>}
              </span>
            </div>
          ))}
        </div>
      )}
    </Card>
  );
}

// -------------------------------------------------------------------- root

export type StatusViewProps = {
  status: Status | undefined;
  /** Date.now() when the latest status arrived. */
  statusAt: number | undefined;
  onEstop: (() => void) | undefined;
};

export function StatusView({ status, statusAt, onEstop }: StatusViewProps): ReactElement {
  const [nowMs, setNowMs] = useState(() => Date.now());
  const [compact, setCompact] = useState(false);
  const [estopSentAt, setEstopSentAt] = useState<number | undefined>();
  const root = useRef<HTMLDivElement>(null);

  useEffect(() => {
    const t = setInterval(() => {
      setNowMs(Date.now());
    }, 1000);
    return () => {
      clearInterval(t);
    };
  }, []);

  // A short panel is a status strip only.
  useEffect(() => {
    const el = root.current;
    if (el == undefined) {
      return;
    }
    const ro = new ResizeObserver(() => {
      setCompact(el.clientHeight < 150);
    });
    ro.observe(el);
    return () => {
      ro.disconnect();
    };
  }, []);

  const staleMs = statusAt == undefined ? undefined : nowMs - statusAt;
  const stale = staleMs == undefined || staleMs > STALE_MS;
  // Ages against the robot's clock, so a laptop clock that is off doesn't matter.
  const robotNow =
    status == undefined || statusAt == undefined ? 0 : status.stamp + (nowMs - statusAt) / 1000;

  const sendEstop =
    onEstop == undefined
      ? undefined
      : () => {
          setEstopSentAt(Date.now());
          onEstop();
        };
  const sinceSent = estopSentAt == undefined ? undefined : nowMs - estopSentAt;
  const note =
    sinceSent != undefined && sinceSent > 2000 && sinceSent < 20000 && status?.estop !== true
      ? "E-stop sent, not confirmed: is command_mux up?"
      : undefined;

  return (
    <div className={`st-app ${compact ? "compact" : ""} ${stale ? "stale" : ""}`} ref={root}>
      <Strip
        status={status}
        stale={stale && status != undefined}
        staleFor={staleMs == undefined ? undefined : staleMs / 1000}
        onEstop={sendEstop}
        note={note}
      />
      {compact && status != undefined && status.issues.length > 0 && (
        <div className="st-compact-issues">
          {status.issues.slice(0, 3).map((i) => (
            <span key={i.key} className={`st-chip ${i.level}`}>
              {i.text}
            </span>
          ))}
          {status.issues.length > 3 && (
            <span className="muted">+{status.issues.length - 3} more</span>
          )}
        </div>
      )}
      {!compact && status != undefined && (
        <div className="st-body">
          <Issues issues={status.issues} now={robotNow} />
          <div className="st-grid">
            <DoingCard status={status} />
            <BodyCard status={status} />
            <GrootCard status={status} />
            <NavCard status={status} />
            <BoardsCard status={status} />
            <BackBaseCard status={status} />
            <ServosCard status={status} />
            <ComputeCard status={status} />
            <ServicesCard status={status} />
            <EventsCard events={status.events} now={robotNow} />
          </div>
        </div>
      )}
    </div>
  );
}
