// Alfie Services: the alfie@<group> user services (systemd/README.md), their
// state, and start / stop / restart. The backend is service_manager
// (alfie_bringup), in the foxglove group; everything goes over the Foxglove
// bridge as std_msgs/String JSON, so there is no URL to configure.

import { ReactElement, useCallback, useEffect, useRef, useState } from "react";

export type Group = {
  group: string;
  description: string;
  boot: string;
  active: string;
  sub: string;
  loaded: string;
  result: string;
  since: number | null;
  pid: number | null;
  memory: number | null;
  cpu: number | null;
  restarts: number;
  self: boolean;
};

export type Status = {
  stamp: number;
  groups: Group[];
  target: { active: string; boot: string };
};

export type Reply = { id: string | null; ok: boolean; error?: string; lines?: string[] };

export type Action = "start" | "stop" | "restart" | "logs";

export type Request = { id: string; action: Action; groups: string[] | "all" };

/** What a stop, start or restart of a group does beyond the obvious. */
const WARNINGS: Record<string, string> = {
  hw:
    "The micro-ROS agents restart: the boards lose their link for a few seconds, the arms go " +
    "limp, and every node that drives the robot loses it meanwhile.",
  init: "robot_init runs again: it zeroes the head, tucks the arms and calibrates the back.",
  foxglove: "Foxglove disconnects for a few seconds; this panel comes back when it reconnects.",
  groot_server: "The GR00T model takes 1 to 4 minutes to load.",
  agent: "The LLM reloads (about a minute); Alfie can't listen or talk meanwhile.",
  depth: "Nav loses its obstacle layer until depth is back.",
};

const STALE_MS = 7000;

function stateClass(g: Group): string {
  if (g.active === "active") {
    return g.sub === "exited" ? "done" : "ok";
  }
  if (g.active === "failed") {
    return "bad";
  }
  if (g.active === "activating" || g.active === "deactivating" || g.active === "reloading") {
    return "busy";
  }
  return "off";
}

function stateLabel(g: Group): string {
  if (g.active === "active" && g.sub === "exited") {
    return "done";
  }
  if (g.active === "active") {
    return "running";
  }
  if (g.active === "inactive") {
    return "stopped";
  }
  if (g.active === "activating") {
    return g.sub === "auto-restart" ? "restarting" : "starting";
  }
  if (g.active === "deactivating") {
    return "stopping";
  }
  if (g.active === "failed") {
    return g.result && g.result !== "success" ? `failed (${g.result})` : "failed";
  }
  return g.active;
}

export function since(t: number | null, now: number): string {
  if (t == undefined) {
    return "";
  }
  const s = Math.max(0, Math.round(now - t));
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

export function bytes(n: number | null): string {
  if (n == undefined) {
    return "";
  }
  if (n >= 1 << 30) {
    return `${(n / (1 << 30)).toFixed(1)} GB`;
  }
  return `${Math.round(n / (1 << 20))} MB`;
}

type Ask = {
  title: string;
  body: string[];
  confirm: string;
  danger: boolean;
  run: () => void;
};

type Toast = { id: number; text: string; bad: boolean };

export type ServicesProps = {
  status: Status | undefined;
  statusAt: number | undefined;
  /** Replies that arrived since the last render. */
  replies: Reply[];
  /** Publishes a request; false when the data source can't publish. */
  send: ((req: Request) => boolean) | undefined;
};

let nextId = 1;

export function Services({ status, statusAt, replies, send }: ServicesProps): ReactElement {
  const [now, setNow] = useState(() => Date.now());
  const [pending, setPending] = useState<
    Record<string, { action: Action; groups: string[]; at: number }>
  >({});
  const [ask, setAsk] = useState<Ask | undefined>();
  const [toasts, setToasts] = useState<Toast[]>([]);
  const [logsFor, setLogsFor] = useState<string | undefined>();
  const [logs, setLogs] = useState<{ group: string; lines: string[] } | undefined>();
  const logsId = useRef<string | undefined>();
  const logsForRef = useRef(logsFor);
  logsForRef.current = logsFor;
  const pendingRef = useRef(pending);
  pendingRef.current = pending;
  const confirmRef = useRef<HTMLButtonElement>(null);
  const cancelRef = useRef<HTMLButtonElement>(null);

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

  const request = useCallback(
    (action: Action, groups: string[] | "all"): string | undefined => {
      if (send == undefined) {
        toast("This data source can't publish: connect Foxglove to the robot's bridge.", true);
        return undefined;
      }
      const id = `${Date.now().toString(36)}-${nextId++}`;
      if (!send({ id, action, groups })) {
        toast("Couldn't publish the request.", true);
        return undefined;
      }
      if (action !== "logs") {
        setPending((p) => ({
          ...p,
          [id]: { action, groups: groups === "all" ? ["*"] : groups, at: Date.now() },
        }));
      }
      return id;
    },
    [send, toast],
  );

  // Replies: clear pending, show errors, take log lines. Each batch once.
  useEffect(() => {
    let done: string[] = [];
    for (const r of replies) {
      if (r.id == undefined) {
        if (!r.ok) {
          toast(r.error ?? "request refused", true);
        }
        continue;
      }
      if (r.id === logsId.current) {
        logsId.current = undefined;
        const group = logsForRef.current;
        if (r.ok && r.lines && group != undefined) {
          setLogs({ group, lines: r.lines });
        } else if (!r.ok) {
          toast(r.error ?? "couldn't read the log", true);
        }
        continue;
      }
      const job = pendingRef.current[r.id];
      if (job == undefined) {
        continue; // another panel's request
      }
      done = [...done, r.id];
      if (r.ok) {
        const what = job.groups[0] === "*" ? "everything" : job.groups.join(", ");
        toast(`${job.action} ${what}: sent to systemd`);
      } else {
        toast(r.error ?? `${job.action} failed`, true);
      }
    }
    if (done.length > 0) {
      setPending((p) => {
        const rest = { ...p };
        for (const id of done) {
          delete rest[id];
        }
        return rest;
      });
    }
  }, [replies, toast]);

  // A request nobody answered (service_manager down) stops blocking its buttons.
  useEffect(() => {
    const old = Object.entries(pendingRef.current).filter(([, p]) => now - p.at > 10000);
    if (old.length === 0) {
      return;
    }
    toast("No answer from service_manager: is the foxglove group running?", true);
    setPending((p) => {
      const rest = { ...p };
      for (const [id] of old) {
        delete rest[id];
      }
      return rest;
    });
  }, [now, toast]);

  // The open log refreshes every 4 s.
  useEffect(() => {
    if (logsFor == undefined) {
      return;
    }
    let askedAt = 0;
    const fetchLogs = () => {
      // one read in flight; a lost reply doesn't stop the refresh for good
      if (logsId.current == undefined || Date.now() - askedAt > 8000) {
        askedAt = Date.now();
        logsId.current = request("logs", [logsFor]);
      }
    };
    logsId.current = undefined;
    fetchLogs();
    const t = setInterval(fetchLogs, 4000);
    return () => {
      clearInterval(t);
    };
  }, [logsFor, request]);

  useEffect(() => {
    if (ask) {
      (ask.danger ? cancelRef : confirmRef).current?.focus();
    }
  }, [ask]);

  const confirmAction = (action: Exclude<Action, "logs">, g: Group | undefined) => {
    if (g == undefined) {
      setAsk({
        title: "Restart everything?",
        body: [
          "Every running group restarts, and every group enabled at boot starts. Groups stopped " +
            "and disabled stay stopped.",
          WARNINGS.init ?? "",
          WARNINGS.hw ?? "",
          WARNINGS.foxglove ?? "",
        ],
        confirm: "Restart everything",
        danger: true,
        run: () => request("restart", "all"),
      });
      return;
    }
    const warn = WARNINGS[g.group];
    const verb = action[0]!.toUpperCase() + action.slice(1);
    const body = [g.description];
    if (warn != undefined) {
      body.push(warn);
    }
    if (action === "stop" && g.boot === "enabled") {
      body.push("It stays enabled, so `alfie start` or the next boot starts it again.");
    }
    setAsk({
      title: `${verb} ${g.group}?`,
      body,
      confirm: verb,
      danger: warn != undefined || action === "stop",
      run: () => request(action, [g.group]),
    });
  };

  const stale = statusAt == undefined || now - statusAt > STALE_MS;
  const busyGroups = new Set(Object.values(pending).flatMap((p) => p.groups));
  const counts = { ok: 0, done: 0, off: 0, bad: 0, busy: 0 } as Record<string, number>;
  for (const g of status?.groups ?? []) {
    const c = stateClass(g);
    counts[c] = (counts[c] ?? 0) + 1;
  }
  const nowS = now / 1000;

  return (
    <>
      <div className="svc-app">
        <div className="svc-top">
          <div className="svc-title">Alfie services</div>
          {status && (
            <div className="svc-counts">
              <span className="dot ok" /> {counts.ok} running
              {counts.done! > 0 && (
                <>
                  <span className="dot done" /> {counts.done} done
                </>
              )}
              {counts.busy! > 0 && (
                <>
                  <span className="dot busy" /> {counts.busy} changing
                </>
              )}
              <span className="dot off" /> {counts.off} stopped
              {counts.bad! > 0 && (
                <>
                  <span className="dot bad" /> <b>{counts.bad} failed</b>
                </>
              )}
            </div>
          )}
          <div className="svc-spacer" />
          <button
            className="btn danger"
            disabled={!status || send == undefined || busyGroups.has("*")}
            title="Restart every running group and start every enabled one (like `alfie restart`)"
            onClick={() => {
              confirmAction("restart", undefined);
            }}
          >
            Restart all
          </button>
        </div>

        {send == undefined && (
          <div className="svc-banner">
            This data source can&apos;t publish, so the buttons won&apos;t work. Connect Foxglove to
            the robot&apos;s bridge (Open connection, Foxglove WebSocket).
          </div>
        )}
        {status == undefined ? (
          <div className="svc-empty">
            Waiting for <code>/alfie/services/status</code> from service_manager. It runs in the{" "}
            <code>foxglove</code> group (<code>alfie restart foxglove</code>).
          </div>
        ) : (
          <>
            {stale && (
              <div className="svc-banner">
                No status from service_manager for {Math.round((now - (statusAt ?? now)) / 1000)} s.
                What&apos;s shown may be out of date.
              </div>
            )}
            <table className="svc-table">
              <thead>
                <tr>
                  <th>Group</th>
                  <th>State</th>
                  <th className="c-since">Since</th>
                  <th className="num c-cpu">CPU</th>
                  <th className="num c-mem">Memory</th>
                  <th
                    className="num c-rst"
                    title="Times systemd restarted the launch after it died"
                  >
                    Restarts
                  </th>
                  <th className="c-boot">Boot</th>
                  <th />
                </tr>
              </thead>
              <tbody>
                {status.groups.map((g) => {
                  const cls = stateClass(g);
                  const busy = busyGroups.has(g.group) || busyGroups.has("*") || cls === "busy";
                  const running = g.active === "active" || g.active === "activating";
                  const live = running && g.sub !== "exited"; // init is done, not running
                  const open = logsFor === g.group;
                  return [
                    <tr key={g.group} className={`row-${cls}${open ? " open" : ""}`}>
                      <td className="c-group">
                        <div className="name">{g.group}</div>
                        <div className="desc">{g.description}</div>
                      </td>
                      <td>
                        <span className={`badge ${cls}`}>{stateLabel(g)}</span>
                      </td>
                      <td className="c-since muted">{since(g.since, nowS)}</td>
                      <td className="num c-cpu">
                        {g.cpu == undefined || !live ? "" : `${g.cpu.toFixed(0)}%`}
                      </td>
                      <td className="num c-mem">{live ? bytes(g.memory) : ""}</td>
                      <td className={`num c-rst${g.restarts > 0 ? " warn" : ""}`}>
                        {g.restarts > 0 ? g.restarts : ""}
                      </td>
                      <td className={`c-boot muted${g.boot === "enabled" ? "" : " off"}`}>
                        {g.boot === "enabled" ? "on" : g.boot === "disabled" ? "off" : g.boot}
                      </td>
                      <td className="c-act">
                        {running ? (
                          <>
                            <button
                              className="btn"
                              disabled={busy || send == undefined}
                              onClick={() => {
                                confirmAction("restart", g);
                              }}
                            >
                              Restart
                            </button>
                            <button
                              className="btn"
                              disabled={busy || g.self || send == undefined}
                              title={
                                g.self
                                  ? "Stopping foxglove would cut this panel off: `alfie stop foxglove` in a shell"
                                  : undefined
                              }
                              onClick={() => {
                                confirmAction("stop", g);
                              }}
                            >
                              Stop
                            </button>
                          </>
                        ) : (
                          <button
                            className="btn primary"
                            disabled={busy || send == undefined}
                            onClick={() => {
                              if (WARNINGS[g.group] != undefined) {
                                confirmAction("start", g);
                              } else {
                                request("start", [g.group]);
                              }
                            }}
                          >
                            Start
                          </button>
                        )}
                        <button
                          className={`btn ghost${open ? " on" : ""}`}
                          title="Recent log"
                          onClick={() => {
                            setLogs(undefined);
                            setLogsFor(open ? undefined : g.group);
                          }}
                        >
                          Log
                        </button>
                      </td>
                    </tr>,
                    open && (
                      <tr key={`${g.group}-log`} className="log-row">
                        <td colSpan={8}>
                          <LogView
                            lines={logs?.group === g.group ? logs.lines : undefined}
                            group={g.group}
                          />
                        </td>
                      </tr>
                    ),
                  ];
                })}
              </tbody>
            </table>
            <div className="svc-foot muted">
              Same as the <code>alfie</code> command on the robot (systemd/README.md). CPU is
              percent of one core.
            </div>
          </>
        )}
      </div>

      {ask && (
        <div
          className="svc-modal-bg"
          onKeyDown={(e) => {
            if (e.key === "Escape") {
              e.stopPropagation();
              setAsk(undefined);
            }
          }}
        >
          <div className="svc-modal" role="dialog" aria-modal="true">
            <h3>{ask.title}</h3>
            {ask.body
              .filter((b) => b)
              .map((b, i) => (
                <p key={i}>{b}</p>
              ))}
            <div className="svc-modal-btns">
              <button
                ref={cancelRef}
                className="btn"
                onClick={() => {
                  setAsk(undefined);
                }}
              >
                Cancel
              </button>
              <button
                ref={confirmRef}
                className={`btn ${ask.danger ? "danger" : "primary"}`}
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
        </div>
      )}

      <div className="svc-toasts">
        {toasts.map((t) => (
          <div key={t.id} className={`svc-toast${t.bad ? " bad" : ""}`}>
            {t.text}
          </div>
        ))}
      </div>
    </>
  );
}

function LogView({ lines, group }: { lines: string[] | undefined; group: string }): ReactElement {
  const ref = useRef<HTMLPreElement>(null);
  const stick = useRef(true);
  useEffect(() => {
    const el = ref.current;
    if (el && stick.current) {
      el.scrollTop = el.scrollHeight;
    }
  }, [lines]);
  return (
    <pre
      ref={ref}
      className="svc-log"
      onScroll={(e) => {
        const el = e.currentTarget;
        stick.current = el.scrollHeight - el.scrollTop - el.clientHeight < 20;
      }}
    >
      {lines == undefined
        ? `reading alfie@${group}'s log...`
        : lines.length === 0
          ? "(nothing logged)"
          : lines.join("\n")}
    </pre>
  );
}
