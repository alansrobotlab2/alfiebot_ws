// Foxglove glue for the Map Editor: theme, the bridge topics and the render
// handshake. The editor is in MapEditor.tsx; the backend is map_filter
// (alfie_nav, inside nav_helpers), reached over the bridge only.

import { Immutable, MessageEvent, PanelExtensionContext } from "@foxglove/extension";
import { ReactElement, useCallback, useEffect, useLayoutEffect, useState } from "react";
import { createRoot } from "react-dom/client";

import { BackendState, EditorRequest, MapEditor, Pose, Reply, Whereabouts } from "./MapEditor";
import { Grid } from "./mapedit";
import "./styles.css";
import {
  KEEPOUT_MASK_TOPIC,
  LOCALIZATION_TOPIC,
  MAP_EDITOR_POSE_TOPIC,
  MAP_EDITOR_REPLY_TOPIC,
  MAP_EDITOR_REQUEST_TOPIC,
  MAP_EDITOR_STATE_TOPIC,
  MAP_PLANNING_TOPIC,
  MAP_TOPIC,
} from "../robot";

const STRING_SCHEMA = "std_msgs/msg/String";

function parse(event: Immutable<MessageEvent>): unknown {
  try {
    return JSON.parse(String((event.message as { data?: unknown }).data));
  } catch {
    return undefined;
  }
}

type GridMsg = {
  info?: {
    resolution?: number;
    width?: number;
    height?: number;
    origin?: { position?: { x?: number; y?: number } };
  };
  data?: unknown;
};

/** nav_msgs/OccupancyGrid as the bridge delivers it (data an Int8Array, or a plain array). */
export function toGrid(message: unknown): Grid | undefined {
  const m = message as GridMsg;
  const width = m.info?.width ?? 0;
  const height = m.info?.height ?? 0;
  const resolution = m.info?.resolution ?? 0;
  if (width <= 0 || height <= 0 || resolution <= 0) {
    return undefined;
  }
  const raw = m.data;
  let data: Int8Array;
  if (raw instanceof Int8Array) {
    data = raw;
  } else if (ArrayBuffer.isView(raw)) {
    data = new Int8Array(raw.buffer, raw.byteOffset, raw.byteLength);
  } else if (Array.isArray(raw)) {
    data = Int8Array.from(raw as number[]);
  } else {
    return undefined;
  }
  if (data.length !== width * height) {
    return undefined;
  }
  return {
    data,
    width,
    height,
    resolution,
    ox: m.info?.origin?.position?.x ?? 0,
    oy: m.info?.origin?.position?.y ?? 0,
  };
}

type PoseMsg = {
  pose?: {
    position?: { x?: number; y?: number };
    orientation?: { x?: number; y?: number; z?: number; w?: number };
  };
};

function toPose(message: unknown): Pose | undefined {
  const p = (message as PoseMsg).pose;
  if (p?.position?.x == undefined || p.position.y == undefined) {
    return undefined;
  }
  const { x = 0, y = 0, z = 0, w = 1 } = p.orientation ?? {};
  return {
    x: p.position.x,
    y: p.position.y,
    yaw: Math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)),
    at: Date.now(),
  };
}

function MapEditorPanel({ context }: { context: PanelExtensionContext }): ReactElement {
  const [colorScheme, setColorScheme] = useState<"dark" | "light">("dark");
  const [raw, setRaw] = useState<Grid | undefined>();
  const [planning, setPlanning] = useState<Grid | undefined>();
  const [keepout, setKeepout] = useState<Grid | undefined>();
  const [state, setState] = useState<BackendState | undefined>();
  const [pose, setPose] = useState<Pose | undefined>();
  const [where, setWhere] = useState<Whereabouts | undefined>();
  const [replies, setReplies] = useState<Reply[]>([]);
  const [overlay, setOverlay] = useState<HTMLDivElement | null>(null);
  const [renderDone, setRenderDone] = useState<(() => void) | undefined>();
  const canPublish = context.advertise != undefined && context.publish != undefined;

  useLayoutEffect(() => {
    context.onRender = (renderState, done) => {
      if (renderState.colorScheme) {
        setColorScheme(renderState.colorScheme);
      }
      // Only the newest message of each topic in a frame counts.
      const last = new Map<string, Immutable<MessageEvent>>();
      const fresh: Reply[] = [];
      for (const event of renderState.currentFrame ?? []) {
        if (event.topic === MAP_EDITOR_REPLY_TOPIC) {
          const r = parse(event) as Reply | undefined;
          if (r) {
            fresh.push(r);
          }
        } else {
          last.set(event.topic, event);
        }
      }
      const grid = (topic: string) => {
        const e = last.get(topic);
        return e ? toGrid(e.message) : undefined;
      };
      const r = grid(MAP_TOPIC);
      if (r) {
        setRaw(r);
      }
      const p = grid(MAP_PLANNING_TOPIC);
      if (p) {
        setPlanning(p);
      }
      const k = grid(KEEPOUT_MASK_TOPIC);
      if (k) {
        setKeepout(k);
      }
      const s = last.get(MAP_EDITOR_STATE_TOPIC);
      if (s) {
        const parsed = parse(s) as BackendState | undefined;
        if (parsed && Array.isArray(parsed.edits)) {
          setState(parsed);
        }
      }
      const wh = last.get(LOCALIZATION_TOPIC);
      if (wh) {
        const parsed = parse(wh) as Whereabouts | undefined;
        if (parsed && typeof parsed.state === "string") {
          setWhere(parsed);
        }
      }
      const ps = last.get(MAP_EDITOR_POSE_TOPIC);
      if (ps) {
        const pp = toPose(ps.message);
        if (pp) {
          setPose(pp);
        }
      }
      if (fresh.length > 0) {
        setReplies(fresh);
      }
      setRenderDone(() => done);
    };
    context.watch("colorScheme");
    context.watch("currentFrame");
    context.subscribe([
      { topic: MAP_TOPIC },
      { topic: MAP_PLANNING_TOPIC },
      { topic: MAP_EDITOR_STATE_TOPIC },
      { topic: MAP_EDITOR_REPLY_TOPIC },
      { topic: MAP_EDITOR_POSE_TOPIC },
      { topic: KEEPOUT_MASK_TOPIC },
      { topic: LOCALIZATION_TOPIC },
    ]);
  }, [context]);

  useEffect(() => {
    if (!canPublish) {
      return;
    }
    context.advertise?.(MAP_EDITOR_REQUEST_TOPIC, STRING_SCHEMA);
    return () => {
      context.unadvertise?.(MAP_EDITOR_REQUEST_TOPIC);
    };
  }, [context, canPublish]);

  // Foxglove waits for done() before sending the next render.
  useEffect(() => {
    renderDone?.();
  }, [renderDone]);

  const send = useCallback(
    (req: EditorRequest): boolean => {
      try {
        context.publish?.(MAP_EDITOR_REQUEST_TOPIC, { data: JSON.stringify(req) });
        return true;
      } catch {
        return false;
      }
    },
    [context],
  );

  return (
    <div className="mapedit" data-theme={colorScheme}>
      {overlay && (
        <MapEditor
          raw={raw}
          planning={planning}
          keepout={keepout}
          state={state}
          pose={pose}
          where={where}
          replies={replies}
          send={canPublish ? send : undefined}
          overlay={overlay}
        />
      )}
      <div className="me-overlay" ref={setOverlay} />
    </div>
  );
}

export function initMapEditorPanel(context: PanelExtensionContext): () => void {
  const root = createRoot(context.panelElement);
  root.render(<MapEditorPanel context={context} />);
  return () => {
    root.unmount();
  };
}
