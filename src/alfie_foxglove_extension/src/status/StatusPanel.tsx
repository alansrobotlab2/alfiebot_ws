// Foxglove glue for Alfie Status: theme, the /alfie/status subscription, the
// e-stop publisher and the render handshake. The UI is in Status.tsx; the
// backend is health_monitor (alfie_bringup), which runs in the robot's hw group.

import { Immutable, MessageEvent, PanelExtensionContext } from "@foxglove/extension";
import { ReactElement, useCallback, useEffect, useLayoutEffect, useState } from "react";
import { createRoot } from "react-dom/client";

import { Status, StatusView } from "./Status";
import "./styles.css";
import { ESTOP_TOPIC, STATUS_TOPIC } from "../robot";

const EMPTY_SCHEMA = "std_msgs/msg/Empty";

function parse(event: Immutable<MessageEvent>): Status | undefined {
  try {
    const s = JSON.parse(String((event.message as { data?: unknown }).data)) as Status;
    return Array.isArray(s.issues) && Array.isArray(s.events) ? s : undefined;
  } catch {
    return undefined;
  }
}

function StatusPanel({ context }: { context: PanelExtensionContext }): ReactElement {
  const [colorScheme, setColorScheme] = useState<"dark" | "light">("dark");
  const [status, setStatus] = useState<Status | undefined>();
  const [statusAt, setStatusAt] = useState<number | undefined>();
  const [renderDone, setRenderDone] = useState<(() => void) | undefined>();
  const canPublish = context.advertise != undefined && context.publish != undefined;

  useLayoutEffect(() => {
    context.onRender = (renderState, done) => {
      if (renderState.colorScheme) {
        setColorScheme(renderState.colorScheme);
      }
      let latest: Status | undefined;
      for (const event of renderState.currentFrame ?? []) {
        if (event.topic === STATUS_TOPIC) {
          latest = parse(event) ?? latest;
        }
      }
      if (latest) {
        setStatus(latest);
        setStatusAt(Date.now());
      }
      setRenderDone(() => done);
    };
    context.watch("colorScheme");
    context.watch("currentFrame");
    context.subscribe([{ topic: STATUS_TOPIC }]);
  }, [context]);

  // Advertised up front: a publisher made at the click could lose the stop
  // while the bridge's publisher is still being discovered.
  useEffect(() => {
    if (!canPublish) {
      return;
    }
    context.advertise?.(ESTOP_TOPIC, EMPTY_SCHEMA);
    return () => {
      context.unadvertise?.(ESTOP_TOPIC);
    };
  }, [context, canPublish]);

  // Foxglove waits for done() before sending the next render.
  useEffect(() => {
    renderDone?.();
  }, [renderDone]);

  const estop = useCallback(() => {
    try {
      context.publish?.(ESTOP_TOPIC, {});
    } catch {
      // nothing to do: the strip keeps showing the robot's real e-stop state
    }
  }, [context]);

  return (
    <div className="st" data-theme={colorScheme}>
      <StatusView status={status} statusAt={statusAt} onEstop={canPublish ? estop : undefined} />
    </div>
  );
}

export function initStatusPanel(context: PanelExtensionContext): () => void {
  const root = createRoot(context.panelElement);
  root.render(<StatusPanel context={context} />);
  return () => {
    root.unmount();
  };
}
