// Foxglove glue for Alfie Services: theme, the bridge topics and the render
// handshake. The UI is in Services.tsx; the backend is service_manager
// (alfie_bringup), which runs in the robot's foxglove group.

import { Immutable, MessageEvent, PanelExtensionContext } from "@foxglove/extension";
import { ReactElement, useCallback, useEffect, useLayoutEffect, useState } from "react";
import { createRoot } from "react-dom/client";

import { Reply, Request, Services, Status } from "./Services";
import "./styles.css";
import { SERVICES_REPLY_TOPIC, SERVICES_REQUEST_TOPIC, SERVICES_STATUS_TOPIC } from "../robot";

const STRING_SCHEMA = "std_msgs/msg/String";

function parse(event: Immutable<MessageEvent>): unknown {
  try {
    return JSON.parse(String((event.message as { data?: unknown }).data));
  } catch {
    return undefined;
  }
}

function ServicesPanel({ context }: { context: PanelExtensionContext }): ReactElement {
  const [colorScheme, setColorScheme] = useState<"dark" | "light">("dark");
  const [status, setStatus] = useState<Status | undefined>();
  const [statusAt, setStatusAt] = useState<number | undefined>();
  const [replies, setReplies] = useState<Reply[]>([]);
  const [renderDone, setRenderDone] = useState<(() => void) | undefined>();
  const canPublish = context.advertise != undefined && context.publish != undefined;

  useLayoutEffect(() => {
    context.onRender = (renderState, done) => {
      if (renderState.colorScheme) {
        setColorScheme(renderState.colorScheme);
      }
      let latest: Status | undefined;
      const fresh: Reply[] = [];
      for (const event of renderState.currentFrame ?? []) {
        if (event.topic === SERVICES_STATUS_TOPIC) {
          latest = (parse(event) as Status | undefined) ?? latest;
        } else if (event.topic === SERVICES_REPLY_TOPIC) {
          const r = parse(event) as Reply | undefined;
          if (r) {
            fresh.push(r);
          }
        }
      }
      if (latest && Array.isArray(latest.groups)) {
        setStatus(latest);
        setStatusAt(Date.now());
      }
      if (fresh.length > 0) {
        setReplies(fresh);
      }
      setRenderDone(() => done);
    };
    context.watch("colorScheme");
    context.watch("currentFrame");
    context.subscribe([{ topic: SERVICES_STATUS_TOPIC }, { topic: SERVICES_REPLY_TOPIC }]);
  }, [context]);

  useEffect(() => {
    if (!canPublish) {
      return;
    }
    context.advertise?.(SERVICES_REQUEST_TOPIC, STRING_SCHEMA);
    return () => {
      context.unadvertise?.(SERVICES_REQUEST_TOPIC);
    };
  }, [context, canPublish]);

  // Foxglove waits for done() before sending the next render.
  useEffect(() => {
    renderDone?.();
  }, [renderDone]);

  const send = useCallback(
    (req: Request): boolean => {
      try {
        context.publish?.(SERVICES_REQUEST_TOPIC, { data: JSON.stringify(req) });
        return true;
      } catch {
        return false;
      }
    },
    [context],
  );

  return (
    <div className="svc" data-theme={colorScheme}>
      <Services
        status={status}
        statusAt={statusAt}
        replies={replies}
        send={canPublish ? send : undefined}
      />
    </div>
  );
}

export function initServicesPanel(context: PanelExtensionContext): () => void {
  const root = createRoot(context.panelElement);
  root.render(<ServicesPanel context={context} />);
  return () => {
    root.unmount();
  };
}
