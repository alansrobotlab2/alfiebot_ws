// Finding the robot Foxglove is connected to, for panels that talk to its web
// services directly rather than through topics.
//
// There is no extension API for the data source, so there are two routes:
//  - the web app mirrors it into its own page URL as ?ds.url=... (the desktop
//    app does not);
//  - the episode manager, servotool and gesture editor nodes advertise their
//    URLs on a latched topic each (URLS_TOPIC, SERVOTOOL_URLS_TOPIC,
//    GESTURE_EDITOR_URLS_TOPIC), which any panel can
//    subscribe to over the bridge Foxglove is already connected to.

import { Immutable, MessageEvent } from "@foxglove/extension";

/** std_msgs/String, JSON {"urls": ["http://<lan ip>:7880/", ...]}, best first. */
export const URLS_TOPIC = "/alfie/episode_manager/urls";

/** Same format, from the servotool node (alfie_tools), e.g. http://<lan ip>:7870/. */
export const SERVOTOOL_URLS_TOPIC = "/alfie/servotool/urls";

/** Same format, from the gesture_editor node (alfie_gestures), e.g. http://<lan ip>:7890/. */
export const GESTURE_EDITOR_URLS_TOPIC = "/alfie/gesture_editor/urls";

/** service_manager (alfie_bringup, foxglove group): std_msgs/String JSON. */
export const SERVICES_STATUS_TOPIC = "/alfie/services/status";
export const SERVICES_REQUEST_TOPIC = "/alfie/services/request";
export const SERVICES_REPLY_TOPIC = "/alfie/services/reply";

/** The bridge URL Foxglove is connected to (web app only), e.g. ws://192.168.50.201:8765. */
export function dataSourceUrl(): string | undefined {
  try {
    return new URL(window.location.href).searchParams.get("ds.url") ?? undefined;
  } catch {
    return undefined;
  }
}

/** A node's advertised URLs (episode manager by default) from this frame's messages, if any arrived. */
export function advertisedUrls(
  frame: Immutable<MessageEvent[]> | undefined,
  topic: string = URLS_TOPIC,
): string[] | undefined {
  let urls: string[] | undefined;
  for (const event of frame ?? []) {
    if (event.topic !== topic) {
      continue;
    }
    try {
      const data = (event.message as { data?: unknown }).data;
      const parsed = JSON.parse(String(data)) as { urls?: unknown };
      if (Array.isArray(parsed.urls)) {
        urls = parsed.urls.map(String);
      }
    } catch {
      // malformed message; keep looking
    }
  }
  return urls;
}

/** The robot's hostname: from the bridge URL when known, else the first advertised URL. */
export function robotHostname(
  bridgeUrl: string | undefined,
  urls: readonly string[] | undefined,
): string | undefined {
  for (const candidate of [bridgeUrl, urls?.[0]]) {
    if (candidate == undefined) {
      continue;
    }
    try {
      return new URL(candidate).hostname;
    } catch {
      // not a URL; try the next
    }
  }
  return undefined;
}

/** RTAB-Map's 2D grid and the map_filter node's cleaned copy of it (alfie_nav), nav_msgs/OccupancyGrid. */
export const MAP_TOPIC = "/alfie/nav/map";
export const MAP_PLANNING_TOPIC = "/alfie/nav/map_planning";
/** The guard's keepout mask (alfie_nav), nav_msgs/OccupancyGrid, 100 = keep out. */
export const KEEPOUT_MASK_TOPIC = "/alfie/nav/keepout_mask";
/** map_filter: std_msgs/String JSON state (latched), requests and replies; robot pose (PoseStamped). */
export const MAP_EDITOR_STATE_TOPIC = "/alfie/nav/map_editor/state";
export const MAP_EDITOR_REQUEST_TOPIC = "/alfie/nav/map_editor/request";
export const MAP_EDITOR_REPLY_TOPIC = "/alfie/nav/map_editor/reply";
export const MAP_EDITOR_POSE_TOPIC = "/alfie/nav/map_editor/pose";
/** The localizer (alfie_nav): does he know where he is, std_msgs/String JSON, latched. */
export const LOCALIZATION_TOPIC = "/alfie/nav/localization";

/** health_monitor (alfie_bringup, hw group): std_msgs/String JSON, latched, 1 Hz. */
export const STATUS_TOPIC = "/alfie/status";

/** command_mux's latched e-stop: std_msgs/Empty engages it; only `estop_reset` clears it. */
export const ESTOP_TOPIC = "/alfie/estop";
