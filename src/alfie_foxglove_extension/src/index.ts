import { ExtensionContext } from "@foxglove/extension";

import { initEpisodeManagerPanel } from "./episodeManager/EpisodeManagerPanel";
import { initGestureEditorPanel } from "./gestureEditor/GestureEditorPanel";
import { initMapEditorPanel } from "./mapEditor/MapEditorPanel";
import { initServicesPanel } from "./services/ServicesPanel";
import { initServoToolPanel } from "./servoTool/ServoToolPanel";
import { initStatusPanel } from "./status/StatusPanel";
import { initVrPanel } from "./vr/VrPanel";

export function activate(extensionContext: ExtensionContext): void {
  extensionContext.registerPanel({ name: "Episode Manager", initPanel: initEpisodeManagerPanel });
  extensionContext.registerPanel({ name: "AlfieVR", initPanel: initVrPanel });
  extensionContext.registerPanel({ name: "Servo Tool", initPanel: initServoToolPanel });
  extensionContext.registerPanel({ name: "Gesture Editor", initPanel: initGestureEditorPanel });
  extensionContext.registerPanel({ name: "Alfie Services", initPanel: initServicesPanel });
  extensionContext.registerPanel({ name: "Map Editor", initPanel: initMapEditorPanel });
  extensionContext.registerPanel({ name: "Alfie Status", initPanel: initStatusPanel });
}
