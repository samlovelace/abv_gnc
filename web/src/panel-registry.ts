import type { Handler } from "./handler";
import type { RosClient } from "./ros";
import { PolicyHandler } from "./policy-handler";
import { TelemetryHandler } from "./telemetry-handler";
import { TableInteractionHandler } from "./table-interaction-handler";
import { CommandPanelHandler } from "./command-panel-handler";
import { ImageHandler } from "./image-handler";
import { ManipCommandPanel } from "./manip-command-panel-handler";
import { CalibrationPanelHandler } from "./calibration-panel-handler";

// The fixed set of panel kinds a robot's panels.json may name. Each one maps
// to exactly one <template> in index.html and one Handler class - robots
// pick a subset + order from this registry rather than supplying arbitrary
// markup, so an unknown/misspelled name degrades gracefully (see main.ts)
// instead of producing a broken layout.
export interface PanelDef {
  templateId: string;
  // Where the cloned template content gets mounted in the live document.
  mount: (content: DocumentFragment) => void;
  Handler: new (ros: RosClient, root: ParentNode) => Handler;
}

// The "main" area (topdown/telemetry/camera) sits left of the always-present
// .right-column, which holds the command panel and, below it, the policy
// selector - inserting before .right-column (rather than appending to
// .main-layout directly) keeps that column pinned to the right regardless
// of what else is enabled.
function mountInMainLayout(content: DocumentFragment): void {
  const mainLayout = document.querySelector(".main-layout")!;
  mainLayout.insertBefore(content, mainLayout.querySelector(".right-column"));
}

function mountInRightColumn(content: DocumentFragment): void {
  document.querySelector(".right-column")!.appendChild(content);
}

// manip-command-panel and calibration stack in a shared column so
// calibration fills the dead space below the (fixed-width, often
// shorter-than-its-neighbors) manip command panel instead of floating in
// its own flex row item. Created lazily on first use and left in panels.json
// order, same as .right-column's command/policy stacking.
function mountInManipColumn(content: DocumentFragment): void {
  const mainLayout = document.querySelector(".main-layout")!;
  let column = mainLayout.querySelector<HTMLElement>(".manip-column");
  if (!column) {
    column = document.createElement("div");
    column.className = "manip-column";
    mainLayout.insertBefore(column, mainLayout.querySelector(".right-column"));
  }
  column.appendChild(content);
}

export const PANEL_REGISTRY: Record<string, PanelDef> = {
  policy: {
    templateId: "panel-policy",
    mount: mountInRightColumn,
    Handler: PolicyHandler,
  },
  telemetry: {
    templateId: "panel-telemetry",
    mount: mountInMainLayout,
    Handler: TelemetryHandler,
  },
  topdown: {
    templateId: "panel-topdown",
    mount: mountInMainLayout,
    Handler: TableInteractionHandler,
  },
  command: {
    templateId: "panel-command",
    mount: mountInRightColumn,
    Handler: CommandPanelHandler,
  },
  camera: {
    templateId: "panel-camera",
    mount: mountInMainLayout,
    Handler: ImageHandler,
  },
  manipcommand: {
    templateId: "manip-command",
    mount: mountInManipColumn,
    Handler: ManipCommandPanel,
  },
  calibration: {
    templateId: "panel-calibration",
    mount: mountInManipColumn,
    Handler: CalibrationPanelHandler,
  },
};

export const DEFAULT_PANELS = [
  "telemetry",
  "topdown",
  "command",
  "policy",
  "camera",
];
