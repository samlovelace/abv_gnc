// Manipulator analog of CommandPanelHandler (command-panel-handler.ts): a
// mode-switching panel for commanding the arm directly in Joint Position,
// Joint Velocity, Task Position or Task Velocity space, plus an always-on
// gripper slider and an Enable/Disable control (every waypoint type on
// CommandHandler is silently dropped unless arm/enable has been sent true -
// see CommandHandler::handleWaypoint/gripperPosWaypointCallback).
//
// Styled (see the .qt-* rules in style.css) to read like a native C++ Qt
// Widgets panel - QGroupBox-bordered sections, a QFormLayout-style label +
// control row shape, and plain QSpinBox/QSlider/QComboBox/QCheckBox
// equivalents - plain <input>/<select>/<fieldset> elements, no component
// library.
//
// Every axis in every mode (Joint Position/Velocity, Task Position/
// Velocity) uses the same row shape: a slider paired with a spinbox that
// mirror each other (see makeSliderSpinboxRow) - dragging the slider
// updates the spinbox and vice versa, and either one publishes a waypoint.
//
// Joint names/limits aren't known until arm/joint_limits arrives, so the
// per-joint rows (Joint Position/Velocity) are built dynamically the first
// time that topic delivers a message; Task Position/Velocity and the
// gripper row are fixed-shape and built eagerly.
//
// Joint Position and Task Position are kept synced to live telemetry
// continuously, regardless of which mode is visually active (same
// dirty-tracking idea as CommandPanelHandler's SyncedVec3Fields), so
// switching modes never reveals a stale snapshot. Joint/Task Velocity show
// the commanded value, not telemetry - there's no meaningful "live value"
// to resync them to between edits.

import type { Handler } from "./handler";
import type { RosClient } from "./ros";
import { must } from "./dom";
import type {
  Enable,
  JointLimits,
  JointPositionWaypoint,
  JointVelocityWaypoint,
  ManipHardwareState,
  ManipHardwareTelemetry,
  Pose,
  TaskPositionWaypoint,
  TaskVelocityWaypoint,
  Twist,
} from "./messages";
import { ManipHardwareState_DISABLED } from "./messages";

const ARM_ENABLE_TOPIC = "arm/enable";
const ARM_ENABLE_TYPE = "autobot_msgs/msg/Enable";

const ARM_HW_STATE_TOPIC = "arm/hardware/state";
const ARM_HW_STATE_TYPE = "autobot_msgs/msg/ManipHardwareState";

const ARM_GRIPPER_TELEM_TOPIC = "arm/hardware/gripper_telemetry";
const ARM_GRIPPER_TELEM_TYPE = "autobot_msgs/msg/ManipHardwareTelemetry";

const ARM_JOINT_LIMITS_TOPIC = "arm/joint_limits";
const ARM_JOINT_LIMITS_TYPE = "autobot_msgs/msg/JointLimits";

const ARM_JOINT_POS_WP_TOPIC = "arm/joint_position_waypoint";
const ARM_JOINT_POS_WP_TYPE = "autobot_msgs/msg/JointPositionWaypoint";

const ARM_JOINT_VEL_WP_TOPIC = "arm/joint_velocity_waypoint";
const ARM_JOINT_VEL_WP_TYPE = "autobot_msgs/msg/JointVelocityWaypoint";

const ARM_TASK_POS_WP_TOPIC = "arm/task_position_waypoint";
const ARM_TASK_POS_WP_TYPE = "autobot_msgs/msg/TaskPositionWaypoint";

const ARM_TASK_VEL_WP_TOPIC = "arm/task_velocity_waypoint";
const ARM_TASK_VEL_WP_TYPE = "autobot_msgs/msg/TaskVelocityWaypoint";

const ARM_GRIPPER_WP_TOPIC = "arm/gripper_position_waypoint";
const ARM_GRIPPER_WP_TYPE = "autobot_msgs/msg/JointPositionWaypoint";

const JOINT_TOLERANCE = 0.01; // rad
const GRIPPER_TOLERANCE = 0.002; // m
const TASK_POS_TOLERANCE = [0.005, 0.005, 0.005, 0.02, 0.02, 0.02]; // xyz (m), rpy (rad)

const JOINT_POS_STEP = 0.005; // rad, per spinbox click

const JOINT_VEL_STEP_RADPS = 0.0044; // ~0.25 deg/s, per spinbox click

const TASK_POS_LINEAR_STEP = 0.005; // m, per spinbox click
const TASK_POS_ANGULAR_STEP = 0.01; // rad, per spinbox click
// Task position has no real hardware limit (unlike joint position, which
// gets its slider range from arm/joint_limits) - these are just generous
// workspace bounds so the slider has somewhere to go.
const TASK_POS_LINEAR_RANGE_M = 1.5;
const TASK_POS_ANGULAR_RANGE_RAD = Math.PI;

const TASK_VEL_LINEAR_STEP_MPS = 0.05; // per spinbox click
const TASK_VEL_ANGULAR_STEP_RADPS = 0.0044; // ~0.25 deg/s, per spinbox click
const TASK_VEL_LINEAR_MAX_MPS = 0.5;
const TASK_VEL_ANGULAR_MAX_RADPS = 2.0;

type Axis6 = "x" | "y" | "z" | "roll" | "pitch" | "yaw";
const AXIS6: Axis6[] = ["x", "y", "z", "roll", "pitch", "yaw"];

function zeroTwist(): Twist {
  return { linear: { x: 0, y: 0, z: 0 }, angular: { x: 0, y: 0, z: 0 } };
}

// Standard ZYX (roll about x, pitch about y, yaw about z, applied
// extrinsically) Euler<->quaternion conversions - matches the convention
// KDL::Rotation::GetRPY / geometry_msgs use, so this round-trips cleanly
// with what TaskPositionWaypoint's converter (utils::toFrame) expects.
function quaternionToRPY(q: {
  x: number;
  y: number;
  z: number;
  w: number;
}): { roll: number; pitch: number; yaw: number } {
  const { x, y, z, w } = q;
  const roll = Math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y));
  const sinp = Math.max(-1, Math.min(1, 2 * (w * y - z * x)));
  const pitch = Math.asin(sinp);
  const yaw = Math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z));
  return { roll, pitch, yaw };
}

function rpyToQuaternion(
  roll: number,
  pitch: number,
  yaw: number,
): { x: number; y: number; z: number; w: number } {
  const cr = Math.cos(roll / 2);
  const sr = Math.sin(roll / 2);
  const cp = Math.cos(pitch / 2);
  const sp = Math.sin(pitch / 2);
  const cy = Math.cos(yaw / 2);
  const sy = Math.sin(yaw / 2);
  return {
    w: cr * cp * cy + sr * sp * sy,
    x: sr * cp * cy - cr * sp * sy,
    y: cr * sp * cy + sr * cp * sy,
    z: cr * cp * sy - sr * sp * cy,
  };
}

// One input element that doubles as a command input and a live readout -
// stays "dirty" (ignores incoming sync()s) from the moment the user starts
// editing until the browser's native "change" event fires (drag release for
// a range slider, blur-after-edit for a number input), then resumes
// tracking live telemetry.
class SyncedInput {
  dirty = false;
  el: HTMLInputElement;

  constructor(el: HTMLInputElement, onInput: () => void) {
    this.el = el;
    el.addEventListener("input", () => {
      this.dirty = true;
      onInput();
    });
    el.addEventListener("change", () => {
      this.dirty = false;
    });
  }

  sync(value: number, decimals = 3): void {
    if (this.dirty || document.activeElement === this.el) return;
    this.el.value = value.toFixed(decimals);
  }

  get value(): number {
    return this.el.valueAsNumber;
  }
}

function makeRow(label: string, ...controls: HTMLElement[]): HTMLElement {
  const row = document.createElement("div");
  row.className = "qt-row";
  const labelEl = document.createElement("label");
  labelEl.textContent = label;
  row.append(labelEl, ...controls);
  return row;
}

function makeSpinbox(step: number, min: number, max: number): HTMLInputElement {
  const input = document.createElement("input");
  input.type = "number";
  input.className = "qt-spinbox";
  input.min = String(min);
  input.max = String(max);
  input.step = String(step);
  input.value = "0.000";
  return input;
}

// The one row shape every axis in every mode uses: a slider and a spinbox
// that mirror each other - dragging the slider updates the spinbox and
// vice versa, and either control firing "input" calls onInput(). The
// slider is the canonical SyncedInput (telemetry sync target, for modes
// that have telemetry to sync to); the spinbox just follows it.
function makeSliderSpinboxRow(
  label: string,
  min: number,
  max: number,
  step: number,
  onInput: () => void,
): { row: HTMLElement; synced: SyncedInput; sliderEl: HTMLInputElement } {
  const slider = document.createElement("input");
  slider.type = "range";
  slider.min = String(min);
  slider.max = String(max);
  slider.step = String(step);
  slider.value = "0";

  const spinbox = makeSpinbox(step, min, max);

  const synced = new SyncedInput(slider, () => {
    spinbox.value = synced.value.toFixed(3);
    onInput();
  });

  spinbox.addEventListener("input", () => {
    // Range inputs clamp their own value to [min, max] on assignment -
    // reuse that instead of reimplementing clamping here.
    slider.value = spinbox.value;
    synced.dirty = true;
    spinbox.value = slider.valueAsNumber.toFixed(3);
    onInput();
  });

  return { row: makeRow(label, slider, spinbox), synced, sliderEl: slider };
}

export class ManipCommandPanel implements Handler {
  #ros: RosClient;

  #enableBtn: HTMLButtonElement;
  #disableBtn: HTMLButtonElement;
  #homeBtn: HTMLButtonElement;
  #deployBtn: HTMLButtonElement;
  #modeSelect: HTMLSelectElement;
  #modePanels: HTMLElement[];

  #jointPosRowsEl: HTMLElement;
  #jointVelRowsEl: HTMLElement;
  #taskPosRowsEl: HTMLElement;
  #taskVelRowsEl: HTMLElement;

  #gripperSlider: SyncedInput;
  #gripperValue: HTMLElement;
  #gripperOpen: number[] = [];
  #gripperClosed: number[] = [];

  #jointNames: string[] = [];
  #jointLower: number[] = [];
  #jointUpper: number[] = [];
  #jointVelLimit: number[] = [];
  #jointPosSliders: SyncedInput[] = [];
  #jointPosSliderEls: HTMLInputElement[] = [];
  #jointVelSliders: SyncedInput[] = [];

  #taskPos: Record<Axis6, SyncedInput>;
  #taskPosSliderEls: Record<Axis6, HTMLInputElement>;
  #taskVel: Record<Axis6, SyncedInput> | null = null;

  #latestState: ManipHardwareState | undefined;

  constructor(ros: RosClient, root: ParentNode) {
    this.#ros = ros;

    this.#enableBtn = must<HTMLButtonElement>(root, "#manip-enable-btn");
    this.#enableBtn.addEventListener("click", this.#onEnableClick);
    this.#disableBtn = must<HTMLButtonElement>(root, "#manip-disable-btn");
    this.#disableBtn.addEventListener("click", this.#onDisableClick);
    this.#homeBtn = must<HTMLButtonElement>(root, "#manip-home-btn");
    this.#homeBtn.addEventListener("click", this.#onHomeClick);
    this.#deployBtn = must<HTMLButtonElement>(root, "#manip-deploy-btn");
    this.#deployBtn.addEventListener("click", this.#onDeployClick);

    this.#modeSelect = must<HTMLSelectElement>(root, "#manip-mode-select");
    this.#modePanels = Array.from(
      root.querySelectorAll<HTMLElement>("[data-mode-panel]"),
    );
    this.#modeSelect.addEventListener("change", this.#onModeChange);
    this.#onModeChange();

    this.#jointPosRowsEl = must<HTMLElement>(root, "#joint-pos-rows");
    this.#jointVelRowsEl = must<HTMLElement>(root, "#joint-vel-rows");
    this.#taskPosRowsEl = must<HTMLElement>(root, "#task-pos-rows");
    this.#taskVelRowsEl = must<HTMLElement>(root, "#task-vel-rows");

    const { synced: taskPos, sliderEls: taskPosSliderEls } = this.#buildTaskPosRows();
    this.#taskPos = taskPos;
    this.#taskPosSliderEls = taskPosSliderEls;

    this.#gripperSlider = new SyncedInput(
      must<HTMLInputElement>(root, "#gripper-cmd"),
      this.#onGripperInput,
    );
    this.#gripperValue = must<HTMLElement>(root, "#gripper-value");

    this.#buildTaskVelRows();

    ros.watch<ManipHardwareState>(ARM_HW_STATE_TOPIC, ARM_HW_STATE_TYPE, this.#onHardwareState);
    ros.watch<ManipHardwareTelemetry>(
      ARM_GRIPPER_TELEM_TOPIC,
      ARM_GRIPPER_TELEM_TYPE,
      this.#onGripperTelemetry,
    );
    ros.watch<JointLimits>(ARM_JOINT_LIMITS_TOPIC, ARM_JOINT_LIMITS_TYPE, this.#onJointLimits);
  }

  update(): void {}

  #onModeChange = (): void => {
    const mode = this.#modeSelect.value;
    for (const panel of this.#modePanels) {
      panel.style.display = panel.dataset.modePanel === mode ? "" : "none";
    }
  };

  #onEnableClick = (): void => {
    const msg: Enable = { enabled: true };
    this.#ros.publish(ARM_ENABLE_TOPIC, ARM_ENABLE_TYPE, msg);
  };

  #onDisableClick = (): void => {
    const msg: Enable = { enabled: false };
    this.#ros.publish(ARM_ENABLE_TOPIC, ARM_ENABLE_TYPE, msg);
  };

  // TODO: neither preset is wired to a backend action yet - there is no
  // topic/service today that moves the arm to a named pose. See
  // Manipulator::sendToPose/mArmPoseMap (autobot_manip_controller) - it's
  // declared but never called and never populated from
  // ManipConfigManager::Config's deployPos/stowPos.
  #onHomeClick = (): void => {
    console.warn("Home: not wired to a backend action yet");
  };

  #onDeployClick = (): void => {
    console.warn("Deploy: not wired to a backend action yet");
  };

  #onHardwareState = (msg: ManipHardwareState): void => {
    this.#latestState = msg;

    const disabled = msg.state === ManipHardwareState_DISABLED;
    this.#enableBtn.disabled = !disabled;
    this.#disableBtn.disabled = disabled;
    this.#homeBtn.disabled = disabled;
    this.#deployBtn.disabled = disabled;

    // Full kinematic array is [base..., arm...]; ctrl/arm joints are always
    // the tail of it, same offset ManipConfigManager::Config::ctrlOffset
    // applies server-side - recovered here from the two known lengths
    // rather than needing a dedicated field on arm/joint_limits.
    const offset = Math.max(0, msg.position.length - this.#jointNames.length);
    this.#jointPosSliders.forEach((s, i) => {
      s.sync(msg.position[offset + i] ?? 0);
      if (!s.dirty) this.#jointPosSliderEls[i].value = s.el.value;
    });
    // Joint/task velocity boxes show the commanded value, not telemetry -
    // nothing to sync here.

    const rpy = quaternionToRPY(msg.task_pose.orientation);
    this.#syncTaskPos("x", msg.task_pose.position.x);
    this.#syncTaskPos("y", msg.task_pose.position.y);
    this.#syncTaskPos("z", msg.task_pose.position.z);
    this.#syncTaskPos("roll", rpy.roll);
    this.#syncTaskPos("pitch", rpy.pitch);
    this.#syncTaskPos("yaw", rpy.yaw);
  };

  #syncTaskPos(axis: Axis6, value: number): void {
    const synced = this.#taskPos[axis];
    synced.sync(value);
    if (!synced.dirty) this.#taskPosSliderEls[axis].value = synced.el.value;
  }

  #onGripperTelemetry = (msg: ManipHardwareTelemetry): void => {
    if (this.#gripperOpen.length === 0) return;
    // Slider is a 0 (closed) .. 1 (open) fraction, not a raw joint position -
    // the two gripper joints (a mimic finger pair) move in opposite
    // directions, so there's no single "position" that means the same thing
    // for both; the fraction is the only value that does.
    const span = this.#gripperOpen[0] - this.#gripperClosed[0];
    const t = span !== 0 ? (msg.position[0] - this.#gripperClosed[0]) / span : 0;
    this.#gripperSlider.sync(t);
    this.#gripperValue.textContent = (msg.position[0] ?? 0).toFixed(3);
  };

  #onJointLimits = (msg: JointLimits): void => {
    if (this.#jointNames.length === 0 && msg.joint_names.length > 0) {
      this.#jointNames = msg.joint_names;
      this.#jointLower = msg.lower;
      this.#jointUpper = msg.upper;
      this.#jointVelLimit = msg.velocity;
      this.#buildJointPosRows();
      this.#buildJointVelRows();
    }

    if (
      this.#gripperOpen.length === 0 &&
      msg.gripper_joint_names.length > 0 &&
      msg.gripper_open.length === msg.gripper_joint_names.length
    ) {
      this.#gripperOpen = msg.gripper_open;
      this.#gripperClosed = msg.gripper_closed;
      this.#gripperSlider.el.disabled = false;
    }
  };

  #buildJointPosRows(): void {
    this.#jointPosRowsEl.innerHTML = "";
    this.#jointPosSliderEls = [];
    this.#jointPosSliders = this.#jointNames.map((name, i) => {
      const lower = this.#jointLower[i] ?? -3.14;
      const upper = this.#jointUpper[i] ?? 3.14;
      const { row, synced, sliderEl } = makeSliderSpinboxRow(
        `${name}:`,
        lower,
        upper,
        JOINT_POS_STEP,
        this.#sendJointPosition,
      );
      this.#jointPosRowsEl.appendChild(row);
      this.#jointPosSliderEls.push(sliderEl);
      return synced;
    });
  }

  #buildJointVelRows(): void {
    this.#jointVelRowsEl.innerHTML = "";
    this.#jointVelSliders = this.#jointNames.map((name, i) => {
      const limit = this.#jointVelLimit[i] ?? 0;
      const { row, synced } = makeSliderSpinboxRow(
        `${name}:`,
        -limit,
        limit,
        JOINT_VEL_STEP_RADPS,
        this.#sendJointVelocity,
      );
      this.#jointVelRowsEl.appendChild(row);
      return synced;
    });
  }

  #buildTaskPosRows(): {
    synced: Record<Axis6, SyncedInput>;
    sliderEls: Record<Axis6, HTMLInputElement>;
  } {
    const labels: Record<Axis6, string> = {
      x: "x (m):",
      y: "y (m):",
      z: "z (m):",
      roll: "roll (rad):",
      pitch: "pitch (rad):",
      yaw: "yaw (rad):",
    };
    const synced: Partial<Record<Axis6, SyncedInput>> = {};
    const sliderEls: Partial<Record<Axis6, HTMLInputElement>> = {};
    for (const axis of AXIS6) {
      const isLinear = axis === "x" || axis === "y" || axis === "z";
      const step = isLinear ? TASK_POS_LINEAR_STEP : TASK_POS_ANGULAR_STEP;
      const range = isLinear ? TASK_POS_LINEAR_RANGE_M : TASK_POS_ANGULAR_RANGE_RAD;
      const { row, synced: s, sliderEl } = makeSliderSpinboxRow(
        labels[axis],
        -range,
        range,
        step,
        this.#onTaskPositionInput,
      );
      this.#taskPosRowsEl.appendChild(row);
      synced[axis] = s;
      sliderEls[axis] = sliderEl;
    }
    return {
      synced: synced as Record<Axis6, SyncedInput>,
      sliderEls: sliderEls as Record<Axis6, HTMLInputElement>,
    };
  }

  #buildTaskVelRows(): void {
    const labels: Record<Axis6, string> = {
      x: "x (m/s):",
      y: "y (m/s):",
      z: "z (m/s):",
      roll: "roll (rad/s):",
      pitch: "pitch (rad/s):",
      yaw: "yaw (rad/s):",
    };
    const synced: Partial<Record<Axis6, SyncedInput>> = {};
    for (const axis of AXIS6) {
      const isLinear = axis === "x" || axis === "y" || axis === "z";
      const step = isLinear ? TASK_VEL_LINEAR_STEP_MPS : TASK_VEL_ANGULAR_STEP_RADPS;
      const max = isLinear ? TASK_VEL_LINEAR_MAX_MPS : TASK_VEL_ANGULAR_MAX_RADPS;
      const { row, synced: s } = makeSliderSpinboxRow(
        labels[axis],
        -max,
        max,
        step,
        this.#sendTaskVelocity,
      );
      this.#taskVelRowsEl.appendChild(row);
      synced[axis] = s;
    }
    this.#taskVel = synced as Record<Axis6, SyncedInput>;
  }

  #sendJointPosition = (): void => {
    if (this.#jointPosSliders.length === 0) return;
    const msg: JointPositionWaypoint = {
      positions: this.#jointPosSliders.map((s) => s.value),
      tolerances: this.#jointPosSliders.map(() => JOINT_TOLERANCE),
    };
    this.#ros.publish(ARM_JOINT_POS_WP_TOPIC, ARM_JOINT_POS_WP_TYPE, msg);
  };

  #sendJointVelocity = (): void => {
    if (this.#jointVelSliders.length === 0) return;
    const msg: JointVelocityWaypoint = {
      velocities: this.#jointVelSliders.map((s) => s.value),
      tolerances: this.#jointVelSliders.map(() => JOINT_TOLERANCE),
    };
    this.#ros.publish(ARM_JOINT_VEL_WP_TOPIC, ARM_JOINT_VEL_WP_TYPE, msg);
  };

  #onTaskPositionInput = (): void => {
    const roll = this.#taskPos.roll.value;
    const pitch = this.#taskPos.pitch.value;
    const yaw = this.#taskPos.yaw.value;

    const pose: Pose = {
      position: {
        x: this.#taskPos.x.value,
        y: this.#taskPos.y.value,
        z: this.#taskPos.z.value,
      },
      orientation: rpyToQuaternion(roll, pitch, yaw),
    };

    const msg: TaskPositionWaypoint = {
      pose: {
        header: {
          stamp: { sec: 0, nanosec: 0 },
          frame_id: this.#latestState?.header.frame_id ?? "",
        },
        pose,
      },
      tolerance: TASK_POS_TOLERANCE,
    };
    this.#ros.publish(ARM_TASK_POS_WP_TOPIC, ARM_TASK_POS_WP_TYPE, msg);
  };

  #sendTaskVelocity = (): void => {
    if (!this.#taskVel) return;
    const goal: Twist = {
      linear: {
        x: this.#taskVel.x.value,
        y: this.#taskVel.y.value,
        z: this.#taskVel.z.value,
      },
      angular: {
        x: this.#taskVel.roll.value,
        y: this.#taskVel.pitch.value,
        z: this.#taskVel.yaw.value,
      },
    };
    const msg: TaskVelocityWaypoint = { goal, tolerance: zeroTwist() };
    this.#ros.publish(ARM_TASK_VEL_WP_TOPIC, ARM_TASK_VEL_WP_TYPE, msg);
  };

  #onGripperInput = (): void => {
    // gripperPosWaypointCallback rejects any message whose size doesn't
    // match getGripperNrJoints() exactly - every gripper joint must be sent,
    // not just the one the slider conceptually controls.
    if (this.#gripperOpen.length === 0) return;
    const t = this.#gripperSlider.value;
    const positions = this.#gripperOpen.map(
      (open, i) => this.#gripperClosed[i] + t * (open - this.#gripperClosed[i]),
    );
    const msg: JointPositionWaypoint = {
      positions,
      tolerances: positions.map(() => GRIPPER_TOLERANCE),
    };
    this.#ros.publish(ARM_GRIPPER_WP_TOPIC, ARM_GRIPPER_WP_TYPE, msg);
  };
}
