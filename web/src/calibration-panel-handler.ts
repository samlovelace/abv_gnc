// Drives the hand-eye calibration action (autobot_calibration) and draws an
// RGB axis triad at the detected ChArUco board's pose on the live camera
// feed, on a second overlay canvas stacked on top of ImageHandler's
// #camera-overlay (see index.html's .camera-view section) - kept separate
// so this handler never fights ImageHandler over clearing/redrawing the
// same canvas.

import type { Handler } from "./handler";
import type { RosClient } from "./ros";
import { must } from "./dom";
import type { CameraInfo, CalibrateHandEyeFeedback, CalibrateHandEyeResult, Pose } from "./messages";
import {
  CalibrateHandEyeFeedback_ACQUIRING_TARGET,
  CalibrateHandEyeFeedback_COMPUTING,
  CalibrateHandEyeFeedback_FAILED,
  CalibrateHandEyeFeedback_MOVING,
  CalibrateHandEyeFeedback_PLANNING,
  CalibrateHandEyeFeedback_SUCCEEDED,
} from "./messages";

const CAMERA_INFO_TOPIC = "/camera/camera/color/camera_info";
const CAMERA_INFO_TYPE = "sensor_msgs/msg/CameraInfo";
const ACTION_NAME = "calibration/hand_eye";
const ACTION_TYPE = "autobot_msgs/action/CalibrateHandEye";

const STATE_LABELS: Record<number, string> = {
  [CalibrateHandEyeFeedback_PLANNING]: "Planning",
  [CalibrateHandEyeFeedback_MOVING]: "Moving",
  [CalibrateHandEyeFeedback_ACQUIRING_TARGET]: "Acquiring target",
  [CalibrateHandEyeFeedback_COMPUTING]: "Computing",
  [CalibrateHandEyeFeedback_SUCCEEDED]: "Succeeded",
  [CalibrateHandEyeFeedback_FAILED]: "Failed",
};

// [x, y, z, w] -> row-major 3x3 rotation matrix. No quaternion<->matrix
// helper is exported anywhere else in this codebase (the RPY conversion in
// manip-command-panel-handler.ts is a different operation), so this is
// written fresh.
function quaternionToMatrix(q: { x: number; y: number; z: number; w: number }): number[][] {
  const { x, y, z, w } = q;
  const xx = x * x,
    yy = y * y,
    zz = z * z;
  const xy = x * y,
    xz = x * z,
    yz = y * z;
  const wx = w * x,
    wy = w * y,
    wz = w * z;

  return [
    [1 - 2 * (yy + zz), 2 * (xy - wz), 2 * (xz + wy)],
    [2 * (xy + wz), 1 - 2 * (xx + zz), 2 * (yz - wx)],
    [2 * (xz - wy), 2 * (yz + wx), 1 - 2 * (xx + yy)],
  ];
}

export class CalibrationPanelHandler implements Handler {
  #axesOverlay: HTMLCanvasElement;
  #cameraInfo?: CameraInfo;
  #stateEl: HTMLElement;
  #progressEl: HTMLElement;
  #messageEl: HTMLElement;
  #running = false;

  constructor(ros: RosClient, root: ParentNode) {
    const numSamplesInput = must<HTMLInputElement>(root, "#calibration-num-samples");
    const startBtn = must<HTMLButtonElement>(root, "#calibration-start-btn");
    this.#stateEl = must(root, "#calibration-state");
    this.#progressEl = must(root, "#calibration-progress");
    this.#messageEl = must(root, "#calibration-message");

    // The overlay canvas lives inside #panel-camera's template, not this
    // panel's own root - calibration and camera are separate panels that
    // may or may not both be enabled for a given robot.
    this.#axesOverlay = document.querySelector<HTMLCanvasElement>("#calibration-axes-overlay")!;

    ros.watch<CameraInfo>(CAMERA_INFO_TOPIC, CAMERA_INFO_TYPE, (msg) => {
      this.#cameraInfo = msg;
    });

    startBtn.addEventListener("click", () => {
      if (this.#running) return;
      this.#clearAxes();
      this.#running = true;

      const { result } = ros.sendGoal<
        { num_samples: number },
        CalibrateHandEyeFeedback,
        CalibrateHandEyeResult
      >(
        ACTION_NAME,
        ACTION_TYPE,
        {
          num_samples: Number(numSamplesInput.value),
        },
        (feedback) => this.#onFeedback(feedback),
      );

      result
        .then((res) => {
          this.#messageEl.textContent = res.message;
          this.#running = false;
        })
        .catch((err: Error) => {
          this.#messageEl.textContent = err.message;
          this.#running = false;
        });
    });
  }

  #onFeedback(feedback: CalibrateHandEyeFeedback): void {
    this.#stateEl.textContent = STATE_LABELS[feedback.state] ?? `state ${feedback.state}`;
    this.#progressEl.textContent = `${feedback.current_sample} / ${feedback.total_samples}`;
    this.#messageEl.textContent = feedback.message;

    if (feedback.state === CalibrateHandEyeFeedback_SUCCEEDED || feedback.state === CalibrateHandEyeFeedback_FAILED) {
      this.#clearAxes();
      return;
    }

    this.#drawBoardAxes(feedback.latest_board_pose_camera_frame);
  }

  #clearAxes(): void {
    const ctx = this.#axesOverlay.getContext("2d");
    ctx?.clearRect(0, 0, this.#axesOverlay.width, this.#axesOverlay.height);
  }

  // Projects the board frame's origin + unit-length axis endpoints (camera
  // frame, since that's what tag_detection publishes) through a standard
  // pinhole model and draws red/green/blue lines (X/Y/Z) on the overlay.
  #drawBoardAxes(boardPoseCamera: Pose): void {
    const info = this.#cameraInfo;
    if (!info) return;

    // An all-zero pose means "no sample acquired yet this feedback" per the
    // action definition - nothing to draw.
    const { x, y, z } = boardPoseCamera.position;
    if (x === 0 && y === 0 && z === 0) return;

    const img = document.querySelector<HTMLImageElement>("#camera");
    if (!img || !img.naturalWidth || !img.naturalHeight) return;

    const canvas = this.#axesOverlay;
    if (canvas.width !== img.naturalWidth || canvas.height !== img.naturalHeight) {
      canvas.width = img.naturalWidth;
      canvas.height = img.naturalHeight;
    }
    const ctx = canvas.getContext("2d");
    if (!ctx) return;
    ctx.clearRect(0, 0, canvas.width, canvas.height);

    const [fx, , cx, , fy, cy] = info.k;
    const project = (p: { x: number; y: number; z: number }): [number, number] | null => {
      if (p.z <= 0) return null; // behind the camera - not projectable
      return [(fx * p.x) / p.z + cx, (fy * p.y) / p.z + cy];
    };

    const rot = quaternionToMatrix(boardPoseCamera.orientation);
    const origin = { x, y, z };
    const axisLengthM = 0.05;

    const endpoint = (col: number) => ({
      x: origin.x + axisLengthM * rot[0][col],
      y: origin.y + axisLengthM * rot[1][col],
      z: origin.z + axisLengthM * rot[2][col],
    });

    const originPx = project(origin);
    if (!originPx) return;

    const axes: Array<{ col: number; color: string }> = [
      { col: 0, color: "red" },
      { col: 1, color: "lime" },
      { col: 2, color: "#4da6ff" },
    ];

    ctx.lineWidth = 3;
    for (const { col, color } of axes) {
      const endPx = project(endpoint(col));
      if (!endPx) continue;
      ctx.strokeStyle = color;
      ctx.beginPath();
      ctx.moveTo(originPx[0], originPx[1]);
      ctx.lineTo(endPx[0], endPx[1]);
      ctx.stroke();
    }
  }

  update(): void {}

  dispose(): void {
    this.#clearAxes();
  }
}
