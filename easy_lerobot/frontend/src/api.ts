export type MirrorState =
  | "disconnected"
  | "stopped"
  | "starting"
  | "running"
  | "stopping"
  | "error";

export type RecordingState =
  | "idle"
  | "preparing"
  | "recording"
  | "reset"
  | "redo"
  | "saving"
  | "complete"
  | "error";

export type TrainingState = "idle" | "training" | "trained" | "error";

export type RecordSettings = {
  task: string;
  episodes: number;
  episodeSeconds: number;
  resetSeconds: number;
  dataset: string;
};

export type Status = {
  piConnected: boolean;
  leaderConnected: boolean;
  followerConnected: boolean;
  mirror: MirrorState;
  recording: RecordingState;
  currentEpisode: number;
  targetEpisodes: number;
  completedEpisodes: number;
  message: string;
  torqueOn: boolean;
  settings: RecordSettings;
  training: TrainingState;
  trainingStep: number;
  trainingTotalSteps: number;
  runTrials: number;
  runSuccesses: number;
};

export type DemoScenario =
  | "ready"
  | "disconnected"
  | "offline"
  | "mirror-starting"
  | "mirror-running"
  | "mirror-stopping"
  | "mirror-error"
  | "record-preparing"
  | "recording"
  | "record-reset"
  | "record-redo"
  | "record-saving"
  | "record-complete"
  | "record-error"
  | "training"
  | "trained"
  | "run";

export const DEMO_SCENARIOS: { value: DemoScenario; label: string }[] = [
  { value: "ready", label: "通常・停止中" },
  { value: "disconnected", label: "ミラー：未接続" },
  { value: "offline", label: "ラズパイと通信できない" },
  { value: "mirror-starting", label: "ミラー：開始しています" },
  { value: "mirror-running", label: "ミラー：動作中" },
  { value: "mirror-stopping", label: "ミラー：停止しています" },
  { value: "mirror-error", label: "ミラー：エラー" },
  { value: "record-preparing", label: "録画：準備中" },
  { value: "recording", label: "録画中" },
  { value: "record-reset", label: "録画：片付け中" },
  { value: "record-redo", label: "録画：撮り直し" },
  { value: "record-saving", label: "録画：保存中" },
  { value: "record-complete", label: "録画：完了" },
  { value: "record-error", label: "録画：エラー" },
  { value: "training", label: "学習中" },
  { value: "trained", label: "学習完了" },
  { value: "run", label: "実行・成功率の見本" },
];

const initialStatus: Status = {
  piConnected: true,
  leaderConnected: true,
  followerConnected: true,
  mirror: "stopped",
  recording: "idle",
  currentEpisode: 1,
  targetEpisodes: 5,
  completedEpisodes: 0,
  message: "",
  torqueOn: false,
  settings: {
    task: "Pick the red cube and put it in the box",
    episodes: 5,
    episodeSeconds: 30,
    resetSeconds: 10,
    dataset: "so101_pick_demo",
  },
  training: "idle",
  trainingStep: 0,
  trainingTotalSteps: 5000,
  runTrials: 0,
  runSuccesses: 0,
};

let status: Status = copy(initialStatus);
let selectedScenario: DemoScenario = "ready";
let mirrorTimer: ReturnType<typeof setTimeout> | undefined;
let recordingTimer: ReturnType<typeof setTimeout> | undefined;
let trainingTimer: ReturnType<typeof setInterval> | undefined;

function copy(value: Status): Status {
  return { ...value, settings: { ...value.settings } };
}

function isMirrorBusy(value: MirrorState) {
  return value === "starting" || value === "running" || value === "stopping";
}

function isRecordingBusy(value: RecordingState) {
  return ["preparing", "recording", "reset", "redo", "saving"].includes(value);
}

export async function getStatus(): Promise<Status> {
  return copy(status);
}

export function getDemoScenario(): DemoScenario {
  return selectedScenario;
}

export async function setDemoScenario(scenario: DemoScenario): Promise<void> {
  selectedScenario = scenario;
  clearTimeout(mirrorTimer);
  clearTimeout(recordingTimer);
  clearInterval(trainingTimer);
  status = copy(initialStatus);

  switch (scenario) {
    case "disconnected":
      status = { ...status, leaderConnected: false, followerConnected: false, mirror: "disconnected" };
      break;
    case "offline":
      status = { ...status, piConnected: false, leaderConnected: false, followerConnected: false, mirror: "disconnected" };
      break;
    case "mirror-starting":
      status = { ...status, mirror: "starting" };
      break;
    case "mirror-running":
      status = { ...status, mirror: "running", torqueOn: true };
      break;
    case "mirror-stopping":
      status = { ...status, mirror: "stopping", torqueOn: true };
      break;
    case "mirror-error":
      status = { ...status, mirror: "error", message: "フォロワーから応答がありません。接続を確認してください。" };
      break;
    case "record-preparing":
      status = { ...status, recording: "preparing" };
      break;
    case "recording":
      status = { ...status, recording: "recording", currentEpisode: 2, completedEpisodes: 1 };
      break;
    case "record-reset":
      status = { ...status, recording: "reset", currentEpisode: 2, completedEpisodes: 1 };
      break;
    case "record-redo":
      status = { ...status, recording: "redo", currentEpisode: 2, completedEpisodes: 1 };
      break;
    case "record-saving":
      status = { ...status, recording: "saving", currentEpisode: 5, completedEpisodes: 5 };
      break;
    case "record-complete":
      status = { ...status, recording: "complete", currentEpisode: 5, completedEpisodes: 5 };
      break;
    case "record-error":
      status = { ...status, recording: "error", message: "録画データを保存できませんでした。" };
      break;
    case "training":
      status = {
        ...status,
        recording: "complete",
        currentEpisode: 5,
        completedEpisodes: 5,
        training: "training",
        trainingStep: 2400,
      };
      break;
    case "trained":
      status = {
        ...status,
        recording: "complete",
        currentEpisode: 5,
        completedEpisodes: 5,
        training: "trained",
        trainingStep: 5000,
      };
      break;
    case "run":
      status = {
        ...status,
        recording: "complete",
        currentEpisode: 5,
        completedEpisodes: 5,
        training: "trained",
        trainingStep: 5000,
        runTrials: 8,
        runSuccesses: 6,
      };
      break;
    case "ready":
      break;
  }
}

export async function startMirror(): Promise<void> {
  if (!status.piConnected || !status.leaderConnected || !status.followerConnected) return;
  if (isRecordingBusy(status.recording) || isMirrorBusy(status.mirror)) return;
  selectedScenario = "ready";
  status = { ...status, mirror: "starting", message: "" };
  mirrorTimer = setTimeout(() => {
    if (status.mirror === "starting") status = { ...status, mirror: "running", torqueOn: true };
  }, 1000);
}

export async function stopMirror(): Promise<void> {
  if (!isMirrorBusy(status.mirror)) return;
  selectedScenario = "ready";
  clearTimeout(mirrorTimer);
  status = { ...status, mirror: "stopping" };
  mirrorTimer = setTimeout(() => {
    status = { ...status, mirror: "stopped" };
  }, 500);
}

export async function setTorque(on: boolean): Promise<void> {
  if (!status.piConnected || !status.followerConnected) return;
  if (isMirrorBusy(status.mirror) || isRecordingBusy(status.recording)) return;
  selectedScenario = "ready";
  status = { ...status, torqueOn: on };
}

export async function updateRecordSettings(settings: Partial<RecordSettings>): Promise<void> {
  selectedScenario = "ready";
  status = {
    ...status,
    settings: { ...status.settings, ...settings },
    targetEpisodes: settings.episodes ?? status.targetEpisodes,
  };
}

export async function startRecording(): Promise<void> {
  if (!status.piConnected || !status.leaderConnected || !status.followerConnected) return;
  if (isMirrorBusy(status.mirror) || isRecordingBusy(status.recording)) return;
  selectedScenario = "ready";
  status = { ...status, recording: "preparing", targetEpisodes: status.settings.episodes, message: "" };
  recordingTimer = setTimeout(() => {
    if (status.recording === "preparing") status = { ...status, recording: "recording", currentEpisode: status.completedEpisodes + 1 };
  }, 700);
}

export async function finishEpisode(): Promise<void> {
  if (!["recording", "reset", "redo"].includes(status.recording)) return;
  clearTimeout(recordingTimer);
  selectedScenario = "ready";
  status = { ...status, recording: "reset" };
  recordingTimer = setTimeout(() => {
    const completedEpisodes = Math.min(status.completedEpisodes + 1, status.targetEpisodes);
    if (completedEpisodes >= status.targetEpisodes) {
      status = { ...status, completedEpisodes, recording: "saving" };
      recordingTimer = setTimeout(() => {
        if (status.recording === "saving") status = { ...status, recording: "complete" };
      }, 700);
    } else {
      status = { ...status, completedEpisodes, currentEpisode: completedEpisodes + 1, recording: "recording" };
    }
  }, 700);
}

export async function redoEpisode(): Promise<void> {
  if (status.recording !== "recording") return;
  selectedScenario = "ready";
  clearTimeout(recordingTimer);
  status = { ...status, recording: "redo" };
  recordingTimer = setTimeout(() => {
    if (status.recording === "redo") status = { ...status, recording: "recording" };
  }, 700);
}

export async function stopRecording(): Promise<void> {
  if (!isRecordingBusy(status.recording) || status.recording === "saving") return;
  selectedScenario = "ready";
  clearTimeout(recordingTimer);
  status = { ...status, recording: "saving" };
  recordingTimer = setTimeout(() => {
    if (status.recording === "saving") status = { ...status, recording: "complete" };
  }, 700);
}

export async function startTraining(): Promise<void> {
  if (status.completedEpisodes < status.targetEpisodes || status.training === "training" || status.training === "trained") return;
  selectedScenario = "ready";
  status = { ...status, training: "training", trainingStep: 0, message: "" };
  clearInterval(trainingTimer);
  trainingTimer = setInterval(() => {
    const trainingStep = Math.min(status.trainingStep + 400, status.trainingTotalSteps);
    status = { ...status, trainingStep };
    if (trainingStep >= status.trainingTotalSteps) {
      clearInterval(trainingTimer);
      status = { ...status, training: "trained" };
    }
  }, 500);
}

export async function runPolicy(): Promise<void> {
  if (status.training !== "trained") return;
  selectedScenario = "ready";
  const runTrials = status.runTrials + 1;
  const succeeded = runTrials % 4 !== 0;
  status = { ...status, runTrials, runSuccesses: status.runSuccesses + Number(succeeded) };
}
