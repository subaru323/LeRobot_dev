// Talks to easy_lerobot/arm_api.py, which runs on the machine the arms are plugged into.
// Without a connection the app shows sample data (api.ts).

export type ArmStatus = {
  leaderConnected: boolean;
  followerConnected: boolean;
  mirror: "disconnected" | "stopped" | "starting" | "running" | "stopping" | "error";
  mine: boolean;
  recordBusy: boolean;
  torqueOn: boolean;
  message: string;
  test: boolean;
};

type Connection = { url: string; password: string };

const URL_KEY = "easy_lerobot.arm_url";
const PASSWORD_KEY = "easy_lerobot.arm_password";
// The Raspberry Pi (`tailscale serve`), used when no other address was entered. Only devices in the tailnet reach it.
const DEFAULT_URL = "https://lerobot-pi.tail98a754.ts.net";
const REQUEST_TIMEOUT_MS = 3000;
const CONNECT_TIMEOUT_MS = 60000; // the browser may first ask the user to allow local connections
const STOP_TIMEOUT_MS = 10000; // the mirror gets 5 s to clean up
const TORQUE_TIMEOUT_MS = 90000; // switching on first moves the follower slowly to the leader pose

// One id per opened screen: the mirror stops when the screen that started it goes away.
const session = Array.from(crypto.getRandomValues(new Uint8Array(16)), (b) => b.toString(16).padStart(2, "0")).join("");

let connection: Connection | null = load();

function load(): Connection | null {
  const url = localStorage.getItem(URL_KEY);
  // The password is only kept until the app is closed.
  const password = sessionStorage.getItem(PASSWORD_KEY);
  return url && password ? { url, password } : null;
}

export function isLive(): boolean {
  return connection !== null;
}

export function savedUrl(): string {
  return localStorage.getItem(URL_KEY) ?? DEFAULT_URL;
}

function normalizeUrl(text: string): string {
  let url: URL;
  try {
    url = new URL(text.trim());
  } catch {
    throw new Error("アドレスは https:// から入れてください。");
  }
  const thisMachine = url.protocol === "http:" && ["localhost", "127.0.0.1"].includes(url.hostname);
  if (url.protocol !== "https:" && !thisMachine) throw new Error("アドレスは https:// から入れてください。");
  return url.origin;
}

async function request(to: Connection, path: string, init: RequestInit = {}, timeoutMs = REQUEST_TIMEOUT_MS): Promise<ArmStatus> {
  let response: Response;
  let body: ArmStatus & { message: string };
  try {
    response = await fetch(to.url + path, {
      ...init,
      cache: "no-store",
      headers: { Authorization: `Bearer ${encodeURIComponent(to.password)}`, "X-Session": session },
      signal: AbortSignal.timeout(timeoutMs),
    });
    body = await response.json();
  } catch {
    throw new Error("アームの機械と通信できません。Tailscale がオンか確認してください。");
  }
  if (!response.ok) throw new Error(body.message || "操作できませんでした。");
  return body;
}

export async function connectArm(url: string, password: string): Promise<void> {
  const next = { url: normalizeUrl(url), password };
  await request(next, "/api/status", {}, CONNECT_TIMEOUT_MS);
  localStorage.setItem(URL_KEY, next.url);
  sessionStorage.setItem(PASSWORD_KEY, password);
  connection = next;
}

export function disconnectArm(): void {
  sessionStorage.removeItem(PASSWORD_KEY);
  connection = null;
}

function current(): Connection {
  if (!connection) throw new Error("アームにつながっていません。");
  return connection;
}

/** `hold` keeps the mirror this screen started running; without it the mirror stops after a few seconds. */
export const armStatus = (hold: boolean) => request(current(), `/api/status${hold ? "?hold=1" : ""}`);
export const armStart = () => request(current(), "/api/mirror/start", { method: "POST" });
export const armStop = () => request(current(), "/api/mirror/stop", { method: "POST" }, STOP_TIMEOUT_MS);
export const armTorque = (on: boolean) =>
  request(current(), "/api/torque", { method: "POST", body: JSON.stringify({ on }) }, TORQUE_TIMEOUT_MS);
