import { useCallback, useEffect, useRef, useState, type FormEvent, type ReactNode } from "react";
import { connectArm, disconnectArm, isLive, savedUrl } from "./arm";
import {
  DEMO_SCENARIOS,
  finishEpisode,
  getDemoScenario,
  getStatus,
  redoEpisode,
  runPolicy,
  setDemoScenario,
  setTorque,
  startMirror,
  startRecording,
  startTraining,
  stopMirror,
  stopRecording,
  updateRecordSettings,
  type DemoScenario,
  type MirrorState,
  type RecordingState,
  type Status,
} from "./api";

function useStatus(path: string) {
  const [status, setStatus] = useState<Status | null>(null);
  const asked = useRef(0);
  const shown = useRef(0);
  const onMirror = path === "/mirror";
  const refresh = useCallback(async () => {
    const turn = ++asked.current;
    const next = await getStatus(onMirror);
    if (turn < shown.current) return; // a slow answer must not hide a newer one
    shown.current = turn;
    setStatus(next);
  }, [onMirror]);

  useEffect(() => {
    void refresh();
    const timer = window.setInterval(() => void refresh(), 1000);
    return () => window.clearInterval(timer);
  }, [refresh]);

  return { status, refresh };
}

function usePath() {
  const [path, setPath] = useState(window.location.pathname);

  useEffect(() => {
    const onPopState = () => setPath(window.location.pathname);
    window.addEventListener("popstate", onPopState);
    return () => window.removeEventListener("popstate", onPopState);
  }, []);

  const go = useCallback((nextPath: string) => {
    window.history.pushState({}, "", nextPath);
    setPath(nextPath);
    window.scrollTo({ top: 0, behavior: "auto" });
  }, []);

  return { path, go };
}

function AppLink({ to, go, children, className = "" }: {
  to: string;
  go: (path: string) => void;
  children: ReactNode;
  className?: string;
}) {
  return <a href={to} className={className} onClick={(event) => {
    event.preventDefault();
    go(to);
  }}>{children}</a>;
}

function ArmConnection({ status, refresh }: { status: Status; refresh: () => Promise<void> }) {
  const [url, setUrl] = useState(savedUrl);
  const [password, setPassword] = useState("");
  const [busy, setBusy] = useState(false);
  const [error, setError] = useState("");
  const connect = async (event: FormEvent) => {
    event.preventDefault();
    setBusy(true);
    setError("");
    try {
      await connectArm(url, password);
      setPassword("");
      await refresh();
    } catch (reason) {
      setError(reason instanceof Error ? reason.message : String(reason));
    } finally {
      setBusy(false);
    }
  };

  if (status.live) return <section className="card arm-connection">
    <div className="section-heading"><div><p className="eyebrow">ARM</p><h2>アームの機械</h2></div>
      <span className={`status-pill ${status.piConnected ? "pill-ready" : "pill-error"}`}>{status.piConnected ? "つながっています" : "通信できません"}</span></div>
    <p className="help-copy">{savedUrl()}</p>
    <button className="button button-secondary full-width" onClick={() => { disconnectArm(); void refresh(); }}>切り離して見本に戻る</button>
  </section>;

  return <details className="card arm-connection">
    <summary>本物のアームにつなぐ</summary>
    <form onSubmit={(event) => void connect(event)}>
      <label className="field"><span>パスワード</span><input type="password" required value={password} onChange={(event) => setPassword(event.target.value)} autoComplete="current-password" /></label>
      <details className="arm-address"><summary>接続先を変える</summary>
        <label className="field"><span>アームの機械のアドレス</span><input type="text" inputMode="url" value={url} onChange={(event) => setUrl(event.target.value)} placeholder="https://" autoCapitalize="none" autoCorrect="off" /></label>
      </details>
      {busy && <p className="help-copy" role="status">ブラウザが接続の許可を求めたら「許可」を押してください。</p>}
      {error && <p className="alert-inline" role="alert">{error}</p>}
      <button className="button button-primary full-width" disabled={busy}>{busy ? "つないでいます…" : "つなぐ"}</button>
    </form>
  </details>;
}

function DemoControls({ refresh }: { refresh: () => Promise<void> }) {
  const [scenario, setScenario] = useState<DemoScenario>(() => getDemoScenario());
  useEffect(() => {
    const timer = window.setInterval(() => setScenario(getDemoScenario()), 1000);
    return () => window.clearInterval(timer);
  }, []);
  const choose = async (value: DemoScenario) => {
    setScenario(value);
    await setDemoScenario(value);
    await refresh();
  };

  if (isLive()) return null;
  return <details className="demo-controls">
    <summary>見本の状態を選ぶ</summary>
    <label htmlFor="demo-scenario">画面の見本状態</label>
    <select id="demo-scenario" value={scenario} onChange={(event) => void choose(event.target.value as DemoScenario)}>
      {DEMO_SCENARIOS.map((item) => <option key={item.value} value={item.value}>{item.label}</option>)}
    </select>
    <p>選んだ状態はこの画面内だけで動く見本です。アームには接続しません。</p>
  </details>;
}

function SampleBadge() {
  if (isLive()) return <span className="sample-badge live-badge"><span aria-hidden="true">●</span> 接続中</span>;
  return <span className="sample-badge"><span aria-hidden="true">●</span> 見本</span>;
}

function Header({ title, go, back = true }: { title: string; go: (path: string) => void; back?: boolean }) {
  return <header className="page-header">
    {back && <button className="back-button" onClick={() => go("/")}><span aria-hidden="true">←</span> 戻る</button>}
    <div className="title-line"><div><p className="eyebrow">EASY LEROBOT</p><h1>{title}</h1></div><SampleBadge /></div>
  </header>;
}

function OfflineBanner({ status }: { status: Status }) {
  if (status.piConnected) return null;
  return <div className="alert alert-error" role="alert">
    <span className="alert-icon" aria-hidden="true">!</span>
    <div><strong>ラズパイと通信できません</strong><p>{status.live ? "動いていたミラーは、数秒で自動で止まります。危ないときはアームの電源を切ってください。" : "接続が戻るまで操作は受け付けられません。画面の表示は見本です。"}</p></div>
  </div>;
}

function DeviceState({ label, connected }: { label: string; connected: boolean }) {
  return <div className="device-state">
    <span className={`state-dot ${connected ? "is-connected" : "is-disconnected"}`} aria-hidden="true" />
    <span>{label}</span>
    <strong>{connected ? "接続" : "未接続"}</strong>
  </div>;
}

function mirrorLabel(state: MirrorState) {
  const labels: Record<MirrorState, string> = {
    disconnected: "未接続",
    stopped: "停止中",
    starting: "開始しています",
    running: "動作中",
    stopping: "停止しています",
    error: "エラー",
  };
  return labels[state];
}

function recordLabel(state: RecordingState) {
  const labels: Record<RecordingState, string> = {
    idle: "開始前",
    preparing: "準備中",
    recording: "録画中",
    reset: "片付け中",
    redo: "撮り直し",
    saving: "保存中",
    complete: "完了",
    error: "エラー",
  };
  return labels[state];
}

function HomePage({ status, go, refresh }: { status: Status; go: (path: string) => void; refresh: () => Promise<void> }) {
  const ready = status.piConnected && status.leaderConnected && status.followerConnected;
  return <>
    <Header title="操作モードを選ぶ" go={go} back={false} />
    <OfflineBanner status={status} />
    <section className="card readiness-card">
      <div className="section-heading"><div><p className="eyebrow">SYSTEM STATUS</p><h2>準備状況</h2></div>
        <span className={`status-pill ${ready ? "pill-ready" : "pill-muted"}`}>{ready ? "準備OK" : "接続を確認"}</span></div>
      <div className="device-list">
        <DeviceState label="リーダー" connected={status.leaderConnected && status.piConnected} />
        <DeviceState label="フォロワー" connected={status.followerConnected && status.piConnected} />
      </div>
      <p className="help-copy">{status.live ? "2 台の接続がそろうと、ミラーを開始できます。" : "実機への接続状態は見本です。接続がそろうとミラーと録画を開始できます。"}</p>
    </section>
    <ArmConnection status={status} refresh={refresh} />

    <section className="mode-grid" aria-label="操作モード">
      <AppLink to="/mirror" go={go} className="mode-card">
        <span className="mode-icon mirror-icon" aria-hidden="true">↔</span>
        <span className="mode-content"><strong>ミラー</strong><span>リーダーの動きをフォロワーに映します。</span></span>
        <span className="card-arrow" aria-hidden="true">→</span>
      </AppLink>
      <AppLink to="/learn" go={go} className="mode-card">
        <span className="mode-icon learn-icon" aria-hidden="true">◎</span>
        <span className="mode-content"><strong>学習</strong><span>録画・学習・実行の段階を確認します。</span></span>
        <span className="card-arrow" aria-hidden="true">→</span>
      </AppLink>
    </section>

    <section className="card help-card">
      <div className="section-heading"><div><p className="eyebrow">QUICK HELP</p><h2>使い方</h2></div><span className="help-icon" aria-hidden="true">?</span></div>
      <ol className="help-list"><li>ミラーはリーダーとフォロワーを接続してから開始します。</li><li>録画はタスクの説明と回数を設定し、見本データで進み方を確認できます。</li><li>ミラーと録画は同時に動かせません。</li></ol>
    </section>
    <DemoControls refresh={refresh} />
  </>;
}

function MirrorPage({ status, go, refresh }: { status: Status; go: (path: string) => void; refresh: () => Promise<void> }) {
  const connected = status.piConnected && status.leaderConnected && status.followerConnected;
  const busy = status.mirror === "starting" || status.mirror === "running" || status.mirror === "stopping";
  const canStart = connected && !busy && !status.recordBusy && !["preparing", "recording", "reset", "redo", "saving"].includes(status.recording);
  const canStop = status.mirror === "starting" || status.mirror === "running";

  return <>
    <Header title="ミラー" go={go} />
    <OfflineBanner status={status} />
    <section className="card device-card">
      <div className="section-heading"><div><p className="eyebrow">CONNECTION</p><h2>接続状態</h2></div><span className={`status-pill ${connected ? "pill-ready" : "pill-muted"}`}>{connected ? "2台 接続" : "接続が必要"}</span></div>
      <div className="device-list"><DeviceState label="リーダー" connected={status.piConnected && status.leaderConnected} /><DeviceState label="フォロワー" connected={status.piConnected && status.followerConnected} /></div>
    </section>

    <section className="mirror-control card">
      <div className="section-heading"><div><p className="eyebrow">MIRROR CONTROL</p><h2>ミラー操作</h2></div>
        <span className={`status-pill ${status.mirror === "running" ? "pill-active" : status.mirror === "error" ? "pill-error" : "pill-muted"}`} aria-live="polite">{mirrorLabel(status.mirror)}</span></div>
      {status.mirror === "error" ? <p className="alert-inline">{status.message || "ミラーでエラーが発生しました。"}</p> :
        status.live && status.message && <p className="alert-inline" role="alert">{status.message}</p>}
      {status.recordBusy && <p className="help-copy">アームの機械で録画中です。録画が終わると開始できます。</p>}
      {status.live && !busy && <p className="help-copy">開始すると、フォロワーがリーダーの姿勢までゆっくり動きます。周りを空けてください。この画面を離れるか、スマホの画面が消えると、数秒で自動で止まります。</p>}
      {status.recording !== "idle" && status.recording !== "complete" && status.recording !== "error" && <p className="help-copy">録画中はミラーを開始できません。</p>}
      {status.mirror === "starting" && <p className="state-note" aria-live="polite"><span className="spinner" /> フォロワーへ接続しています。停止は押せます。</p>}
      {status.mirror === "stopping" && <p className="state-note" aria-live="polite"><span className="spinner" /> 停止を確認しています。</p>}
      {canStop ? <button className="button button-stop mirror-stop" onClick={async () => { await stopMirror(); await refresh(); }}><span aria-hidden="true">■</span> ミラーを停止</button> :
        <button className="button button-primary mirror-start" disabled={!canStart} onClick={async () => { await startMirror(); await refresh(); }}><span aria-hidden="true">▶</span> ミラーを開始</button>}
      {!connected && <p className="help-copy">リーダーとフォロワーの接続がそろうと開始できます。</p>}
    </section>

    <section className="card torque-card">
      <div className="torque-copy"><p className="eyebrow">FOLLOWER</p><h2>フォロワーのトルク</h2><p>ON は腕を保持します。OFF にすると腕が落ちることがあります。</p></div>
      <label className="switch-label"><span>{status.torqueOn ? "ON" : "OFF"}</span><input type="checkbox" role="switch" checked={status.torqueOn} disabled={!status.piConnected || !status.followerConnected || busy || status.recordBusy || ["preparing", "recording", "reset", "redo", "saving"].includes(status.recording)} onChange={(event) => { const on = event.currentTarget.checked; void (async () => { await setTorque(on); await refresh(); })(); }} /><span className="switch-track" aria-hidden="true" /></label>
    </section>
    <DemoControls refresh={refresh} />
  </>;
}

function LearnPage({ status, go, refresh }: { status: Status; go: (path: string) => void; refresh: () => Promise<void> }) {
  const recordDone = status.completedEpisodes >= status.targetEpisodes;
  const trainActive = status.training === "training";
  const trained = status.training === "trained";
  const rate = status.runTrials ? Math.round((status.runSuccesses / status.runTrials) * 100) : null;
  const steps = [
    { number: "01", title: "録画", copy: "動きを見せてお手本を記録します。", state: recordDone ? "完了" : "次の段階", complete: recordDone },
    { number: "02", title: "学習", copy: "録画したデータから動き方を学びます。", state: trained ? "完了" : recordDone ? trainActive ? "学習中" : "準備OK" : "ロック中", complete: trained },
    { number: "03", title: "実行", copy: "学習したモデルの成功率を確認します。", state: rate !== null ? "実行可能" : trained ? "準備OK" : "ロック中", complete: false },
  ];

  return <>
    <Header title="学習の進み具合" go={go} />
    <OfflineBanner status={status} />
    {status.live && <p className="alert-inline">学習は、まだ本物につながっていません。</p>}
    <p className="page-intro">録画 → 学習 → 実行の順に進みます。前の段階が終わると次の操作が開きます。</p>
    <div className="step-list">
      {steps.map((step, index) => <section className={`card step-card ${step.complete ? "step-complete" : ""}`} key={step.number}>
        <div className="step-top"><span className="step-number">STEP {step.number}</span><span className={`status-pill ${step.complete ? "pill-ready" : step.state === "ロック中" ? "pill-muted" : "pill-active"}`}>{step.state}</span></div>
        <h2>{step.title}</h2><p className="help-copy">{step.copy}</p>
        {index === 0 && <><div className="metric-row"><span>録画済み</span><strong>{status.completedEpisodes} / {status.targetEpisodes} 回</strong></div><progress value={Math.min(status.completedEpisodes, status.targetEpisodes)} max={Math.max(status.targetEpisodes, 1)} /></>}
        {index === 1 && <><div className="metric-row"><span>学習の進み具合</span><strong>{status.trainingStep.toLocaleString()} / {status.trainingTotalSteps.toLocaleString()} step</strong></div><progress value={status.trainingStep} max={status.trainingTotalSteps} /></>}
        {index === 2 && <div className="metric-row"><span>試行 {status.runTrials} 回</span><strong>成功率 {rate === null ? "—" : `${rate}%`}</strong></div>}
        {index === 0 ? <button className="button button-secondary full-width" onClick={() => go("/record")}>録画の画面へ</button> : index === 1 ?
          <button className="button button-primary full-width" disabled={!recordDone || trainActive || trained} onClick={async () => { await startTraining(); await refresh(); }}>{trained ? "学習済み" : trainActive ? "学習中…" : "学習を始める"}</button> :
          <button className="button button-primary full-width" disabled={!trained} onClick={async () => { await runPolicy(); await refresh(); }}>実行して結果を見る</button>}
      </section>)}
    </div>
    <p className="sample-note"><SampleBadge /> 学習ステップは step、成功率は %、録画回数は 回 で表示しています。</p>
    <DemoControls refresh={refresh} />
  </>;
}

function RecordPage({ status, go, refresh }: { status: Status; go: (path: string) => void; refresh: () => Promise<void> }) {
  const busy = ["preparing", "recording", "reset", "redo", "saving"].includes(status.recording);
  const available = !status.live && status.piConnected && status.leaderConnected && status.followerConnected;
  const setField = async <K extends keyof Status["settings"]>(key: K, value: Status["settings"][K]) => {
    await updateRecordSettings({ [key]: value });
    await refresh();
  };
  const label = status.recording === "reset" ? "次の録画へ" : "この回を終える";

  return <>
    <Header title="録画" go={go} />
    <OfflineBanner status={status} />
    {status.live && <p className="alert-inline">録画は、まだ本物につながっていません。今は開始できません。</p>}
    <section className="card record-settings">
      <div className="section-heading"><div><p className="eyebrow">RECORD SETUP</p><h2>録画の設定</h2></div><span className={`status-pill ${busy ? "pill-active" : "pill-muted"}`}>{recordLabel(status.recording)}</span></div>
      <label className="field"><span>タスクの説明</span><textarea rows={2} value={status.settings.task} disabled={busy} onChange={(event) => void setField("task", event.target.value)} placeholder="例: Pick the red cube and put it in the box" /></label>
      <div className="field-grid">
        <label className="field"><span>回数</span><input type="number" min="1" max="200" value={status.settings.episodes} disabled={busy} onChange={(event) => void setField("episodes", Number(event.target.value))} /><small>回</small></label>
        <label className="field"><span>1回の秒数</span><input type="number" min="3" max="300" value={status.settings.episodeSeconds} disabled={busy} onChange={(event) => void setField("episodeSeconds", Number(event.target.value))} /><small>秒</small></label>
        <label className="field"><span>片付けの秒数</span><input type="number" min="0" max="120" value={status.settings.resetSeconds} disabled={busy} onChange={(event) => void setField("resetSeconds", Number(event.target.value))} /><small>秒</small></label>
        <label className="field"><span>データ名</span><input type="text" value={status.settings.dataset} disabled={busy} onChange={(event) => void setField("dataset", event.target.value)} /></label>
      </div>
    </section>

    <section className="card recording-progress" aria-live="polite">
      <div className="section-heading"><div><p className="eyebrow">RECORD STATUS</p><h2>{recordLabel(status.recording)}</h2></div><span className="episode-count">{status.currentEpisode} / {status.targetEpisodes} 回目</span></div>
      {status.recording === "idle" && <p className="help-copy">設定を確認して録画を始めてください。</p>}
      {status.recording === "preparing" && <p className="state-note"><span className="spinner" /> アームとカメラを準備しています。</p>}
      {status.recording === "recording" && <p className="help-copy">リーダーを動かしてお手本を見せてください。</p>}
      {status.recording === "reset" && <p className="help-copy">物を元の位置に戻してください。準備ができたら次へ進みます。</p>}
      {status.recording === "redo" && <p className="help-copy">この回を撮り直します。</p>}
      {status.recording === "saving" && <p className="state-note"><span className="spinner" /> データを保存しています。終了操作は一時的に使えません。</p>}
      {status.recording === "complete" && <p className="success-copy">見本の録画が完了しました。保存済み {status.completedEpisodes} 回</p>}
      {status.recording === "error" && <p className="alert-inline">{status.message || "録画でエラーが発生しました。"}</p>}
      {status.recording !== "idle" && <progress value={Math.min(status.completedEpisodes, status.targetEpisodes)} max={Math.max(status.targetEpisodes, 1)} />}
      {busy && <div className="record-actions">
        <button className="button button-secondary" disabled={!['recording', 'reset', 'redo'].includes(status.recording)} onClick={async () => { await finishEpisode(); await refresh(); }}>{label} <span aria-hidden="true">→</span></button>
        <button className="button button-quiet" disabled={status.recording !== "recording"} onClick={async () => { await redoEpisode(); await refresh(); }}>撮り直す</button>
      </div>}
    </section>
    <div className="record-start-row">
      {!busy ? <button className="button button-primary record-start" disabled={!available || status.mirror === "starting" || status.mirror === "running" || status.mirror === "stopping"} onClick={async () => { await startRecording(); await refresh(); }}><span aria-hidden="true">●</span> 録画を開始</button> :
        <button className="button button-stop record-stop" disabled={status.recording === "saving"} onClick={async () => { await stopRecording(); await refresh(); }}><span aria-hidden="true">■</span> 録画を終了</button>}
    </div>
    {!available && !status.live && <p className="help-copy">リーダーとフォロワーの接続がそろうと開始できます。</p>}
    {status.mirror === "running" && <p className="help-copy">ミラー中は録画を開始できません。ミラー画面で停止してください。</p>}
    <DemoControls refresh={refresh} />
  </>;
}

export default function App() {
  const { path, go } = usePath();
  const { status, refresh } = useStatus(path);

  // Leaving the mirror screen (back button, link or the browser's back) stops the mirror it was showing.
  const previousPath = useRef(path);
  useEffect(() => {
    const left = previousPath.current === "/mirror" && path !== "/mirror";
    previousPath.current = path;
    if (left && status?.mine && (status.mirror === "starting" || status.mirror === "running")) {
      void stopMirror().then(refresh);
    }
  }, [path, status, refresh]);

  if (!status) return <main className="app-shell"><p className="loading">画面を準備しています…</p></main>;

  let page: ReactNode;
  if (path === "/mirror") page = <MirrorPage status={status} go={go} refresh={refresh} />;
  else if (path === "/learn") page = <LearnPage status={status} go={go} refresh={refresh} />;
  else if (path === "/record") page = <RecordPage status={status} go={go} refresh={refresh} />;
  else page = <HomePage status={status} go={go} refresh={refresh} />;

  return <main className="app-shell">
    <div className="topbar"><AppLink to="/" go={go} className="wordmark"><span className="brand-mark" aria-hidden="true">L</span><span>easy_lerobot</span></AppLink><span className={`demo-label ${status.live ? "live-badge" : ""}`}><span aria-hidden="true">●</span> {!status.live ? "見本データ" : status.armTest ? "模擬のアーム" : "本物のアーム"}</span></div>
    {page}
    <footer className="footer-note">{!status.live ? "SO-101 操作画面の見本 · アームやカメラには接続していません" : status.armTest ? "SO-101 操作画面 · 模擬のアームにつながっています" : "SO-101 操作画面 · 本物のアームが動きます"}</footer>
  </main>;
}
