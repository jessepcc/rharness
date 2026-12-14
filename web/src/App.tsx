import { useEffect, useRef, useState } from 'react';
import type { CSSProperties, ReactNode } from 'react';
import {
  Activity, ArrowDown, ArrowLeft, ArrowRight, ArrowUp, Box, Camera, Check, ChevronDown, Circle,
  CircleAlert, Command, Cpu, Download, GitBranch, Hand, Layers3, Maximize, Play, Plug,
  Radio, Radar, Square, Terminal, VideoOff, X,
} from 'lucide-react';
import {
  demoGoal, demoTasks, displayName, post, robotName, taskLayers, taskName, useRuntime,
} from './runtime';
import type { Robot, Run, RuntimeEvent, RuntimeState, Task } from './runtime';

type Action = (path: string, body?: object) => void;
type ControlProps = { perform: Action; disabled: boolean };

function Dot({ tone = 'neutral' }: { tone?: string }) {
  return <span className={`dot ${tone}`} aria-hidden="true" />;
}

function Badge({ children, tone = 'neutral' }: { children: ReactNode; tone?: string }) {
  return <span className={`badge ${tone}`}><Dot tone={tone} />{children}</span>;
}

function PanelTitle({ icon, title, children }: { icon: ReactNode; title: string; children?: ReactNode }) {
  return (
    <header className="panel-header">
      <div className="panel-heading"><span className="panel-icon">{icon}</span><h2>{title}</h2></div>
      {children}
    </header>
  );
}

function RobotIcon({ id, size = 16 }: { id: string; size?: number }) {
  return id === 'vacuum_01' ? <Radar size={size} /> : <Box size={size} />;
}

function CameraImage({ url, alt }: { url: string; alt: string }) {
  const [failed, setFailed] = useState(false);
  const [loaded, setLoaded] = useState(false);
  const attempt = useRef(0);

  useEffect(() => {
    if (!failed) return;
    const retry = window.setTimeout(() => {
      attempt.current += 1;
      setFailed(false);
    }, 2500);
    return () => window.clearTimeout(retry);
  }, [failed]);

  return (
    <>
      {(!loaded || failed) && (
        <span className="feed-placeholder"><VideoOff size={20} /><span>{failed ? 'Reconnecting to camera' : 'Connecting to camera'}</span></span>
      )}
      {!failed && (
        <img
          className="camera-image"
          src={attempt.current ? `${url}?retry=${attempt.current}` : url}
          alt={alt}
          onLoad={() => setLoaded(true)}
          onError={() => { setLoaded(false); setFailed(true); }}
        />
      )}
    </>
  );
}

function ExpandedFeed({ url, label, close }: { url: string; label: string; close: () => void }) {
  const dialog = useRef<HTMLDialogElement>(null);
  useEffect(() => {
    const element = dialog.current;
    element?.showModal();
    return () => element?.close();
  }, []);

  return (
    <dialog ref={dialog} className="feed-dialog" onCancel={close} aria-label={label}>
      <header><h2>{label}</h2><button className="icon-button" type="button" onClick={close} aria-label="Close expanded camera"><X size={20} /></button></header>
      <div className="feed-frame"><CameraImage url={url} alt={label} /></div>
    </dialog>
  );
}

function Feed({ robot, camera }: { robot: Robot; camera: string }) {
  const [expanded, setExpanded] = useState(false);
  const url = `/api/cameras/${encodeURIComponent(robot.id)}/${encodeURIComponent(camera)}/stream`;
  const cameraName = camera === 'camera_3p' ? 'Third-person camera' : displayName(camera);
  const label = `${robotName(robot.id)} · ${cameraName}`;

  return (
    <figure className="feed">
      <div className="feed-frame">
        {robot.online && !expanded && <CameraImage url={url} alt={label} />}
        {!robot.online && <span className="feed-placeholder"><VideoOff size={20} />Camera offline</span>}
        {expanded && <span className="feed-placeholder"><Maximize size={20} />Camera expanded</span>}
        {robot.online && (
          <button className="expand-button" type="button" onClick={() => setExpanded(true)} aria-label={`Expand ${label}`}>
            <Maximize size={16} />
          </button>
        )}
      </div>
      <figcaption>
        <span className="feed-label"><RobotIcon id={robot.id} /> <span><strong>{robotName(robot.id)}</strong><small>{cameraName}</small></span></span>
        <code>{robot.id}</code>
      </figcaption>
      {expanded && <ExpandedFeed url={url} label={label} close={() => setExpanded(false)} />}
    </figure>
  );
}

function Cameras({ state }: { state?: RuntimeState }) {
  const feeds = state?.robots.flatMap((robot) => robot.cameras.map((camera) => ({ robot, camera }))) ?? [];
  const online = feeds.filter(({ robot }) => robot.online).length;
  return (
    <section className="panel cameras" aria-label="Camera feeds">
      <PanelTitle icon={<Camera size={17} />} title="Camera feeds">
        {state && <Badge tone={online ? 'positive' : 'neutral'}>{online} online</Badge>}
      </PanelTitle>
      <div className="feeds">
        {feeds.map(({ robot, camera }) => <Feed key={`${robot.id}/${camera}`} robot={robot} camera={camera} />)}
        {!feeds.length && <div className="empty"><VideoOff size={22} />{state ? 'No cameras registered' : 'Waiting for camera feeds…'}</div>}
      </div>
    </section>
  );
}

const taskStatus: Record<Task['status'], { title: string; tone: string }> = {
  queued: { title: 'Queued', tone: 'neutral' },
  running: { title: 'Running', tone: 'positive' },
  cancelling: { title: 'Cancelling', tone: 'warning' },
  cancelled: { title: 'Cancelled', tone: 'neutral' },
  blocked: { title: 'Blocked', tone: 'warning' },
  failed: { title: 'Failed', tone: 'negative' },
  succeeded: { title: 'Succeeded', tone: 'positive' },
  timed_out: { title: 'Timed out', tone: 'negative' },
};

const runStatus: Record<Run['status'], { title: string; tone: string }> = {
  running: { title: 'In progress', tone: 'positive' },
  succeeded: { title: 'Completed', tone: 'positive' },
  failed: { title: 'Failed', tone: 'negative' },
  cancelled: { title: 'Cancelled', tone: 'neutral' },
};

function ProgressBar({ progress, label }: { progress: number; label: string }) {
  const percentage = Math.round(Math.min(1, Math.max(0, progress)) * 100);
  return (
    <div className="progress-bar" role="progressbar" aria-label={label} aria-valuemin={0} aria-valuemax={100} aria-valuenow={percentage}>
      <span style={{ width: `${percentage}%` }} />
    </div>
  );
}

function resultLink(uri: string | null) {
  if (!uri) return null;
  try {
    const url = new URL(uri, window.location.href);
    return (url.protocol === 'https:' || url.protocol === 'http:') && url.origin === window.location.origin ? url.href : null;
  } catch {
    return null;
  }
}

function TaskCard({ task, tasks, run, disabled, perform }: { task: Task; tasks: Task[]; run?: Run } & ControlProps) {
  const status = taskStatus[task.status];
  const name = taskName(task);
  const dependencies = task.depends_on.map((id) => {
    const dependency = tasks.find((candidate) => candidate.id === id);
    return dependency ? taskName(dependency) : id;
  });
  const active = task.status === 'running' || task.status === 'cancelling';
  const canCancel = run?.status === 'running' && (task.status === 'running' || task.status === 'queued');
  const result = resultLink(task.image_uri);

  return (
    <article className={`task-card ${task.status}`}>
      <div className="task-title-row">
        <h3>{name}</h3>
        {canCancel && run && (
          <button className="icon-button cancel-task" type="button" disabled={disabled} onClick={() => perform(`/api/runs/${encodeURIComponent(run.id)}/tasks/${encodeURIComponent(task.id)}/cancel`)} aria-label={`Cancel task: ${name}`} title={`Cancel ${name}`}>
            <X size={13} />
          </button>
        )}
      </div>
      <div className="task-meta">
        <code>{task.robot}</code>
        {run && (
          <span className={`task-state ${status.tone}`}>
            {task.status === 'succeeded' ? <Check size={12} /> : <Dot tone={status.tone} />}
            {status.title}
          </span>
        )}
      </div>
      {dependencies.length > 0 && <div className="dependencies"><GitBranch size={12} /><span>After {dependencies.join(' + ')}</span></div>}
      {active && <div className="task-progress"><ProgressBar progress={task.progress} label={`${name} progress`} /><span>{Math.round(task.progress * 100)}%</span></div>}
      {task.message && task.status !== 'queued' && <p className="task-message">{task.message}</p>}
      {result && <a className="task-result" href={result} target="_blank" rel="noreferrer">View result</a>}
    </article>
  );
}

type MissionProps = ControlProps & {
  state?: RuntimeState;
  run?: Run;
  selected: string;
  chooseRun: (id: string) => void;
  showDemo: boolean;
};

function Mission({ state, run, selected, chooseRun, showDemo, perform, disabled }: MissionProps) {
  const runs = state?.runs ?? [];
  const tasks = run?.tasks ?? (showDemo ? demoTasks : []);
  const layers = taskLayers(tasks);
  const joined = layers.length === 2 && layers[0].length === 2 && layers[1].length === 1 && layers[1][0].depends_on.length === 2 && layers[1][0].depends_on.every((id) => layers[0].some((task) => task.id === id));
  const progress = run && tasks.length ? tasks.reduce((sum, task) => sum + task.progress, 0) / tasks.length : 0;
  const status = run ? runStatus[run.status] : { title: 'Idle', tone: 'neutral' };

  return (
    <section className="panel mission" aria-label="Mission plan">
      <PanelTitle icon={<GitBranch size={17} />} title="Mission plan">
        {state && <Badge tone={status.tone}>{status.title}</Badge>}
      </PanelTitle>
      <div className="mission-body">
        {runs.length > 1 && (
          <label className="select-wrap run-picker">
            <span className="sr-only">Select a mission run</span>
            <select value={runs.some(({ id }) => id === selected) ? selected : ''} onChange={(event) => chooseRun(event.target.value)}>
              <option value="">Latest run</option>
              {runs.slice(0, -1).reverse().map((candidate) => (
                <option key={candidate.id} value={candidate.id}>{candidate.goal} · {runStatus[candidate.status].title} · {candidate.id.slice(0, 7)}</option>
              ))}
            </select>
            <ChevronDown size={14} aria-hidden="true" />
          </label>
        )}
        {tasks.length > 0 ? (
          <>
            <div className="mission-intro">
              <p className="small-label">{run ? 'Mission goal' : 'Demo goal'}</p>
              <h3>{run?.goal ?? demoGoal}</h3>
              {run && (
                <div className="mission-progress">
                  <div><span>{tasks.filter((task) => task.status === 'succeeded').length} of {tasks.length} tasks completed</span><span>{Math.round(progress * 100)}%</span></div>
                  <ProgressBar progress={progress} label="Mission progress" />
                </div>
              )}
            </div>
            <div className={joined ? 'task-layers joined' : 'task-layers'}>
              {layers.map((layer, index) => (
                <div key={layer.map(({ id }) => id).join('/')}>
                  {joined && index > 0 && <div className="branch" aria-hidden="true"><span /><span /></div>}
                  <div className="task-layer" style={{ '--task-columns': Math.min(layer.length, 2) } as CSSProperties}>
                    {layer.map((task) => <TaskCard key={task.id} task={task} tasks={tasks} run={run} disabled={disabled} perform={perform} />)}
                  </div>
                </div>
              ))}
            </div>
          </>
        ) : (
          <div className="empty"><GitBranch size={22} />{state ? 'No mission submitted' : 'Waiting for mission state…'}</div>
        )}
      </div>
    </section>
  );
}

function TelemetryValue({ value, unit }: { value: number | undefined; unit: string }) {
  return value !== undefined && Number.isFinite(value) ? <>{value.toFixed(2)} <small>{unit}</small></> : <>—</>;
}

function ArmControls({ robot, running, disabled, perform }: { robot: Robot; running: boolean } & ControlProps) {
  const base = `/api/robots/${encodeURIComponent(robot.id)}`;
  const manual = robot.mode === 'teleop';
  const movement = [
    { name: 'Move leader forward', icon: ArrowUp, dx: 0, dy: 0.05 },
    { name: 'Move leader left', icon: ArrowLeft, dx: -0.05, dy: 0 },
    { name: 'Move leader back', icon: ArrowDown, dx: 0, dy: -0.05 },
    { name: 'Move leader right', icon: ArrowRight, dx: 0.05, dy: 0 },
  ];

  return (
    <div className="arm-controls">
      <div className="control-buttons">
        <button className={manual ? 'button resume' : 'button secondary'} type="button" disabled={disabled} onClick={() => perform(`${base}/mode`, { mode: manual ? 'autonomous' : 'teleop' })}>
          {manual ? <Play size={14} /> : <Hand size={14} />} {manual ? 'Resume autonomy' : 'Take over'}
        </button>
        <button className={robot.recording ? 'button recording' : 'button secondary'} type="button" disabled={disabled || !manual} title={manual ? undefined : 'Take over to start recording'} onClick={() => perform(`${base}/record`, { enabled: !robot.recording })}>
          {robot.recording ? <Square size={12} /> : <Circle size={13} />} {robot.recording ? 'Stop recording' : 'Record'}
        </button>
        {running && !manual && (
          <button className="button secondary" type="button" disabled={disabled} onClick={() => perform(`${base}/fault`)} title="Fail the simulated arm action to test dependency handling">
            <CircleAlert size={14} /> Simulate fault
          </button>
        )}
        {robot.samples > 0 && (
          <a className="button secondary download" href={`${base}/recording`} download title="Download recording" aria-label="Download recording"><Download size={14} /></a>
        )}
      </div>
      {manual && (
        <div className="leader-controls">
          <span>Leader motion <small>0.05 m per step</small></span>
          <div className="motion-buttons">
            {movement.map(({ name, icon: Icon, dx, dy }) => (
              <button key={name} className="button secondary" type="button" disabled={disabled} title={name} aria-label={name} onClick={() => perform(`${base}/leader`, { dx, dy })}><Icon size={15} /></button>
            ))}
            {[true, false].map((grip) => (
              <button key={String(grip)} className="button secondary" type="button" disabled={disabled} onClick={() => perform(`${base}/leader`, { dx: 0, dy: 0, grip })}>{grip ? 'Close grip' : 'Open grip'}</button>
            ))}
          </div>
        </div>
      )}
      {(robot.recording || robot.samples > 0) && <div className="sample-count"><Dot tone={robot.recording ? 'negative' : 'neutral'} />{robot.samples} {robot.samples === 1 ? 'sample' : 'samples'}{robot.recording ? ' recorded' : ' saved'}</div>}
    </div>
  );
}

function RobotCard({ robot, sim, running, quarantined, disabled, perform }: { robot: Robot; sim: boolean; running: boolean; quarantined: boolean } & ControlProps) {
  const axes = ['X', 'Y', 'Yaw'];
  const joints = Object.entries(robot.joints);

  return (
    <article className="robot-card">
      <div className="robot-card-header">
        <span className="robot-icon"><RobotIcon id={robot.id} size={19} /></span>
        <div><h3>{robotName(robot.id)}</h3><code>{robot.id}</code></div>
        <Badge tone={quarantined ? 'negative' : robot.online ? 'positive' : 'neutral'}>{quarantined ? 'Quarantined' : robot.online ? 'Online' : 'Offline'}</Badge>
      </div>
      <dl className="robot-facts">
        <div><dt>Mode</dt><dd className={robot.mode === 'teleop' ? 'manual-value' : ''}>{robot.mode === 'teleop' ? 'Human control' : 'Autonomous'}</dd></div>
        <div><dt>Policy</dt><dd>{robot.policy || '—'}</dd></div>
        <div><dt>Hardware</dt><dd>{robot.hardware || '—'}</dd></div>
      </dl>
      <div className="pose">
        {axes.map((axis, index) => (
          <div key={axis}><span>{axis}</span><strong><TelemetryValue value={robot.pose[index]} unit={index === 2 ? 'rad' : 'm'} /></strong></div>
        ))}
      </div>
      {joints.length > 0 && (
        <details className="joint-details">
          <summary>Joint positions <span>{joints.length} <ChevronDown size={14} /></span></summary>
          <dl>{joints.map(([joint, value]) => <div key={joint}><dt>{displayName(joint)}</dt><dd>{Number.isFinite(value) ? value.toFixed(3) : '—'}</dd></div>)}</dl>
        </details>
      )}
      {robot.skills.length > 0 && (
        <details className="joint-details skills-details">
          <summary>Robot skills <span>{robot.skills.length} <ChevronDown size={14} /></span></summary>
          <ul>{robot.skills.map((skill) => <li key={skill.name}><code>{skill.name}</code><span>{skill.description}</span></li>)}</ul>
        </details>
      )}
      {sim && robot.id === 'arm_01' && <ArmControls robot={robot} running={running} perform={perform} disabled={disabled || !robot.online || quarantined} />}
    </article>
  );
}

function Fleet({ state, disabled, perform }: { state?: RuntimeState } & ControlProps) {
  const robots = state?.robots ?? [];
  const online = robots.filter((robot) => robot.online).length;
  return (
    <section className="panel fleet" aria-label="S1 robot controllers" id="fleet">
      <PanelTitle icon={<Activity size={17} />} title="Robot controllers">
        <span className="panel-meta">{state && <span className="online-count">{online} / {robots.length} online</span>}<span className="system-label">S1</span></span>
      </PanelTitle>
      <div className="robot-grid">
        {robots.map((robot) => <RobotCard key={robot.id} robot={robot} running={!!state?.runs.some(run => run.tasks.some(task => task.robot === robot.id && task.status === 'running'))} sim={state?.backend === 'sim'} quarantined={Boolean(state?.quarantine?.[robot.id])} disabled={disabled} perform={perform} />)}
        {!robots.length && <div className="empty"><Plug size={22} />{state ? 'No robot controllers registered' : 'Waiting for robot controllers…'}</div>}
      </div>
    </section>
  );
}

function Zones({ state }: { state?: RuntimeState }) {
  const zones = new Set<string>();
  state?.robots.forEach((robot) => robot.skills.forEach((skill) => {
    skill.zones.forEach((zone) => zones.add(zone));
    if (!skill.zone_param) return;
    skill.params_schema.properties?.[skill.zone_param]?.enum?.forEach((value) => {
      if (typeof value === 'string') zones.add(value);
    });
  }));
  state?.runs.forEach((run) => run.tasks.forEach((task) => task.zones.forEach((zone) => zones.add(zone))));
  Object.keys(state?.locks ?? {}).forEach((zone) => zones.add(zone));

  return (
    <section className="panel zones" aria-label="Shared-zone ownership">
      <PanelTitle icon={<Layers3 size={17} />} title="Shared zones" />
      <ul className="zone-list">
        {[...zones].map((zone) => {
          const owner = state?.locks[zone];
          return <li key={zone}><span><span className="zone-mark" aria-hidden="true" />{displayName(zone)}</span>{owner ? <Badge tone={state?.quarantine?.[owner] ? 'negative' : 'warning'}>{owner}</Badge> : <Badge>Available</Badge>}</li>;
        })}
        {zones.size === 0 && <li className="list-placeholder">{state ? 'No shared zones configured' : 'Waiting for zone state…'}</li>}
      </ul>
    </section>
  );
}

function Runtime({ state }: { state?: RuntimeState }) {
  return (
    <section className="panel runtime" aria-label="S2 planning runtime" id="runtime">
      <PanelTitle icon={<Cpu size={17} />} title="Planning runtime"><span className="system-label">S2</span></PanelTitle>
      {state ? (
        <dl className="runtime-facts">
          <div><dt>Agent / model</dt><dd><code>{state.agent.name}</code></dd></div>
          <div><dt>Tools</dt><dd className="chips">{state.agent.tools.length ? state.agent.tools.map((tool) => <code key={tool}>{tool}</code>) : 'None registered'}</dd></div>
          <div><dt>Namespaces</dt><dd className="chips">{state.agent.namespaces.length ? state.agent.namespaces.map((namespace) => <code key={namespace}>{namespace}</code>) : 'None registered'}</dd></div>
        </dl>
      ) : <div className="empty compact"><Cpu size={22} />Waiting for planning runtime…</div>}
    </section>
  );
}

const eventTones: Record<string, string> = { mission: 'positive', task: 'blue', safety: 'warning', mode: 'warning', robot: 'positive', tool: 'blue' };
const eventTime = new Intl.DateTimeFormat(undefined, { hour: '2-digit', minute: '2-digit', second: '2-digit', hour12: false });

function EventTrace({ events }: { events?: RuntimeEvent[] }) {
  const [filter, setFilter] = useState('');
  const [limit, setLimit] = useState(10);
  const categories = [...new Set(events?.map((event) => event.kind))].sort();
  const activeFilter = categories.includes(filter) ? filter : '';
  const filtered = events?.filter((event) => !activeFilter || event.kind === activeFilter) ?? [];
  const rows = filtered.slice(-limit).reverse();

  return (
    <section className="panel trace" id="events" aria-label="Event trace">
      <PanelTitle icon={<Terminal size={17} />} title="Event trace">
        {categories.length > 0 && (
          <label className="select-wrap">
            <span className="sr-only">Filter events by category</span>
            <select value={activeFilter} onChange={(event) => { setFilter(event.target.value); setLimit(10); }}>
              <option value="">All events</option>
              {categories.map((kind) => <option key={kind} value={kind}>{displayName(kind)}</option>)}
            </select>
            <ChevronDown size={14} aria-hidden="true" />
          </label>
        )}
      </PanelTitle>
      {rows.length ? (
        <div className="table-scroll">
          <table>
            <thead><tr><th scope="col">Time</th><th scope="col">Source</th><th scope="col">Event</th></tr></thead>
            <tbody>
              {rows.map((event) => (
                <tr key={event.seq}>
                  <td><time dateTime={event.at} title={new Date(event.at).toLocaleString()}>{eventTime.format(new Date(event.at))}</time></td>
                  <td><span className={`event-kind ${eventTones[event.kind] ?? 'neutral'}`}><Dot tone={eventTones[event.kind] ?? 'neutral'} />{displayName(event.kind)}</span></td>
                  <td>{event.message}</td>
                </tr>
              ))}
            </tbody>
          </table>
        </div>
      ) : <div className="empty compact"><Terminal size={22} />{events ? 'No events to display' : 'Waiting for event trace…'}</div>}
      {filtered.length > limit && <div className="trace-footer"><button className="button secondary" type="button" onClick={() => setLimit((current) => current + 20)}>Show older events <ChevronDown size={14} /></button></div>}
    </section>
  );
}

export default function App() {
  const { state, connection } = useRuntime();
  const [section, setSection] = useState(window.location.hash || '#overview');
  const [selectedRun, setSelectedRun] = useState('');
  const [pending, setPending] = useState(false);
  const [error, setError] = useState('');
  const requestInFlight = useRef(false);
  const run = state?.runs.find(({ id }) => id === selectedRun) ?? state?.runs.at(-1);
  const active = state?.runs.some(({ status }) => status === 'running');
  const manual = state?.robots.some((robot) => robot.mode === 'teleop');
  const quarantine = Object.entries(state?.quarantine ?? {});
  const demoReady = ['arm_01', 'vacuum_01'].every((id) => state?.robots.some((robot) => robot.id === id && robot.online && robot.hardware === 'MuJoCo' && !state.quarantine?.[id]));
  const showDemo = state?.backend === 'sim' || (state?.backend === 'ros' && demoReady);
  const disabled = pending || connection === 'offline' || connection === 'connecting';
  const connectionLabel = { connecting: 'Connecting', live: 'Connected', polling: 'Polling', offline: 'Disconnected' }[connection];

  useEffect(() => {
    const syncHash = () => setSection(window.location.hash || '#overview');
    window.addEventListener('hashchange', syncHash);
    return () => window.removeEventListener('hashchange', syncHash);
  }, []);

  const perform: Action = async (path, body) => {
    if (requestInFlight.current) return;
    requestInFlight.current = true;
    setPending(true);
    setError('');
    try {
      await post(path, body);
    } catch (failure) {
      setError(failure instanceof Error ? failure.message : 'Command failed');
    } finally {
      requestInFlight.current = false;
      setPending(false);
    }
  };

  return (
    <>
      <header className="topbar">
        <div className="topbar-inner">
          <a className="brand" href="#overview"><img src="/mark.svg" width="34" height="34" alt="" /><span>rharness</span></a>
          <nav aria-label="Console sections">
            <a href="#overview" aria-current={section === '#overview' ? 'location' : undefined}>Overview</a>
            <a href="#fleet" aria-current={section === '#fleet' ? 'location' : undefined}>Controllers</a>
            <a href="#events" aria-current={section === '#events' ? 'location' : undefined}>Event trace</a>
          </nav>
          <div className="topbar-status">
            {state && <span className="environment"><Box size={14} />{state.backend === 'sim' ? 'Simulation' : 'ROS 2'}</span>}
            <span className="connection" role="status"><Dot tone={connection === 'live' ? 'positive' : connection === 'offline' ? 'negative' : 'warning'} />{connectionLabel}</span>
          </div>
        </div>
      </header>
      <main className="page" id="overview">
        <div className="page-heading">
          <div>
            <p className="workspace-label"><Command size={14} /> {state?.backend === 'ros' ? 'ROS 2 workcell' : 'Simulation workcell'}</p>
            <h1>Robot operations</h1>
          </div>
          <div className="page-actions">
            {run?.status === 'running' && <button className="button danger" type="button" disabled={disabled} onClick={() => perform(`/api/runs/${encodeURIComponent(run.id)}/cancel`)}><Square size={14} /> Cancel mission</button>}
            {showDemo && (
              <button className="button primary" type="button" disabled={disabled || active || manual || !demoReady} title={manual ? 'Resume autonomy before starting the demo' : undefined} onClick={() => { setSelectedRun(''); perform('/api/demo'); }}>
                <Play size={15} /> Start demo
              </button>
            )}
          </div>
        </div>
        {connection === 'offline' && <div className="connection-notice" role="status"><Radio size={16} /> Runtime disconnected. Retrying connection…</div>}
        {quarantine.length > 0 && (
          <div className="quarantine-notice" role="status">
            <CircleAlert size={18} />
            <div><strong>Robot quarantine active</strong><span>{quarantine.map(([robot, zones]) => zones.length ? `${robot} · ${zones.map(displayName).join(', ')}` : robot).join(' / ')}</span></div>
          </div>
        )}
        <div className="dashboard-grid">
          <Cameras state={state} />
          <div className="mission-stack">
            <Mission state={state} run={run} selected={selectedRun} chooseRun={setSelectedRun} showDemo={showDemo} disabled={disabled} perform={perform} />
            <Zones state={state} />
          </div>
          <Fleet state={state} disabled={disabled} perform={perform} />
          <Runtime state={state} />
        </div>
        <EventTrace events={state?.events} />
      </main>
      {error && (
        <div className="error-toast" role="alert">
          <CircleAlert size={18} /><span>{error}</span><button className="icon-button" type="button" onClick={() => setError('')} aria-label="Dismiss error"><X size={16} /></button>
        </div>
      )}
    </>
  );
}
