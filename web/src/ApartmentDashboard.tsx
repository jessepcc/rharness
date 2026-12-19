import { useState } from 'react';
import type { CSSProperties } from 'react';
import {
  ArrowDown, ArrowLeft, ArrowRight, ArrowUp, Box, Camera, Check, ChevronDown, Circle,
  CircleAlert, Download, GitBranch, Hand, Layers3, Maximize, Play, Radar, Square, VideoOff, X,
} from 'lucide-react';
import {
  demoGoal, demoTasks, displayName, robotName, taskLayers, taskName,
} from './runtime';
import type { Robot, Run, RuntimeState, Task } from './runtime';
import { Badge, CameraImage, Dot, ExpandedFeed, PanelTitle, ProgressBar } from './ui';

export type Action = (path: string, body?: object) => void;
type ControlProps = { perform: Action; disabled: boolean };

export function isApartmentDemoReady(state?: RuntimeState): boolean {
  return state?.backend !== 'relay' && ['arm_01', 'vacuum_01'].every((id) =>
    Boolean(state?.robots.some((robot) => robot.id === id && robot.online && robot.hardware === 'MuJoCo' && !state.quarantine?.[id])),
  );
}

export function RobotIcon({ id, size = 16 }: { id: string; size?: number }) {
  return id === 'vacuum_01' ? <Radar size={size} /> : <Box size={size} />;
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

export function ArmControls({ robot, running, disabled, perform }: { robot: Robot; running: boolean } & ControlProps) {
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

type ApartmentProps = ControlProps & {
  state?: RuntimeState;
  run?: Run;
  selectedRun: string;
  chooseRun: (id: string) => void;
  showDemo: boolean;
};

export default function ApartmentDashboard({ state, run, selectedRun, chooseRun, showDemo, disabled, perform }: ApartmentProps) {
  return (
    <>
      <Cameras state={state} />
      <div className="mission-stack">
        <Mission state={state} run={run} selected={selectedRun} chooseRun={chooseRun} showDemo={showDemo} disabled={disabled} perform={perform} />
        <Zones state={state} />
      </div>
    </>
  );
}
