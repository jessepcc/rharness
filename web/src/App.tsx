import { useEffect, useRef, useState } from 'react';
import type { ReactNode } from 'react';
import {
  Activity, Box, ChevronDown, CircleAlert, Command, Cpu, Plug, Radio, RotateCcw, Shuffle, Square,
  Terminal, X,
} from 'lucide-react';
import { displayName, post, robotName, useRuntime } from './runtime';
import type { Robot, RuntimeEvent, RuntimeState } from './runtime';
import { Badge, CameraSession, Dot, PanelTitle } from './ui';
import ApartmentDashboard, { ArmControls, RobotIcon } from './ApartmentDashboard';
import type { Action } from './ApartmentDashboard';
import RelayDashboard from './RelayDashboard';

function TelemetryValue({ value, unit }: { value: number | undefined; unit: string }) {
  return value !== undefined && Number.isFinite(value) ? <>{value.toFixed(2)} <small>{unit}</small></> : <>—</>;
}

function RobotCard({ robot, backend, running, quarantined, disabled, renderControls }: {
  robot: Robot;
  backend?: RuntimeState['backend'];
  running: boolean;
  quarantined: boolean;
  disabled: boolean;
  renderControls?: (robot: Robot, running: boolean, controlDisabled: boolean) => ReactNode;
}) {
  const axes = ['X', 'Y', 'Yaw'];
  const joints = Object.entries(robot.joints);

  return (
    <article className="robot-card">
      <div className="robot-card-header">
        <span className="robot-icon">{backend === 'relay' ? <Box size={19} /> : <RobotIcon id={robot.id} size={19} />}</span>
        <div><h3>{backend === 'relay' ? displayName(robot.id) : robotName(robot.id)}</h3><code>{robot.id}</code></div>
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
      {renderControls?.(robot, running, disabled || !robot.online || quarantined)}
    </article>
  );
}

function Fleet({ state, disabled, renderControls }: {
  state?: RuntimeState;
  disabled: boolean;
  renderControls?: (robot: Robot, running: boolean, controlDisabled: boolean) => ReactNode;
}) {
  const robots = state?.robots ?? [];
  const online = robots.filter((robot) => robot.online).length;
  return (
    <section className="panel fleet" aria-label={state?.backend === 'relay' ? 'Robot controllers' : 'S1 robot controllers'} id="fleet">
      <PanelTitle icon={<Activity size={17} />} title="Robot controllers">
        <span className="panel-meta">{state && <span className="online-count">{online} / {robots.length} online</span>}{state?.backend !== 'relay' && <span className="system-label">S1</span>}</span>
      </PanelTitle>
      <div className="robot-grid">
        {robots.map((robot) => <RobotCard key={robot.id} robot={robot} running={!!state?.runs.some(run => run.tasks.some(task => task.robot === robot.id && task.status === 'running'))} backend={state?.backend} quarantined={Boolean(state?.quarantine?.[robot.id])} disabled={disabled} renderControls={renderControls} />)}
        {!robots.length && <div className="empty"><Plug size={22} />{state ? 'No robot controllers registered' : 'Waiting for robot controllers…'}</div>}
      </div>
    </section>
  );
}

function Runtime({ state }: { state?: RuntimeState }) {
  return (
    <section className="panel runtime" aria-label={state?.backend === 'relay' ? 'Planning runtime' : 'S2 planning runtime'} id="runtime">
      <PanelTitle icon={<Cpu size={17} />} title="Planning runtime">{state?.backend !== 'relay' && <span className="system-label">S2</span>}</PanelTitle>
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
  const isRelay = state?.backend === 'relay';
  const canReset = state?.backend === 'sim';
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
    <CameraSession connected={connection !== 'offline'}>
      <header className="topbar">
        <div className="topbar-inner">
          <a className="brand" href="#overview"><img src="/mark.svg" width="34" height="34" alt="" /><span>rharness</span></a>
          <nav aria-label="Console sections">
            <a href="#overview" aria-current={section === '#overview' ? 'location' : undefined}>Overview</a>
            <a href="#fleet" aria-current={section === '#fleet' ? 'location' : undefined}>Controllers</a>
            <a href="#events" aria-current={section === '#events' ? 'location' : undefined}>Event trace</a>
          </nav>
          <div className="topbar-status">
            {state && <span className="environment"><Box size={14} />{state.backend === 'ros' ? 'ROS 2' : 'Simulation'}</span>}
            <span className="connection" role="status"><Dot tone={connection === 'live' ? 'positive' : connection === 'offline' ? 'negative' : 'warning'} />{connectionLabel}</span>
          </div>
        </div>
      </header>
      <main className="page" id="overview">
        <div className="page-heading">
          <div>
            <p className="workspace-label"><Command size={14} /> {state?.backend === 'ros' ? 'ROS 2 workcell' : 'Simulation workcell'}{state?.relay && ` · Seed ${state.relay.seed}`}</p>
            <h1>{isRelay ? 'Parcel relay' : 'Robot operations'}</h1>
          </div>
          <div className="page-actions">
            {isRelay && (
              <button className="button secondary relay-shuffle" type="button" disabled={disabled || active || !state?.relay} onClick={() => perform('/api/relay/shuffle', {})}>
                <Shuffle size={16} /> Shuffle scene
              </button>
            )}
            {!isRelay && run?.status === 'running' && <button className="button danger" type="button" disabled={disabled} onClick={() => perform(`/api/runs/${encodeURIComponent(run.id)}/cancel`)}><Square size={14} /> Cancel mission</button>}
            {canReset && (
              <button className="button secondary" type="button" disabled={disabled || active || manual || quarantine.length > 0} title={manual ? 'Resume autonomy before resetting' : undefined} onClick={() => { setSelectedRun(''); perform('/api/sim/reset'); }}>
                <RotateCcw size={15} /> Reset scene
              </button>
            )}
          </div>
        </div>
        {connection === 'offline' && <div className="connection-notice" role="status"><Radio size={16} /> Runtime disconnected. Retrying connection…</div>}
        {quarantine.length > 0 && (
          <div className="quarantine-notice" role="status">
            <CircleAlert size={18} />
            <div><strong>Robot quarantine active</strong><span>{quarantine.map(([robot, zones]) => zones.length ? `${robot} · ${zones.map(displayName).join(', ')}` : robot).join(' / ')}</span></div>
            <div className="quarantine-actions">
              {quarantine.map(([robot]) => (
                <button key={robot} className="button secondary" type="button" disabled={disabled} onClick={() => perform(`/api/robots/${encodeURIComponent(robot)}/quarantine/clear`)}>
                  Clear quarantine ({robot})
                </button>
              ))}
            </div>
          </div>
        )}
        {isRelay && state?.relay && <RelayDashboard state={state} relay={state.relay} disabled={disabled} perform={perform} />}
        <div className={`dashboard-grid${isRelay ? ' relay-details' : ''}`}>
          {!isRelay && (
            <ApartmentDashboard state={state} run={run} selectedRun={selectedRun} chooseRun={setSelectedRun} disabled={disabled} perform={perform} />
          )}
          <Fleet
            state={state}
            disabled={disabled}
            renderControls={state?.backend === 'sim'
              ? (robot, robotRunning, controlDisabled) => (
                  robot.id === 'arm_01'
                    ? <ArmControls robot={robot} running={robotRunning} perform={perform} disabled={controlDisabled} />
                    : null
                )
              : undefined}
          />
          <Runtime state={state} />
        </div>
        <EventTrace events={state?.events} />
      </main>
      {error && (
        <div className="error-toast" role="alert">
          <CircleAlert size={18} /><span>{error}</span><button className="icon-button" type="button" onClick={() => setError('')} aria-label="Dismiss error"><X size={16} /></button>
        </div>
      )}
    </CameraSession>
  );
}
