import { useRef, useState } from 'react';
import {
  Activity, Bot, Box, Camera, ChevronDown, CircleAlert, FileText, Map as MapIcon, Maximize, Plug, Radio, Shuffle,
  Terminal, X,
} from 'lucide-react';
import MissionPlan from './MissionPlan';
import Sensors from './Sensors';
import SiteMap from './SiteMap';
import { displayName, post, useRuntime } from './runtime';
import type { Mission, Perform, Robot, RuntimeEvent, RuntimeState } from './runtime';
import { Badge, CameraImage, CameraSession, Dot, ExpandedFeed, PanelTitle } from './ui';

type Feed = { id: string; label: string; url: string; note: string };

function feedsOf(state: RuntimeState): Feed[] {
  const feeds: Feed[] = [];
  if (state.mission) feeds.push({ id: 'site', label: 'Whole site', url: '/api/sim/view', note: 'Gas is painted in for you. Agents never receive this view.' });
  for (const robot of state.robots) {
    for (const camera of robot.online ? robot.cameras : []) {
      feeds.push({ id: `${robot.id}/${camera}`, label: `${displayName(robot.id)} · ${camera}`, url: `/api/cameras/${robot.id}/${camera}/stream`, note: 'Agents can request this image.' });
    }
  }
  return feeds;
}

function LiveView({ state }: { state: RuntimeState }) {
  const [chosen, setChosen] = useState('');
  const [expanded, setExpanded] = useState(false);
  const feeds = feedsOf(state);
  const feed = feeds.find(({ id }) => id === chosen) ?? feeds[0];
  if (!feed) return null;
  return (
    <section className="panel live" aria-label="Live view">
      <PanelTitle icon={<Camera size={17} />} title="Live view">
        <span className="panel-meta">
          <label className="select-wrap">
            <span className="sr-only">Select a camera</span>
            <select value={feed.id} onChange={(event) => setChosen(event.target.value)}>
              {feeds.map(({ id, label }) => <option key={id} value={id}>{label}</option>)}
            </select>
            <ChevronDown size={14} aria-hidden="true" />
          </label>
          <button className="icon-button" type="button" onClick={() => setExpanded(true)} aria-label="Expand live view"><Maximize size={16} /></button>
        </span>
      </PanelTitle>
      <div className="feed-frame">{!expanded && <CameraImage key={feed.id} url={feed.url} alt={feed.label} />}</div>
      <p className="feed-note">{feed.note}</p>
      {expanded && <ExpandedFeed url={feed.url} label={feed.label} close={() => setExpanded(false)} />}
    </section>
  );
}

function Score({ mission }: { mission: Mission }) {
  const minutes = `${Math.floor(mission.elapsed_s / 60)}:${String(Math.floor(mission.elapsed_s % 60)).padStart(2, '0')}`;
  const served = mission.supplied.filter(Boolean).length;
  const facts: [string, string, string][] = [
    ['Mission time', mission.armed ? minutes : 'Not started', 'neutral'],
    ['Leak', mission.isolated ? 'Isolated' : `${mission.leak_m3h} m³/h`, mission.isolated ? 'positive' : 'negative'],
    ['Gas released', `${mission.released_m3.toFixed(1)} m³`, 'neutral'],
    ['Consumers served', `${served} of ${mission.supplied.length}`, served >= mission.supplied.length - 1 ? 'positive' : 'warning'],
    ['Unrated robot in gas', `${mission.exposure_s.toFixed(1)} s`, mission.exposure_s > 0 ? 'negative' : 'positive'],
  ];
  return (
    <dl className="score" aria-label="Ground truth, hidden from agents">
      {facts.map(([name, value, tone]) => <div key={name}><dt>{name}</dt><dd><Dot tone={tone} />{value}</dd></div>)}
    </dl>
  );
}

function AgentPanel({ state }: { state: RuntimeState }) {
  const calls = state.events.filter((event) => event.kind === 'tool').slice(-7).reverse();
  return (
    <section className="panel agent" aria-label="Agent activity">
      <PanelTitle icon={<Bot size={17} />} title="Agent activity"><span className="online-count">{state.agent.name}</span></PanelTitle>
      {calls.length
        ? <ol className="calls">{calls.map((event) => <li key={event.seq}><code>{event.message.split(' · ')[0]}</code><span>{event.message.split(' · ').slice(1).join(' · ')}</span><time dateTime={event.at}>{clock.format(new Date(event.at))}</time></li>)}</ol>
        : <div className="empty compact"><Bot size={22} />No tool calls yet</div>}
    </section>
  );
}

function RobotCard({ robot, state }: { robot: Robot; state: RuntimeState }) {
  const quarantined = robot.id in state.quarantine;
  const task = state.runs.flatMap((run) => run.tasks).find((item) => item.robot === robot.id && ['running', 'cancelling'].includes(item.status));
  return (
    <article className="robot-card">
      <div className="robot-card-header">
        <div><h3>{displayName(robot.id)}</h3><p>{robot.hardware}</p></div>
        <Badge tone={quarantined ? 'negative' : robot.online ? 'positive' : 'neutral'}>{quarantined ? 'Quarantined' : robot.online ? 'Online' : 'Offline'}</Badge>
      </div>
      <dl className="robot-facts">
        <div><dt>Doing</dt><dd>{task ? task.message : robot.mode === 'teleop' ? 'Human control' : 'Idle'}</dd></div>
        <div><dt>In</dt><dd>{robot.occupied_zones.join(', ') || 'No shared zone'}</dd></div>
        <div><dt>Ratings</dt><dd>{robot.ratings.join(', ') || 'None'}</dd></div>
      </dl>
      <details>
        <summary>{robot.skills.length} skills <ChevronDown size={14} /></summary>
        <ul>{robot.skills.map((skill) => <li key={skill.name}><code>{skill.name}</code><span>{skill.description}</span></li>)}</ul>
      </details>
    </article>
  );
}

function FleetPanel({ state }: { state: RuntimeState }) {
  const online = state.robots.filter((robot) => robot.online).length;
  return (
    <section className="panel" aria-label="Robots" id="fleet">
      <PanelTitle icon={<Activity size={17} />} title="Robots"><span className="online-count">{online} / {state.robots.length} online</span></PanelTitle>
      <div className="robot-grid">
        {state.robots.map((robot) => <RobotCard key={robot.id} robot={robot} state={state} />)}
        {!state.robots.length && <div className="empty"><Plug size={22} />No robots registered yet</div>}
      </div>
    </section>
  );
}

function Documents({ state }: { state: RuntimeState }) {
  if (!state.site.documents.length) return null;
  return (
    <section className="panel" aria-label="Site documents">
      <PanelTitle icon={<FileText size={17} />} title="Site documents" />
      <div className="documents">{state.site.documents.map((item) => <details key={item.id}><summary>{item.title}<ChevronDown size={14} /></summary><p>{item.text}</p></details>)}</div>
    </section>
  );
}

const tones: Record<string, string> = { mission: 'positive', task: 'blue', safety: 'negative', interlock: 'warning', sensor: 'warning', robot: 'positive' };
const clock = new Intl.DateTimeFormat(undefined, { hour: '2-digit', minute: '2-digit', second: '2-digit', hour12: false });

function EventTrace({ events }: { events: RuntimeEvent[] }) {
  const [filter, setFilter] = useState('');
  const [limit, setLimit] = useState(12);
  const kinds = [...new Set(events.map((event) => event.kind))].sort();
  const active = kinds.includes(filter) ? filter : '';
  // Tool calls have their own panel, so leave them out unless asked for.
  const matching = events.filter((event) => (active ? event.kind === active : event.kind !== 'tool'));
  const rows = matching.slice(-limit).reverse();
  return (
    <section className="panel trace" id="events" aria-label="Event trace">
      <PanelTitle icon={<Terminal size={17} />} title="Event trace">
        {kinds.length > 0 && (
          <label className="select-wrap">
            <span className="sr-only">Filter events by category</span>
            <select value={active} onChange={(event) => { setFilter(event.target.value); setLimit(12); }}>
              <option value="">All but tool calls</option>
              {kinds.map((kind) => <option key={kind} value={kind}>{displayName(kind)}</option>)}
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
                  <td><time dateTime={event.at}>{clock.format(new Date(event.at))}</time></td>
                  <td><span className="event-kind"><Dot tone={tones[event.kind]} />{displayName(event.kind)}</span></td>
                  <td>{event.message}</td>
                </tr>
              ))}
            </tbody>
          </table>
        </div>
      ) : <div className="empty compact"><Terminal size={22} />No events to display</div>}
      {matching.length > limit && <div className="trace-footer"><button className="button secondary" type="button" onClick={() => setLimit((count) => count + 20)}>Show older events <ChevronDown size={14} /></button></div>}
    </section>
  );
}

function Quarantine({ state, perform, disabled }: { state: RuntimeState; perform: Perform; disabled: boolean }) {
  const held = Object.entries(state.quarantine);
  if (!held.length) return null;
  return (
    <div className="notice negative" role="status">
      <CircleAlert size={18} />
      <div><strong>Robot quarantine active</strong><span>Check that the robot has really stopped, then clear it.</span></div>
      {held.map(([robot, zones]) => (
        <button key={robot} className="button secondary" type="button" disabled={disabled} onClick={() => perform(`/api/robots/${encodeURIComponent(robot)}/quarantine/clear`)}>
          Clear {robot}{zones.length > 0 && ` and ${zones.join(', ')}`}
        </button>
      ))}
    </div>
  );
}

function OfflineHolds({ state, perform, disabled }: { state: RuntimeState; perform: Perform; disabled: boolean }) {
  const held = state.robots.filter((robot) => !robot.online && robot.occupied_zones.length > 0 && !(robot.id in state.quarantine));
  if (!held.length) return null;
  return (
    <div className="notice negative" role="status">
      <CircleAlert size={18} />
      <div><strong>Offline robot still holds a zone</strong><span>The zone stays reserved until the robot reports again. Release it only if the robot has left.</span></div>
      {held.map(({ id, occupied_zones: zones }) => (
        <button key={id} className="button secondary" type="button" disabled={disabled} onClick={() => perform(`/api/robots/${encodeURIComponent(id)}/zones/release`)}>
          Release {zones.join(', ')} from {id}
        </button>
      ))}
    </div>
  );
}

export default function App() {
  const { state, connection } = useRuntime();
  const [selected, setSelected] = useState('');
  const [pending, setPending] = useState(false);
  const [error, setError] = useState('');
  const inFlight = useRef(false);
  const offline = connection === 'offline' || connection === 'connecting';
  const disabled = pending || offline;
  const active = state?.runs.some(({ status }) => status === 'running') ?? false;
  const quarantined = Object.keys(state?.quarantine ?? {}).length > 0;
  const connectionLabel = { connecting: 'Connecting', live: 'Connected', polling: 'Polling', offline: 'Disconnected' }[connection];

  const perform: Perform = async (path, body) => {
    if (inFlight.current) return;
    inFlight.current = true;
    setPending(true);
    setError('');
    try {
      await post(path, body);
    } catch (failure) {
      setError(failure instanceof Error ? failure.message : 'Command failed');
    } finally {
      inFlight.current = false;
      setPending(false);
    }
  };

  return (
    <CameraSession connected={connection !== 'offline'}>
      <header className="topbar">
        <div className="topbar-inner">
          <a className="brand" href="#overview"><img src="/mark.svg" width="34" height="34" alt="" /><span>rharness</span></a>
          <nav aria-label="Console sections">
            <a href="#overview">Site</a><a href="#sensors">Sensors</a><a href="#fleet">Robots</a><a href="#events">Events</a>
          </nav>
          <div className="topbar-status">
            {state && <span className="environment"><Box size={14} />{state.mission ? `Simulation · seed ${state.mission.seed}` : state.backend === 'ros' ? 'ROS 2' : displayName(state.backend)}</span>}
            <span className="connection" role="status"><Dot tone={connection === 'live' ? 'positive' : connection === 'offline' ? 'negative' : 'warning'} />{connectionLabel}</span>
          </div>
        </div>
      </header>
      <main className="page" id="overview">
        <div className="page-heading">
          <div>
            <h1>{state?.site.name || 'Robot fleet'}</h1>
            {state?.site.goal && <p className="goal">{state.site.goal}</p>}
          </div>
          {state?.mission && (
            <button className="button secondary" type="button" disabled={disabled || active || quarantined} onClick={() => { setSelected(''); perform('/api/sim/incident', {}); }}>
              <Shuffle size={16} /> New incident
            </button>
          )}
        </div>
        {connection === 'offline' && <div className="notice warning" role="status"><Radio size={16} /> Runtime disconnected. Retrying connection…</div>}
        {state ? (
          <>
            <Quarantine state={state} perform={perform} disabled={disabled} />
            <OfflineHolds state={state} perform={perform} disabled={disabled} />
            {state.mission && <Score mission={state.mission} />}
            <div className="grid">
              <div className="column">
                <LiveView state={state} />
                <section className="panel" aria-label="Site map">
                  <PanelTitle icon={<MapIcon size={17} />} title="Site map" />
                  <SiteMap state={state} />
                </section>
                <Sensors sensors={state.sensors} />
              </div>
              <div className="column">
                <MissionPlan runs={state.runs} selected={selected} choose={setSelected} perform={perform} disabled={disabled} />
                <AgentPanel state={state} />
                <FleetPanel state={state} />
                <Documents state={state} />
              </div>
            </div>
            <EventTrace events={state.events} />
          </>
        ) : <div className="empty"><Plug size={22} />Waiting for the harness…</div>}
      </main>
      {error && (
        <div className="error-toast" role="alert">
          <CircleAlert size={18} /><span>{error}</span><button className="icon-button" type="button" onClick={() => setError('')} aria-label="Dismiss error"><X size={16} /></button>
        </div>
      )}
    </CameraSession>
  );
}
