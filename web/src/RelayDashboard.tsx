import { useState } from 'react';
import {
  ArrowDown, ArrowRight, Camera, Check, ChevronDown, CircleAlert, Flag, Handshake, Lock, Maximize,
  Package, Play, Radio, Route, Square, Terminal, Unlock, VideoOff,
} from 'lucide-react';
import { displayName } from './runtime';
import type { RelayLeg, RelayState, Run, RuntimeState, Task } from './runtime';
import { Badge, CameraImage, ExpandedFeed, PanelTitle, ProgressBar } from './ui';

type RelayProps = {
  state: RuntimeState;
  relay: RelayState;
  perform: (path: string, body?: object) => void;
  disabled: boolean;
};

type RouteLeg = RelayLeg & { task?: Task };

function stationLabel(relay: RelayState, id: string) {
  return relay.stations.find((station) => station.id === id)?.label ?? displayName(id);
}

function currentLegs(relay: RelayState, run?: Run): RouteLeg[] {
  if (!run) return relay.route;
  return run.tasks.flatMap((task) => {
    const { source, target } = task.params ?? {};
    if (typeof source !== 'string' || typeof target !== 'string') return [];
    return [{ robot: task.robot, skill: task.skill, source, target, task }];
  });
}

function WorkcellCamera({ relay, active }: { relay: RelayState; active?: string }) {
  const [expanded, setExpanded] = useState(false);
  const label = 'Live workcell camera';
  const location = relay.parcel.held_by
    ? `Held by ${displayName(relay.parcel.held_by)}`
    : relay.parcel.at ? stationLabel(relay, relay.parcel.at) : 'Between stations';

  return (
    <section className="panel relay-camera" aria-label="Workcell view">
      <PanelTitle icon={<Camera size={17} />} title="Workcell view">
        {relay.camera && <button className="icon-button" type="button" onClick={() => setExpanded(true)} aria-label="Expand workcell camera" title="Expand camera"><Maximize size={17} /></button>}
      </PanelTitle>
      <figure>
        <div className="feed-frame">
          {!relay.camera && <span className="feed-placeholder"><VideoOff size={20} />Camera unavailable</span>}
          {relay.camera && !expanded && <CameraImage key={relay.camera} url={relay.camera} alt={label} />}
          {expanded && <span className="feed-placeholder"><Maximize size={20} />Camera expanded</span>}
        </div>
        <figcaption className="relay-camera-caption">
          <div className="relay-camera-fact">
            <span className="relay-parcel-icon"><Package size={18} /></span>
            <div><span>{displayName(relay.parcel.name)}</span><strong>{location}</strong></div>
          </div>
          <div className="relay-camera-fact">
            <span className="relay-controller-icon"><Radio size={18} /></span>
            <div><span>Active controller</span><strong>{active ? displayName(active) : 'Idle'}</strong></div>
          </div>
        </figcaption>
      </figure>
      {relay.camera && expanded && <ExpandedFeed wide url={relay.camera} label={label} close={() => setExpanded(false)} />}
    </section>
  );
}

const legStatus: Record<Task['status'], string> = {
  queued: 'Queued',
  running: 'In motion',
  cancelling: 'Cancelling',
  cancelled: 'Cancelled',
  blocked: 'Blocked',
  failed: 'Failed',
  succeeded: 'Placed and verified',
  timed_out: 'Timed out',
};

function DeliveryRoute({ relay, legs, run }: { relay: RelayState; legs: RouteLeg[]; run?: Run }) {
  const progress = run?.tasks.length ? run.tasks.reduce((sum, task) => sum + task.progress, 0) / run.tasks.length : 0;
  const completed = run?.tasks.filter((task) => task.status === 'succeeded').length ?? 0;

  return (
    <div className="relay-route">
      <div className="relay-route-heading">
        <h3><Route size={16} />{run?.status === 'succeeded' ? 'Completed route' : run?.status === 'running' ? 'Delivery route' : 'Planned route'}</h3>
        <span>{run ? `${completed} of ${legs.length} legs complete` : `${legs.length} ${legs.length === 1 ? 'leg' : 'legs'}`}</span>
      </div>
      {run && <ProgressBar progress={progress} label="Delivery progress" />}
      <ol className="relay-legs" aria-label="Route legs">
        {legs.map((leg, index) => {
          const previous = legs[index - 1];
          const transfer = previous?.target === leg.source && previous.robot !== leg.robot;
          const status = leg.task?.status;
          const readyForHandoff = previous?.task?.status === 'succeeded';
          const receiverHasParcel = relay.parcel.held_by === leg.robot;
          const receiverPlacedParcel = status === 'succeeded' || (status === 'running' && relay.parcel.at === leg.target);
          const handedOff = readyForHandoff && (receiverHasParcel || receiverPlacedParcel);
          return (
            <li key={leg.task?.id ?? `${leg.robot}/${leg.source}/${leg.target}`}>
              {transfer && (
                <div className={`relay-handoff ${handedOff ? 'verified' : ''}`}>
                  {handedOff ? <Check size={13} /> : <Handshake size={14} />}
                  <span>{handedOff ? 'Handoff verified at' : readyForHandoff ? 'Ready for handoff at' : 'Handoff at'} {stationLabel(relay, leg.source)}</span>
                </div>
              )}
              {!transfer && index > 0 && <ArrowDown size={13} className="relay-continue" aria-hidden="true" />}
              <div className={`relay-leg ${status ?? 'planned'}`}>
                <div className="relay-leg-identity">
                  <strong title={leg.robot}>{displayName(leg.robot)}</strong>
                  {status && <span className="relay-leg-status">{status === 'succeeded' && <Check size={13} />}{legStatus[status]}</span>}
                </div>
                <div className="relay-leg-transfer">
                  <span>{stationLabel(relay, leg.source)}</span>
                  <ArrowRight size={14} aria-label="to" />
                  <span>{stationLabel(relay, leg.target)}</span>
                </div>
                {leg.task && (status === 'running' || status === 'cancelling') && (
                  <>
                    <ProgressBar progress={leg.task.progress} label={`${displayName(leg.robot)} progress`} />
                    {leg.task.message && <p className="relay-leg-message">{leg.task.message}</p>}
                  </>
                )}
              </div>
            </li>
          );
        })}
      </ol>
    </div>
  );
}

function Delivery({ relay, run, disabled, editingDisabled, perform }: {
  relay: RelayState;
  run?: Run;
  disabled: boolean;
  editingDisabled: boolean;
  perform: RelayProps['perform'];
}) {
  const running = run?.status === 'running';
  const displayedRun = running || (run?.status === 'succeeded' && relay.verified) ? run : undefined;
  const legs = currentLegs(relay, displayedRun);
  const destination = relay.stations.find((station) => station.id === relay.destination);
  const problem = !running && !relay.verified && (relay.problem || (!legs.length && 'No route to the selected destination.'));
  const failedTask = run?.status === 'failed' && run.tasks.find((task) => task.status === 'failed' || task.status === 'timed_out');
  const status = running ? 'Delivering' : relay.verified ? 'At destination' : problem ? 'No route' : run?.status === 'failed' ? 'Failed' : run?.status === 'cancelled' ? 'Cancelled' : 'Ready';
  const tone = running || relay.verified ? 'positive' : problem ? 'warning' : run?.status === 'failed' ? 'negative' : 'neutral';

  return (
    <section className="panel relay-delivery" aria-label="Delivery goal">
      <PanelTitle icon={<Flag size={17} />} title="Delivery goal"><Badge tone={tone}>{status}</Badge></PanelTitle>
      <div className="relay-delivery-body">
        <h3 className="relay-goal">{destination ? `Deliver to ${destination.label}` : 'Select a destination'}</h3>
        <label className="relay-target-label" htmlFor="relay-destination">Destination</label>
        <div className="select-wrap relay-target">
          <select id="relay-destination" value={relay.destination} disabled={editingDisabled} onChange={(event) => perform('/api/relay/target', { destination: event.target.value })}>
            {!destination && <option value="">Select a station</option>}
            {relay.stations.filter((station) => !station.blocked || station.id === relay.destination).map((station) => (
              <option key={station.id} value={station.id} disabled={station.blocked}>{station.label}</option>
            ))}
          </select>
          <ChevronDown size={16} aria-hidden="true" />
        </div>
        {running ? (
          <button className="button danger relay-dispatch" type="button" disabled={disabled} onClick={() => perform(`/api/runs/${encodeURIComponent(run.id)}/cancel`)}>
            <Square size={14} /> Cancel delivery
          </button>
        ) : (
          <button className="button primary relay-dispatch" type="button" disabled={editingDisabled || !destination || Boolean(problem) || relay.verified || !legs.length} onClick={() => perform('/api/demo')}>
            <Play size={15} /> {run?.status === 'failed' ? 'Retry delivery' : 'Start delivery'}
          </button>
        )}
        {problem && <p className="relay-feedback warning" role="alert"><CircleAlert size={17} />{problem}</p>}
        {failedTask && failedTask.message && <p className="relay-feedback negative" role="alert"><CircleAlert size={17} />{failedTask.message}</p>}
        {relay.verified && !running && destination && <p className="relay-feedback positive" role="status"><Check size={17} />Parcel verified at {destination.label}</p>}
        {legs.length > 0 && <DeliveryRoute relay={relay} legs={legs} run={displayedRun} />}
      </div>
    </section>
  );
}

function HandoffPads({ relay, disabled, perform }: Pick<RelayProps, 'relay' | 'disabled' | 'perform'>) {
  const pads = relay.stations.filter((station) => station.reachable_by.length > 1);
  if (!pads.length) return null;

  return (
    <section className="panel relay-pads" aria-label="Shared handoff pads">
      <PanelTitle icon={<Handshake size={17} />} title="Handoff pads" />
      <ul>
        {pads.map((pad) => {
          const occupied = relay.parcel.at === pad.id;
          const destination = relay.destination === pad.id;
          const action = pad.blocked ? 'Unblock' : 'Block';
          return (
            <li key={pad.id}>
              <span className="relay-pad-label"><span className="zone-mark" aria-hidden="true" />{pad.label}</span>
              {occupied || destination ? (
                <Badge>{occupied ? 'Parcel here' : 'Destination'}</Badge>
              ) : (
                <button className={`button secondary ${pad.blocked ? 'pad-blocked' : ''}`} type="button" disabled={disabled} aria-label={`${action} ${pad.label}`} onClick={() => perform('/api/relay/pad', { station: pad.id, blocked: !pad.blocked })}>
                  {pad.blocked ? <Unlock size={13} /> : <Lock size={13} />}{action}
                </button>
              )}
            </li>
          );
        })}
      </ul>
    </section>
  );
}

function AgentActivity({ state }: { state: RuntimeState }) {
  const calls = state.events.filter((event) => event.kind === 'tool').slice(-4).reverse();
  if (!calls.length) return null;

  return (
    <section className="panel relay-activity" aria-label="MCP activity">
      <PanelTitle icon={<Terminal size={17} />} title="MCP activity">
        <a href="#events">Full trace <ArrowRight size={13} /></a>
      </PanelTitle>
      <div className="relay-activity-body">
        <strong>{state.agent.name}</strong>
        <ol aria-label="Recent calls">
          {calls.map((call) => (
            <li key={call.seq}>
              <code>{call.message.split(' · ')[0]}</code>
              <time dateTime={call.at}>{new Date(call.at).toLocaleTimeString([], { hour12: false })}</time>
            </li>
          ))}
        </ol>
      </div>
    </section>
  );
}

export default function RelayDashboard({ state, relay, disabled, perform }: RelayProps) {
  const run = state.runs.find(({ id }) => id === relay.run_id);
  const active = run?.tasks.find((task) => task.status === 'running' || task.status === 'cancelling')?.robot;
  const editingDisabled = disabled || state.runs.some(({ status }) => status === 'running');

  return (
    <div className="relay-grid">
      <WorkcellCamera relay={relay} active={relay.parcel.held_by ?? active} />
      <div className="relay-mission">
        <Delivery relay={relay} run={run} editingDisabled={editingDisabled} disabled={disabled} perform={perform} />
        <AgentActivity state={state} />
      </div>
      <HandoffPads relay={relay} disabled={editingDisabled} perform={perform} />
    </div>
  );
}
