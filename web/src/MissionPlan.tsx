import { useState } from 'react';
import { Check, ChevronDown, CircleDashed, Flag, Loader, Ruler, Square, X } from 'lucide-react';
import type { Perform, Run, Task, TaskStatus } from './runtime';
import { Badge, ExpandedFeed, PanelTitle, ProgressBar } from './ui';

const LABELS: Record<TaskStatus, [string, string]> = {
  queued: ['Queued', 'neutral'],
  running: ['Running', 'blue'],
  verifying: ['Verifying', 'blue'],
  cancelling: ['Stopping', 'warning'],
  succeeded: ['Done', 'positive'],
  failed: ['Failed', 'negative'],
  timed_out: ['Timed out', 'negative'],
  cancelled: ['Cancelled', 'neutral'],
  blocked: ['Blocked', 'warning'],
};
const ACTIVE: TaskStatus[] = ['running', 'verifying', 'cancelling'];

function StatusIcon({ status }: { status: TaskStatus }) {
  if (status === 'succeeded') return <Check size={13} />;
  if (status === 'failed' || status === 'timed_out' || status === 'cancelled') return <X size={13} />;
  if (status === 'verifying') return <Ruler size={13} />;
  if (ACTIVE.includes(status)) return <Loader size={13} />;
  return <CircleDashed size={13} />;
}

function TaskRow({ task }: { task: Task }) {
  const [open, setOpen] = useState(false);
  const [label, tone] = LABELS[task.status];
  const held = task.status === 'queued' && / entry: /.test(task.message);
  const params = Object.values(task.params).map(String).join(', ');
  const checks = task.checks.length ? task.checks : task.expect.map((check) => ({ check, measured: null, passed: false }));
  return (
    <li className={`plan-task ${tone}${held ? ' held' : ''}`}>
      <span className="plan-icon"><StatusIcon status={task.status} /></span>
      <div className="plan-body">
        <div className="plan-title"><strong>{task.id}</strong><span>{held ? 'Held by interlock' : label}</span></div>
        <p className="plan-call"><code>{task.robot}</code> {task.skill}({params})</p>
        {task.status === 'queued' && task.depends_on.length > 0 && <p className="plan-note">After {task.depends_on.join(', ')}</p>}
        {task.message && !(task.status === 'queued' && !held) && <p className="plan-note">{task.message}</p>}
        {ACTIVE.includes(task.status) && <ProgressBar progress={task.progress} label={`${task.id} progress`} />}
        {checks.length > 0 && (
          <ul className="plan-checks" aria-label={`Checks for ${task.id}`}>
            {checks.map(({ check, measured, passed }) => (
              <li key={check} className={passed ? 'passed' : ''}>{passed ? <Check size={11} /> : <Ruler size={11} />}{check}{measured !== null && !passed && ` · now ${String(measured)}`}</li>
            ))}
          </ul>
        )}
      </div>
      {task.image_uri && (
        <button className="plan-image" type="button" onClick={() => setOpen(true)} aria-label={`Open evidence from ${task.id}`}>
          <img src={task.image_uri} alt="" loading="lazy" />
        </button>
      )}
      {open && task.image_uri && <ExpandedFeed still url={task.image_uri} label={`Evidence from ${task.id}`} close={() => setOpen(false)} />}
    </li>
  );
}

export default function MissionPlan({ runs, selected, choose, perform, disabled }: {
  runs: Run[];
  selected: string;
  choose: (id: string) => void;
  perform: Perform;
  disabled: boolean;
}) {
  const run = runs.find(({ id }) => id === selected) ?? runs.at(-1);
  const done = run?.tasks.filter((task) => task.status === 'succeeded').length ?? 0;
  const tone = { running: 'blue', succeeded: 'positive', failed: 'negative', cancelled: 'neutral' }[run?.status ?? 'cancelled'];
  return (
    <section className="panel plan" aria-label="Mission plan">
      <PanelTitle icon={<Flag size={17} />} title="Agent plan">
        {run && <Badge tone={tone}>{run.status === 'running' ? 'Running' : run.status === 'succeeded' ? 'Succeeded' : run.status === 'failed' ? 'Failed' : 'Cancelled'}</Badge>}
      </PanelTitle>
      {run ? (
        <div className="plan-content">
          {runs.length > 1 && (
            <label className="select-wrap run-picker">
              <span className="sr-only">Select a plan</span>
              <select value={run.id} onChange={(event) => choose(event.target.value)}>
                {[...runs].reverse().map((item) => <option key={item.id} value={item.id}>{item.goal}</option>)}
              </select>
              <ChevronDown size={14} aria-hidden="true" />
            </label>
          )}
          <h3>{run.goal}</h3>
          <p className="plan-count">{done} of {run.tasks.length} tasks done</p>
          <ol>{run.tasks.map((task) => <TaskRow key={task.id} task={task} />)}</ol>
          {run.status === 'running' && (
            <button className="button danger" type="button" disabled={disabled} onClick={() => perform(`/api/runs/${encodeURIComponent(run.id)}/cancel`)}><Square size={11} fill="currentColor" /> Cancel plan</button>
          )}
        </div>
      ) : (
        <div className="empty"><Flag size={22} />Waiting for an MCP agent to submit a plan<code>{`${window.location.origin}/mcp`}</code></div>
      )}
    </section>
  );
}
