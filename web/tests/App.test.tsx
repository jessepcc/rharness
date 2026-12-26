import { act, cleanup, fireEvent, render, screen, within } from '@testing-library/react';
import { afterEach, beforeEach, describe, expect, it, vi } from 'vitest';
import App from '../src/App';
import { alarmed, post, useRuntime } from '../src/runtime';
import type { Robot, Run, RuntimeState, Sensor, Task } from '../src/runtime';

vi.mock('../src/runtime', async (importOriginal) => ({
  ...await importOriginal<typeof import('../src/runtime')>(),
  post: vi.fn(),
  useRuntime: vi.fn(),
}));

const scout: Robot = {
  id: 'scout_1', online: true, mode: 'autonomous', policy: 'Lane follower', hardware: 'Tracked scout',
  ratings: ['ex'], pose: [1, 2, 0], joints: {}, cameras: ['mast'], occupied_zones: ['bay_1'],
  skills: [{ name: 'sniff', description: 'Measure gas at a point' }],
};
const operator: Robot = { ...scout, id: 'operator_1', hardware: 'Wheeled arm', ratings: [], cameras: ['workspace'], occupied_zones: [] };

const gas: Sensor = {
  id: 'gas_1', kind: 'scalar', label: 'Gas detector, bay 1', unit: '%LEL', zone: 'bay_1',
  provenance: 'simulated', status: 'fresh', value: 34, alarm_above: 10,
};

const task: Task = {
  id: 'close-v3', robot: 'operator_1', skill: 'set_valve', params: { valve: 'V3', position: 'closed' }, depends_on: [],
  zones: ['bay_1'], status: 'running', progress: 0.4, message: 'Turning V3', image_uri: null, expect: ['flow_3 <= 1'], checks: [],
};

const bare: RuntimeState = {
  backend: 'ros', revision: 1, robots: [scout, operator], runs: [], sensors: [], entities: [],
  site: { name: '', goal: '', zones: [], interlocks: [], documents: [] },
  entry: {}, locks: {}, quarantine: {}, events: [], agent: { name: 'Test planner', tools: ['dispatch_plan'] },
};

const sim: RuntimeState = {
  ...bare,
  backend: 'sim',
  sensors: [gas],
  entities: [{ id: 'V3', kind: 'valve', label: 'Valve V3', zone: 'bay_1', pose: [1, 1, 0], attributes: { position: 'open' } }],
  site: {
    name: 'North ring main', goal: 'Find and isolate the leak',
    zones: [{ id: 'bay_1', label: 'Bay 1', rect: [0, 0, 4, 4] }],
    interlocks: [{ zone: 'bay_1', sensors: ['gas_1'], below: 10, exempt: 'ex' }],
    documents: [{ id: 'log', title: 'Shift log', text: 'The open point moved.' }],
  },
  mission: {
    seed: 7, armed: true, elapsed_s: 75, isolated: false, leak_m3h: 90, released_m3: 1.5, exposure_s: 0,
    outage_s: 0, valve_moves: 0, supplied: [true, true, true, true, true, true],
  },
};

function provide(state: RuntimeState | undefined, connection: ReturnType<typeof useRuntime>['connection'] = 'live') {
  vi.mocked(useRuntime).mockReturnValue({ state, connection });
}

const run = (overrides: Partial<Run> = {}): Run => ({ id: 'r1', goal: 'Isolate the leak', status: 'running', tasks: [task], ...overrides });

async function click(name: string | RegExp) {
  await act(async () => { fireEvent.click(screen.getByRole('button', { name })); });
}

beforeEach(() => { vi.mocked(post).mockReset().mockResolvedValue(undefined); });
afterEach(cleanup);

describe('operator console', () => {
  it('shows a simulated site and starts a new incident', async () => {
    provide(sim);
    render(<App />);
    expect(screen.getByRole('heading', { name: 'North ring main' })).toBeTruthy();
    expect(screen.getByRole('img', { name: 'Whole site' }).getAttribute('src')).toBe('/api/sim/view');
    expect(screen.getByText('Waiting for an MCP agent to submit a plan')).toBeTruthy();
    expect(screen.getByLabelText('Ground truth, hidden from agents').textContent).toContain('90 m³/h');
    await click('New incident');
    expect(post).toHaveBeenCalledWith('/api/sim/incident', {});
  });

  it('works for a fleet with no simulator, site file or fixed sensors', () => {
    provide(bare);
    render(<App />);
    expect(screen.getByRole('heading', { name: 'Robot fleet' })).toBeTruthy();
    expect(screen.getByText('ROS 2')).toBeTruthy();
    expect(screen.queryByRole('button', { name: 'New incident' })).toBeNull();
    expect(screen.queryByLabelText('Ground truth, hidden from agents')).toBeNull();
    expect(screen.getByRole('img', { name: /scout 1 · mast/i }).getAttribute('src')).toBe('/api/cameras/scout_1/mast/stream');
    expect(screen.getByText('No fixed sensors. Add them with a site file.')).toBeTruthy();
  });

  it('switches the live view between robot cameras', () => {
    provide(sim);
    render(<App />);
    fireEvent.change(screen.getByRole('combobox', { name: 'Select a camera' }), { target: { value: 'operator_1/workspace' } });
    expect(screen.getByRole('img', { name: /operator 1 · workspace/i }).getAttribute('src')).toBe('/api/cameras/operator_1/workspace/stream');
  });

  it('shows the check a task must pass, then its measured result', () => {
    provide({ ...sim, runs: [run()] });
    const view = render(<App />);
    expect(within(screen.getByLabelText('Checks for close-v3')).getByText('flow_3 <= 1')).toBeTruthy();
    provide({ ...sim, runs: [run({ status: 'failed', tasks: [{ ...task, status: 'failed', checks: [{ check: 'flow_3 <= 1', measured: 44, passed: false }] }] })] });
    view.rerender(<App />);
    expect(screen.getByLabelText('Checks for close-v3').textContent).toContain('now 44');
  });

  it('marks a task that an interlock is holding', () => {
    provide({ ...sim, entry: { bay_1: 'gas_1 is 34 %LEL' }, runs: [run({ tasks: [{ ...task, status: 'queued', message: 'bay_1 entry: gas_1 is 34 %LEL' }] })] });
    render(<App />);
    expect(screen.getByText('Held by interlock')).toBeTruthy();
    expect(screen.getByText('⊘ entry closed')).toBeTruthy();
  });

  it('cancels the plan that is selected, not the newest one', async () => {
    provide({ ...sim, runs: [run({ id: 'older', goal: 'First plan' }), run({ id: 'newer', goal: 'Second plan', status: 'succeeded' })] });
    render(<App />);
    fireEvent.change(screen.getByRole('combobox', { name: 'Select a plan' }), { target: { value: 'older' } });
    await click('Cancel plan');
    expect(post).toHaveBeenCalledWith('/api/runs/older/cancel', undefined);
  });

  it('clears a quarantine and blocks a new incident until then', async () => {
    provide({ ...sim, quarantine: { operator_1: ['bay_1'] } });
    render(<App />);
    expect(screen.getByRole<HTMLButtonElement>('button', { name: 'New incident' }).disabled).toBe(true);
    await click('Clear operator_1 and bay_1');
    expect(post).toHaveBeenCalledWith('/api/robots/operator_1/quarantine/clear', undefined);
  });

  it('releases the zones of an offline robot, but not while it is quarantined', async () => {
    const offline = { ...bare, robots: [{ ...scout, online: false }, operator] };
    provide({ ...offline, quarantine: { scout_1: ['bay_1'] } });
    const { unmount } = render(<App />);
    expect(screen.queryByRole('button', { name: /^Release/ })).toBeNull();
    unmount();
    provide(offline);
    render(<App />);
    await click('Release bay_1 from scout_1');
    expect(post).toHaveBeenCalledWith('/api/robots/scout_1/zones/release', undefined);
  });

  it('disables commands while the runtime is disconnected', () => {
    provide({ ...sim, runs: [run()] }, 'offline');
    render(<App />);
    expect(screen.getByText('Runtime disconnected. Retrying connection…')).toBeTruthy();
    for (const name of ['New incident', 'Cancel plan']) {
      expect(screen.getByRole<HTMLButtonElement>('button', { name }).disabled).toBe(true);
    }
  });

  it('reports a refused command', async () => {
    vi.mocked(post).mockRejectedValue(new Error('A plan is running'));
    provide(sim);
    render(<App />);
    await click('New incident');
    expect(screen.getByRole('alert').textContent).toContain('A plan is running');
  });

  it('keeps tool calls out of the event trace until asked', () => {
    const at = '2026-01-01T00:00:00Z';
    provide({ ...sim, events: [{ seq: 1, at, kind: 'tool', message: 'read_sensor · gas_1' }, { seq: 2, at, kind: 'interlock', message: 'bay_1 closed' }] });
    render(<App />);
    expect(screen.getByRole('cell', { name: 'bay_1 closed' })).toBeTruthy();
    expect(screen.queryByRole('cell', { name: 'read_sensor · gas_1' })).toBeNull();
    fireEvent.change(screen.getByRole('combobox', { name: 'Filter events by category' }), { target: { value: 'tool' } });
    expect(screen.getByRole('cell', { name: 'read_sensor · gas_1' })).toBeTruthy();
  });
});

it('raises an alarm only for a fresh reading beyond a limit', () => {
  expect(alarmed(gas)).toBe(true);
  expect(alarmed({ ...gas, status: 'stale' })).toBe(false);
  expect(alarmed({ ...gas, value: 10 })).toBe(false);
  expect(alarmed({ ...gas, alarm_above: undefined, alarm_below: 40 })).toBe(true);
});
