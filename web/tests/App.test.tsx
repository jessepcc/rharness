import { act, cleanup, fireEvent, render, screen, within } from '@testing-library/react';
import { afterEach, beforeEach, describe, expect, it, vi } from 'vitest';
import App from '../src/App';
import { demoGoal, demoTasks, post, useRuntime } from '../src/runtime';
import type { Robot, RuntimeState } from '../src/runtime';

vi.mock('../src/runtime', async (importOriginal) => ({
  ...await importOriginal<typeof import('../src/runtime')>(),
  post: vi.fn(),
  useRuntime: vi.fn(),
}));

const arm: Robot = {
  id: 'arm_01', online: true, mode: 'autonomous', policy: 'SCARA', hardware: 'MuJoCo',
  pose: [0.25, 0, 1.5], joints: { shoulder: 0.15 }, cameras: ['camera_3p'], recording: false, samples: 0,
  skills: [{ name: 'sort_blocks', description: 'Sort blocks', zones: ['desk'], zone_param: null, params_schema: {} }],
};

const vacuum: Robot = {
  ...arm, id: 'vacuum_01', policy: 'Raster coverage', joints: {},
  skills: [{
    name: 'vacuum_room', description: 'Clean a floor zone', zones: [], zone_param: 'room',
    params_schema: { properties: { room: { enum: ['desk', 'living_room'] } } },
  }],
};

const sim: RuntimeState = {
  backend: 'sim', revision: 1, robots: [arm, vacuum], runs: [], locks: {}, quarantine: {}, events: [],
  agent: { name: 'Test planner', tools: ['dispatch_plan'], namespaces: ['/arm_01', '/vacuum_01'] },
};

function provide(state: RuntimeState, connection: ReturnType<typeof useRuntime>['connection'] = 'live') {
  vi.mocked(useRuntime).mockReturnValue({ state, connection });
}

async function clickButton(name: string) {
  await act(async () => { fireEvent.click(screen.getByRole('button', { name })); });
}

beforeEach(() => { vi.mocked(post).mockReset().mockResolvedValue(undefined); });
afterEach(cleanup);

describe('operations console', () => {
  it('shows both cameras and the demo dependencies and can start the mission', async () => {
    provide(sim);
    render(<App />);

    expect(screen.getAllByRole('img', { name: /third-person camera/i }).map((image) => image.getAttribute('src'))).toEqual([
      '/api/cameras/arm_01/camera_3p/stream', '/api/cameras/vacuum_01/camera_3p/stream',
    ]);
    expect(screen.getByRole('heading', { name: demoGoal })).toBeTruthy();
    expect(screen.getByText('After Sort blocks + Vacuum living room')).toBeTruthy();
    expect(screen.getByText('Living room')).toBeTruthy();
    await clickButton('Start demo');
    expect(post).toHaveBeenCalledWith('/api/demo', undefined);
  });

  it('disables command controls when the runtime disconnects', async () => {
    provide(sim, 'offline');
    render(<App />);

    expect(screen.getByText('Runtime disconnected. Retrying connection…')).toBeTruthy();
    expect(screen.getByRole<HTMLButtonElement>('button', { name: 'Start demo' }).disabled).toBe(true);
    expect(screen.getByRole<HTMLButtonElement>('button', { name: 'Take over' }).disabled).toBe(true);
    await clickButton('Start demo');
    expect(post).not.toHaveBeenCalled();
  });

  it('shows a failed mission and quarantine and can cancel a different run', async () => {
    provide({
      ...sim,
      quarantine: { arm_01: ['desk'] },
      locks: { desk: 'arm_01' },
      runs: [
        { id: 'older', goal: 'Previous mission', status: 'running', tasks: demoTasks },
        { id: 'newer', goal: 'Latest mission', status: 'failed', tasks: [{ ...demoTasks[0], status: 'failed', message: 'Stop unconfirmed' }] },
      ],
      events: [{ seq: 1, at: '2026-01-01T00:00:00Z', kind: 'safety', message: 'arm_01 quarantined' }],
    });
    render(<App />);

    const mission = within(screen.getByRole('region', { name: 'Mission plan' }));
    expect(mission.getByRole('heading', { name: 'Latest mission' })).toBeTruthy();
    expect(mission.getByText('Stop unconfirmed')).toBeTruthy();
    expect(screen.getByText('Robot quarantine active')).toBeTruthy();
    expect(screen.getByRole('cell', { name: 'arm_01 quarantined' })).toBeTruthy();
    fireEvent.change(mission.getByRole('combobox', { name: 'Select a mission run' }), { target: { value: 'older' } });
    expect(mission.getByRole('heading', { name: 'Previous mission' })).toBeTruthy();
    await clickButton('Cancel mission');
    expect(post).toHaveBeenCalledWith('/api/runs/older/cancel', undefined);
  });

  it('provides manual movement, recording and resume controls for a simulated takeover', async () => {
    provide({ ...sim, robots: [{ ...arm, mode: 'teleop', recording: true, samples: 2 }, vacuum] });
    render(<App />);

    expect(screen.getByRole<HTMLButtonElement>('button', { name: 'Start demo' }).disabled).toBe(true);
    expect(screen.getByRole('link', { name: 'Download recording' }).getAttribute('href')).toBe('/api/robots/arm_01/recording');
    await clickButton('Move leader right');
    expect(post).toHaveBeenLastCalledWith('/api/robots/arm_01/leader', { dx: 0.05, dy: 0 });
    await clickButton('Stop recording');
    expect(post).toHaveBeenLastCalledWith('/api/robots/arm_01/record', { enabled: false });
    await clickButton('Resume autonomy');
    expect(post).toHaveBeenLastCalledWith('/api/robots/arm_01/mode', { mode: 'autonomous' });
  });

  it('offers the ROS demo only when both required robots use MuJoCo and are online', () => {
    provide({ ...sim, backend: 'ros' });
    const { rerender } = render(<App />);

    expect(screen.getByRole<HTMLButtonElement>('button', { name: 'Start demo' }).disabled).toBe(false);
    expect(screen.queryByRole('button', { name: 'Take over' })).toBeNull();
    provide({ ...sim, backend: 'ros', robots: [arm, { ...vacuum, online: false }] });
    rerender(<App />);
    expect(screen.queryByRole('button', { name: 'Start demo' })).toBeNull();
  });
});

it('injects a fault only into a running simulated arm action', async () => {
  provide({ ...sim, runs: [{ id: 'r1', goal: demoGoal, status: 'running', tasks: [{ ...demoTasks[0], status: 'running' }] }] });
  render(<App />);
  await clickButton('Simulate fault');
  expect(post).toHaveBeenCalledWith('/api/robots/arm_01/fault', undefined);
});
