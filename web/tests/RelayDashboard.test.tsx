import { act, cleanup, fireEvent, render, screen, within } from '@testing-library/react';
import { afterEach, beforeEach, describe, expect, it, vi } from 'vitest';
import App from '../src/App';
import { post, useRuntime } from '../src/runtime';
import type { RelayLeg, RelayState, Robot, Run, RuntimeState, Task } from '../src/runtime';

vi.mock('../src/runtime', async (importOriginal) => ({
  ...await importOriginal<typeof import('../src/runtime')>(),
  post: vi.fn(),
  useRuntime: vi.fn(),
}));

const robot = (id: string): Robot => ({
  id, online: true, mode: 'autonomous', policy: 'SCARA IK', hardware: 'MuJoCo',
  pose: [0, 0, 0], joints: {}, cameras: ['other_camera'], recording: false, samples: 0, skills: [],
});
const robots = [robot('courier_east'), robot('loader_five')];
const route: RelayLeg[] = [
  { robot: 'loader_five', skill: 'pick_and_place', source: 'a', target: 'buffer' },
  { robot: 'courier_east', skill: 'pick_and_place', source: 'buffer', target: 'z' },
];
const relay: RelayState = {
  seed: 145, camera: '/api/cameras/station-overview/custom/stream',
  parcel: { name: 'Sample parcel', at: 'a', held_by: null, xyz: [0, 0, 0] },
  stations: [
    { id: 'a', label: 'Arrival dock', blocked: false, reachable_by: ['loader_five'], xyz: [0, 0, 0] },
    { id: 'buffer', label: 'Buffer shelf', blocked: false, reachable_by: robots.map(({ id }) => id), xyz: [1, 0, 0] },
    { id: 'spare', label: 'Spare shelf', blocked: false, reachable_by: robots.map(({ id }) => id), xyz: [1, 1, 0] },
    { id: 'z', label: 'Packing bay', blocked: false, reachable_by: ['courier_east'], xyz: [2, 0, 0] },
  ],
  destination: 'z', route, problem: null, verified: false, run_id: null,
};

function provide(observation: Partial<RelayState> = {}, runs: Run[] = []) {
  const state: RuntimeState = {
    backend: 'relay', revision: 1, robots, runs, locks: {}, quarantine: {}, events: [],
    relay: { ...relay, ...observation },
    agent: { name: 'Workcell planner', tools: ['observe_workcell', 'plan_delivery'], namespaces: ['/loader_five', '/courier_east'] },
  };
  vi.mocked(useRuntime).mockReturnValue({ state, connection: 'live' });
  return state;
}

function task(leg: RelayLeg, index: number, status: Task['status'], progress: number): Task {
  return {
    id: `leg-${index}`, robot: leg.robot, skill: leg.skill,
    params: { source: leg.source, target: leg.target },
    depends_on: index ? [`leg-${index - 1}`] : [], zones: [leg.source, leg.target],
    status, progress, message: '', image_uri: null,
  };
}

async function clickButton(name: string) {
  await act(async () => { fireEvent.click(screen.getByRole('button', { name })); });
}

beforeEach(() => { vi.mocked(post).mockReset().mockResolvedValue(undefined); });
afterEach(cleanup);

describe('parcel relay console', () => {
  it('keeps the fresh camera stream across reconnect, expansion and collapse', async () => {
    const state = provide();
    const { rerender } = render(<App />);
    const previous = screen.getByRole('img', { name: 'Live workcell camera' });
    fireEvent.load(previous);
    vi.mocked(useRuntime).mockReturnValue({ state, connection: 'offline' });
    rerender(<App />);
    expect(screen.queryByRole('img', { name: 'Live workcell camera' })).toBeNull();
    provide();
    rerender(<App />);
    const current = screen.getByRole('img', { name: 'Live workcell camera' });
    expect(current).not.toBe(previous);
    const fresh = current.getAttribute('src');
    expect(fresh).toBe(`${relay.camera}?session=1`);
    await clickButton('Expand workcell camera');
    expect(screen.getByAltText('Live workcell camera').getAttribute('src')).toBe(fresh);
    fireEvent.click(screen.getByLabelText('Close expanded camera'));
    expect(screen.getByAltText('Live workcell camera').getAttribute('src')).toBe(fresh);
  });

  it('shows one workcell camera and the route supplied by observation', async () => {
    provide();
    render(<App />);

    expect(screen.getAllByRole('img').map((image) => image.getAttribute('src'))).toEqual([relay.camera]);
    expect(screen.getByRole('heading', { name: 'Deliver to Packing bay' })).toBeTruthy();
    expect(screen.getByText('Sample parcel')).toBeTruthy();
    expect(screen.getByText('plan_delivery')).toBeTruthy();
    const legs = within(screen.getByRole('list', { name: 'Route legs' })).getAllByRole('listitem');
    expect(legs[0].textContent).toContain('Loader five');
    expect(legs[0].textContent).toContain('Arrival dock');
    expect(legs[1].textContent).toContain('Handoff at Buffer shelf');
    expect(legs[1].textContent).toContain('Courier east');

    await clickButton('Start delivery');
    expect(post).toHaveBeenLastCalledWith('/api/demo', undefined);
    await clickButton('Shuffle scene');
    expect(post).toHaveBeenLastCalledWith('/api/relay/shuffle', {});
  });

  it('verifies a handoff from the observed parcel and allows a reversed route after delivery', async () => {
    const running: Run = {
      id: 'current', goal: 'Deliver a parcel', status: 'running',
      tasks: [task(route[0], 0, 'succeeded', 1), { ...task(route[1], 1, 'running', 0.4), message: 'Approaching parcel' }],
    };
    provide({ run_id: running.id, parcel: { ...relay.parcel, at: 'buffer' }, route: route.slice(1) }, [running]);
    const { rerender } = render(<App />);

    expect(screen.getByText('Ready for handoff at Buffer shelf')).toBeTruthy();
    expect(screen.queryByText('Handoff verified at Buffer shelf')).toBeNull();
    expect(screen.getByRole('progressbar', { name: 'Delivery progress' }).getAttribute('aria-valuenow')).toBe('70');
    expect(screen.getByRole<HTMLButtonElement>('button', { name: 'Shuffle scene' }).disabled).toBe(true);
    expect(screen.getByRole<HTMLButtonElement>('button', { name: 'Block Spare shelf' }).disabled).toBe(true);
    const destination = screen.getByRole<HTMLSelectElement>('combobox', { name: 'Destination' });
    expect(destination.disabled).toBe(true);

    provide({ run_id: running.id, parcel: { ...relay.parcel, at: null, held_by: 'courier_east' }, route: [] }, [running]);
    rerender(<App />);
    expect(screen.getByText('Held by Courier east')).toBeTruthy();
    expect(screen.getByText('Handoff verified at Buffer shelf')).toBeTruthy();
    await clickButton('Cancel delivery');
    expect(post).toHaveBeenLastCalledWith('/api/runs/current/cancel', undefined);

    const delivered: Run = { ...running, status: 'succeeded', tasks: route.map((leg, index) => task(leg, index, 'succeeded', 1)) };
    const atDestination = { ...relay.parcel, at: 'z' };
    provide({ run_id: delivered.id, parcel: atDestination, route: [], verified: true }, [delivered]);
    rerender(<App />);
    expect(screen.getByText('Parcel verified at Packing bay')).toBeTruthy();
    expect(screen.getByRole('heading', { name: 'Completed route' })).toBeTruthy();
    expect(screen.getByRole<HTMLButtonElement>('button', { name: 'Start delivery' }).disabled).toBe(true);

    await act(async () => { fireEvent.change(destination, { target: { value: 'a' } }); });
    expect(post).toHaveBeenLastCalledWith('/api/relay/target', { destination: 'a' });
    const reverseRoute = [...route].reverse().map((leg) => ({ ...leg, source: leg.target, target: leg.source }));
    provide({ parcel: atDestination, destination: 'a', route: reverseRoute }, [delivered]);
    rerender(<App />);
    expect(screen.getByRole('heading', { name: 'Deliver to Arrival dock' })).toBeTruthy();
    expect(screen.queryByRole('heading', { name: 'Completed route' })).toBeNull();
    const legs = within(screen.getByRole('list', { name: 'Route legs' })).getAllByRole('listitem');
    expect(legs[0].textContent).toContain('Courier east');
    expect(legs[1].textContent).toContain('Handoff at Buffer shelf');
    expect(legs[1].textContent).toContain('Loader five');
    expect(screen.getByRole<HTMLButtonElement>('button', { name: 'Start delivery' }).disabled).toBe(false);
  });

  it('requests a pad change, displays a replanned route, and prevents impossible delivery', async () => {
    provide();
    const { rerender } = render(<App />);
    await clickButton('Block Buffer shelf');
    expect(post).toHaveBeenLastCalledWith('/api/relay/pad', { station: 'buffer', blocked: true });

    const alternate = [{ ...route[0], target: 'spare' }, { ...route[1], source: 'spare' }];
    const blocked = [relay.stations[0], { ...relay.stations[1], blocked: true }, ...relay.stations.slice(2)];
    provide({ stations: blocked, route: alternate });
    rerender(<App />);
    expect(screen.getByText('Handoff at Spare shelf')).toBeTruthy();
    expect(screen.queryByRole('option', { name: 'Buffer shelf' })).toBeNull();
    await clickButton('Block Spare shelf');
    expect(post).toHaveBeenLastCalledWith('/api/relay/pad', { station: 'spare', blocked: true });

    const problem = 'No reachable path through the shared shelves.';
    provide({ stations: blocked.map((station) => station.id === 'spare' ? { ...station, blocked: true } : station), route: [], problem });
    rerender(<App />);
    expect(screen.getByRole('alert').textContent).toBe(problem);
    expect(screen.getByRole<HTMLButtonElement>('button', { name: 'Start delivery' }).disabled).toBe(true);
    await clickButton('Unblock Buffer shelf');
    expect(post).toHaveBeenLastCalledWith('/api/relay/pad', { station: 'buffer', blocked: false });
  });

  it('shows remaining travel after an agent stops at the handoff', () => {
    const partial: Run = {
      id: 'to_pad', goal: 'Move to buffer', status: 'succeeded',
      tasks: [task(route[0], 0, 'succeeded', 1)],
    };
    provide({ run_id: partial.id, route: [route[1]], parcel: { ...relay.parcel, at: 'buffer' } }, [partial]);
    render(<App />);
    expect(screen.queryByText('Completed route')).toBeNull();
    expect(screen.getByText('Planned route')).toBeTruthy();
    const legs = screen.getByRole('list', { name: 'Route legs' });
    expect(legs.textContent).toContain('Courier east');
    expect(legs.textContent).not.toContain('Loader five');
    expect(screen.getByRole<HTMLButtonElement>('button', { name: 'Start delivery' }).disabled).toBe(false);
  });

  it('shows only observed MCP calls in reverse order with a link to the trace', () => {
    const state = provide();
    const { rerender } = render(<App />);
    expect(screen.queryByRole('region', { name: 'MCP activity' })).toBeNull();
    state.events = ['list_robots', 'get_world_state', 'dispatch_plan · job', 'started', 'wait_for_event · after 2'].map((message, seq) => ({
      message, seq, at: '2026-02-01T12:13:14Z', kind: seq === 3 ? 'task' : 'tool',
    }));
    rerender(<App />);
    const panel = within(screen.getByRole('region', { name: 'MCP activity' }));
    expect(panel.getByText(state.agent.name)).toBeTruthy();
    expect(panel.getByRole('link', { name: 'Full trace' }).getAttribute('href')).toBe('#events');
    expect(panel.getAllByRole('listitem').map((item) => item.querySelector('code')?.textContent))
      .toEqual(['wait_for_event', 'dispatch_plan', 'get_world_state', 'list_robots']);
  });
});
