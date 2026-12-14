import { useEffect, useState } from 'react';

export interface Robot {
  id: string;
  online: boolean;
  policy: string;
  mode: 'autonomous' | 'teleop';
  hardware: string;
  pose: number[];
  joints: Record<string, number>;
  skills: {
    name: string;
    description: string;
    zones: string[];
    zone_param: string | null;
    params_schema: { properties?: Record<string, { enum?: unknown[] }> };
  }[];
  cameras: string[];
  recording: boolean;
  samples: number;
}

export interface Task {
  id: string;
  robot: string;
  skill: string;
  depends_on: string[];
  zones: string[];
  status: 'queued' | 'running' | 'cancelling' | 'cancelled' | 'blocked' | 'failed' | 'succeeded' | 'timed_out';
  progress: number;
  message: string;
  image_uri: string | null;
  params?: Record<string, unknown>;
}

export interface Run {
  id: string;
  goal: string;
  status: 'running' | 'succeeded' | 'failed' | 'cancelled';
  tasks: Task[];
}

export interface RuntimeEvent {
  seq: number;
  at: string;
  kind: string;
  message: string;
}

export interface RelayStation {
  id: string;
  label: string;
  blocked: boolean;
  reachable_by: string[];
  xyz: number[];
}

export interface RelayLeg {
  robot: string;
  skill: string;
  source: string;
  target: string;
}

export interface RelayState {
  seed: number;
  camera: string;
  parcel: { name: string; at: string | null; held_by: string | null; xyz: number[] };
  stations: RelayStation[];
  destination: string;
  route: RelayLeg[];
  problem: string | null;
  verified: boolean;
  run_id: string | null;
}

export interface RuntimeState {
  backend: 'sim' | 'ros' | 'relay';
  revision: number;
  agent: { name: string; tools: string[]; namespaces: string[] };
  robots: Robot[];
  runs: Run[];
  locks: Record<string, string>;
  quarantine: Record<string, string[]>;
  events: RuntimeEvent[];
  relay?: RelayState;
}

export function useRuntime() {
  const [state, setState] = useState<RuntimeState>();
  const [connection, setConnection] = useState<'connecting' | 'live' | 'polling' | 'offline'>('connecting');

  useEffect(() => {
    let disposed = false;
    let socket: WebSocket | undefined;
    let retry: number | undefined;
    let poll: number | undefined;
    let receivedLive = false;
    let lastRevision = -1;
    const controller = new AbortController();

    const pollState = async () => {
      if (disposed || receivedLive) return;
      try {
        const response = await fetch('/api/state', { signal: controller.signal, cache: 'no-store' });
        if (!response.ok) throw new Error('Snapshot unavailable');
        const next: RuntimeState = await response.json();
        if (disposed || receivedLive) return;
        setState(next);
        setConnection('polling');
      } catch {
        if (!disposed && !receivedLive) setConnection('offline');
      }
      if (!disposed && !receivedLive) poll = window.setTimeout(pollState, 2000);
    };

    const connect = () => {
      receivedLive = false;
      lastRevision = -1;
      const scheme = window.location.protocol === 'https:' ? 'wss:' : 'ws:';
      socket = new WebSocket(`${scheme}//${window.location.host}/ws`);
      socket.onmessage = (event) => {
        if (disposed) return;
        try {
          const next: RuntimeState = JSON.parse(event.data as string);
          if (!Array.isArray(next.robots) || typeof next.revision !== 'number' || next.revision < lastRevision) return;
          lastRevision = next.revision;
          receivedLive = true;
          window.clearTimeout(poll);
          setState(next);
          setConnection('live');
        } catch {
          socket?.close();
        }
      };
      socket.onclose = () => {
        if (disposed) return;
        if (receivedLive) void pollStateAfterDisconnect();
        else setConnection((current) => current === 'connecting' ? 'offline' : current);
        retry = window.setTimeout(connect, 1500);
      };
      socket.onerror = () => socket?.close();
    };

    const pollStateAfterDisconnect = () => {
      receivedLive = false;
      setConnection('offline');
      return pollState();
    };

    connect();
    void pollState();
    return () => {
      disposed = true;
      controller.abort();
      window.clearTimeout(retry);
      window.clearTimeout(poll);
      socket?.close();
    };
  }, []);

  return { state, connection };
}

export async function post(path: string, body?: object) {
  const response = await fetch(path, {
    method: 'POST',
    headers: { 'Content-Type': 'application/json' },
    body: body === undefined ? undefined : JSON.stringify(body),
  });
  if (!response.ok) {
    const result: { detail?: unknown } = await response.json().catch(() => ({}));
    throw new Error(typeof result.detail === 'string' ? result.detail : `Request failed (${response.status})`);
  }
}

export const displayName = (value: string) => {
  const text = value.replace(/[_-]+/g, ' ');
  return text.charAt(0).toUpperCase() + text.slice(1);
};

export function robotName(id: string) {
  if (id === 'arm_01') return 'Robot arm';
  if (id === 'vacuum_01') return 'Robot vacuum';
  return displayName(id);
}

export function taskName(task: Task) {
  if (task.skill === 'vacuum_room' && task.zones.includes('living_room')) return 'Vacuum living room';
  if (task.skill === 'vacuum_room' && task.zones.includes('desk')) return 'Vacuum desk area';
  return displayName(task.skill);
}

export function taskLayers(tasks: Task[]) {
  const layers: Task[][] = [];
  const added = new Set<string>();
  const known = new Set(tasks.map((task) => task.id));
  let remaining = tasks;
  while (remaining.length) {
    const ready = remaining.filter((task) => task.depends_on.every((dependency) => added.has(dependency) || !known.has(dependency)));
    if (!ready.length) {
      layers.push(remaining);
      break;
    }
    layers.push(ready);
    ready.forEach((task) => added.add(task.id));
    remaining = remaining.filter((task) => !added.has(task.id));
  }
  return layers;
}

export const demoGoal = 'Tidy the desk and vacuum the floor';

export const demoTasks: Task[] = [
  { id: 'sort-desk', robot: 'arm_01', skill: 'sort_blocks', depends_on: [], zones: ['desk'], status: 'queued', progress: 0, message: '', image_uri: null },
  { id: 'vacuum-living-room', robot: 'vacuum_01', skill: 'vacuum_room', depends_on: [], zones: ['living_room'], status: 'queued', progress: 0, message: '', image_uri: null },
  { id: 'vacuum-desk', robot: 'vacuum_01', skill: 'vacuum_room', depends_on: ['sort-desk', 'vacuum-living-room'], zones: ['desk'], status: 'queued', progress: 0, message: '', image_uri: null },
];
