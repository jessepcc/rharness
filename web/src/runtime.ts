import { useEffect, useState } from 'react';

export interface Robot {
  id: string;
  online: boolean;
  policy: string;
  mode: 'autonomous' | 'teleop';
  hardware: string;
  ratings: string[];
  cameras: string[];
  pose: number[];
  joints: Record<string, number>;
  occupied_zones: string[];
  skills: { name: string; description: string }[];
}

export type TaskStatus =
  | 'queued' | 'running' | 'verifying' | 'cancelling'
  | 'succeeded' | 'failed' | 'timed_out' | 'cancelled' | 'blocked';

export interface Task {
  id: string;
  robot: string;
  skill: string;
  params: Record<string, unknown>;
  depends_on: string[];
  zones: string[];
  status: TaskStatus;
  progress: number;
  message: string;
  image_uri: string | null;
  expect: string[];
  checks: { check: string; measured: unknown; passed: boolean }[];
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

export interface Sensor {
  id: string;
  kind: 'scalar' | 'camera';
  label: string;
  unit: string;
  zone?: string;
  provenance: string;
  status: 'fresh' | 'stale' | 'missing';
  value?: number;
  captured_at?: number;
  alarm_above?: number;
  alarm_below?: number;
}

export interface Entity {
  id: string;
  kind: string;
  label: string;
  zone: string | null;
  pose: number[];
  attributes: Record<string, unknown>;
}

export interface Zone { id: string; label: string; rect?: number[] }

export interface Mission {
  seed: number;
  armed: boolean;
  elapsed_s: number;
  isolated: boolean;
  leak_m3h: number;
  released_m3: number;
  exposure_s: number;
  outage_s: number;
  valve_moves: number;
  supplied: boolean[];
}

export interface RuntimeState {
  backend: string;
  revision: number;
  agent: { name: string; tools: string[] };
  robots: Robot[];
  runs: Run[];
  sensors: Sensor[];
  entities: Entity[];
  site: {
    name: string;
    goal: string;
    zones: Zone[];
    interlocks: { zone: string; sensors: string[]; below: number; exempt: string | null }[];
    documents: { id: string; title: string; text: string }[];
  };
  entry: Record<string, string>;
  locks: Record<string, string>;
  quarantine: Record<string, string[]>;
  events: RuntimeEvent[];
  mission?: Mission;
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

/** True when a fresh reading is beyond one of its alarm limits. */
export const alarmed = (sensor: Sensor) =>
  sensor.status === 'fresh' && sensor.value !== undefined &&
  ((sensor.alarm_above !== undefined && sensor.value > sensor.alarm_above) ||
    (sensor.alarm_below !== undefined && sensor.value < sensor.alarm_below));

export type Perform = (path: string, body?: object) => void;
