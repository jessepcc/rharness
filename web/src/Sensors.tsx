import { useEffect, useRef, useState } from 'react';
import { Gauge, TriangleAlert } from 'lucide-react';
import { alarmed } from './runtime';
import type { Sensor } from './runtime';
import { PanelTitle } from './ui';

const POINTS = 90;

/** Keep about 90 seconds of history per sensor, sampled once a second in the browser. */
function useHistory(sensors: Sensor[]) {
  const history = useRef(new Map<string, number[]>());
  const latest = useRef(sensors);
  latest.current = sensors;
  const [, redraw] = useState(0);
  useEffect(() => {
    const timer = window.setInterval(() => {
      for (const sensor of latest.current) {
        if (sensor.status !== 'fresh' || sensor.value === undefined) continue;
        const values = history.current.get(sensor.id) ?? [];
        values.push(sensor.value);
        if (values.length > POINTS) values.shift();
        history.current.set(sensor.id, values);
      }
      redraw((count) => count + 1);
    }, 1000);
    return () => window.clearInterval(timer);
  }, []);
  return history.current;
}

function Sparkline({ values }: { values: number[] }) {
  if (values.length < 2) return <span className="sparkline" />;
  const low = Math.min(...values);
  const high = Math.max(...values);
  // Give a flat signal a flat line instead of magnifying its noise.
  const span = Math.max(high - low, Math.abs(high) * 0.08, 0.5);
  const middle = (low + high) / 2;
  const at = (value: number, index: number): [number, number] =>
    [(index / (POINTS - 1)) * 78 + 1, 11 - ((value - middle) / span) * 18];
  const points = values.map((value, index) => at(value, index + POINTS - values.length));
  const [x, y] = points[points.length - 1];
  return (
    <svg className="sparkline" viewBox="0 0 82 22" aria-hidden="true">
      <polyline points={points.map((point) => point.map((v) => v.toFixed(1)).join(',')).join(' ')} />
      <circle cx={x} cy={y} r="2" />
    </svg>
  );
}

function Row({ sensor, values }: { sensor: Sensor; values: number[] }) {
  const alarm = alarmed(sensor);
  const range = values.length ? ` · last 90 s: ${Math.min(...values)} to ${Math.max(...values)} ${sensor.unit}` : '';
  return (
    <li className={`sensor ${sensor.status}${alarm ? ' alarm' : ''}`} title={`${sensor.label}${range}`}>
      <span className="sensor-name"><code>{sensor.id}</code>{alarm && <span className="sensor-flag"><TriangleAlert size={11} />Alarm</span>}</span>
      <Sparkline values={values} />
      <span className="sensor-value">
        {sensor.value?.toFixed(sensor.value >= 100 ? 0 : 1)} <small>{sensor.unit}</small>
        {sensor.status === 'stale' && <small> stale</small>}
      </span>
    </li>
  );
}

export default function Sensors({ sensors }: { sensors: Sensor[] }) {
  const scalars = sensors.filter((sensor) => sensor.kind === 'scalar');
  const history = useHistory(scalars);
  const reporting = scalars.filter((sensor) => sensor.status === 'fresh').length;
  const seen = scalars.filter((sensor) => sensor.value !== undefined);
  const silent = scalars.filter((sensor) => sensor.value === undefined);
  return (
    <section className="panel" aria-label="Site sensors" id="sensors">
      <PanelTitle icon={<Gauge size={17} />} title="Site sensors"><span className="online-count">{reporting} / {scalars.length} reporting</span></PanelTitle>
      {scalars.length
        ? <ul className="sensor-grid">{seen.map((sensor) => <Row key={sensor.id} sensor={sensor} values={history.get(sensor.id) ?? []} />)}</ul>
        : <div className="empty compact"><Gauge size={22} />No fixed sensors. Add them with a site file.</div>}
      {silent.length > 0 && <p className="sensor-silent">No reading yet: {silent.map((sensor) => sensor.id).join(', ')}</p>}
    </section>
  );
}
