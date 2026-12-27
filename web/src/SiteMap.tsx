import { displayName } from './runtime';
import type { Entity, RuntimeState, Sensor, Zone } from './runtime';

const WATCHED = 3; // Readings listed inside one zone.

function reading(sensor: Sensor) {
  if (sensor.status !== 'fresh' || sensor.value === undefined) return '—';
  return `${sensor.value.toFixed(sensor.value >= 100 ? 0 : 1)} ${sensor.unit}`;
}

function ZoneShape({ zone, state }: { zone: Zone & { rect: number[] }; state: RuntimeState }) {
  const [x0, y0, x1, y1] = zone.rect;
  const denied = state.entry[zone.id];
  const holder = state.locks[zone.id];
  // Once the holder has arrived, its own marker says so.
  const awaited = holder && !state.robots.find((robot) => robot.id === holder)?.occupied_zones.includes(zone.id);
  const gateIds = [...new Set(state.site.interlocks.filter((item) => item.zone === zone.id).flatMap((item) => item.sensors))];
  const gates = gateIds.flatMap((id) => state.sensors.find((sensor) => sensor.id === id) ?? []);
  const others = state.sensors.filter((sensor) =>
    sensor.zone === zone.id && sensor.kind === 'scalar' && !gates.some((gate) => gate.id === sensor.id));
  const shown = [...gates, ...others].slice(0, WATCHED);
  // Write on the side of the zone away from its valves and other fixtures.
  const fixtures = state.entities.filter(({ pose: [x, y] }) => x >= x0 && x <= x1 && y >= y0 && y <= y1);
  const crowdedTop = fixtures.reduce((sum, { pose }) => sum + pose[1] - (y0 + y1) / 2, 0) > 0;
  const top = crowdedTop ? -y0 - 0.25 - shown.length * 0.4 : -y1 + 0.55;
  return (
    <g className={`map-zone${denied ? ' denied' : ''}${holder ? ' held' : ''}`}>
      <title>{denied ? `${zone.label}: entry closed. ${denied}` : holder ? `${zone.label}: held by ${holder}` : `${zone.label}: open`}</title>
      <rect x={x0 + 0.06} y={-y1 + 0.06} width={x1 - x0 - 0.12} height={y1 - y0 - 0.12} rx={0.14} />
      <text x={x0 + 0.25} y={top} className="map-zone-name">{zone.label}</text>
      <text x={x1 - 0.25} y={top} className="map-zone-state" textAnchor="end">{denied ? '⊘ entry closed' : awaited ? `● ${displayName(holder)}` : ''}</text>
      {shown.map((sensor, row) => (
        <text key={sensor.id} x={x0 + 0.25} y={top + (row + 1) * 0.4} className="map-reading">
          <tspan className="map-reading-name">{sensor.id} </tspan>{reading(sensor)}
        </text>
      ))}
    </g>
  );
}

function Marker({ entity }: { entity: Entity }) {
  const [x, y] = entity.pose;
  const position = typeof entity.attributes.position === 'string' ? entity.attributes.position : undefined;
  const tone = position === 'closed' ? 'closed' : position === 'open' ? 'open' : 'unknown';
  return (
    <g className={`map-entity ${tone}`} transform={`translate(${x} ${-y})`}>
      <title>{`${entity.label}${position ? `: ${position}` : ''}`}</title>
      {entity.kind === 'valve'
        ? <path d="M-.32 -.24 L0 0 L-.32 .24 Z M.32 -.24 L0 0 L.32 .24 Z" />
        : <circle r={0.13} />}
      <text y={-0.38} textAnchor="middle">{entity.kind === 'valve' ? `${entity.id}${tone === 'closed' ? ' closed' : tone === 'unknown' ? ' ?' : ''}` : ''}</text>
    </g>
  );
}

/** A schematic of any site whose zones have rectangles, with live robots, entry rules and valves. */
export default function SiteMap({ state }: { state: RuntimeState }) {
  const zones = state.site.zones.filter((zone): zone is Zone & { rect: number[] } => zone.rect?.length === 4);
  const placed = state.robots.filter((robot) => robot.pose.length >= 2);
  const entities = state.entities.filter((entity) => entity.pose.length >= 2);
  const xs = [...zones.flatMap(({ rect }) => [rect[0], rect[2]]), ...placed.map(({ pose }) => pose[0])];
  const ys = [...zones.flatMap(({ rect }) => [rect[1], rect[3]]), ...placed.map(({ pose }) => pose[1])];
  if (!xs.length) return <div className="empty compact">No zones or robot positions to draw</div>;
  const [left, right, bottom, top] = [Math.min(...xs) - 0.9, Math.max(...xs) + 1.1, Math.min(...ys) - 0.5, Math.max(...ys) + 0.5];
  return (
    <svg className="site-map" viewBox={`${left} ${-top} ${right - left} ${top - bottom}`} role="img" aria-label="Site map with zones, valves and robots">
      {zones.map((zone) => <ZoneShape key={zone.id} zone={zone} state={state} />)}
      {entities.map((entity) => <Marker key={entity.id} entity={entity} />)}
      {placed.map((robot) => (
        <g key={robot.id} className={`map-robot${robot.online ? '' : ' offline'}`} transform={`translate(${robot.pose[0]} ${-robot.pose[1]})`}>
          <title>{robot.id}</title>
          <circle r={0.3} />
          <path d="M.16 0 L-.1 -.13 L-.1 .13 Z" transform={`rotate(${(-(robot.pose[2] ?? 0) * 180) / Math.PI})`} />
          <text x={robot.pose[0] > right - 2 ? -0.42 : 0.42} y={0.13} textAnchor={robot.pose[0] > right - 2 ? 'end' : 'start'}>{robot.id}</text>
        </g>
      ))}
    </svg>
  );
}
