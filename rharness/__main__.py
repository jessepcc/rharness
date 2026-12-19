import argparse
from pathlib import Path

import uvicorn

from .api import create_app
from .fleet import Fleet


class ConsoleServer(uvicorn.Server):
    def __init__(self, fleet: Fleet, *, port: int, web_root: Path | None = None):
        self.fleet = fleet
        app = create_app(fleet, web_root)
        super().__init__(uvicorn.Config(app, host="127.0.0.1", port=port))

    async def shutdown(self, sockets=None):
        # Uvicorn waits for open responses (including MJPEG) before lifespan teardown.
        self.fleet.begin_shutdown()
        await super().shutdown(sockets=sockets)


def main() -> None:
    parser = argparse.ArgumentParser(description="Local rharness operator console and MCP endpoint")
    parser.add_argument(
        "--backend",
        action="append",
        choices=["relay", "sim", "ros", "interactive"],
        help="backend to mount; repeat to run multiple backends in one fleet (default: relay)",
    )
    parser.add_argument("--sensors", type=Path, help="interactive sensor source JSON file")
    parser.add_argument("--seed", type=int, help="reproduce a relay layout")
    parser.add_argument("--speed", type=float, default=1, help="local simulation speed multiplier")
    parser.add_argument("--port", type=int, default=8000)
    parser.add_argument("--agent", help="display label supplied by the operator")
    parser.add_argument("--web-root", type=Path)
    args = parser.parse_args()
    selected = args.backend or ["relay"]
    if len(set(selected)) != len(selected):
        parser.error("duplicate --backend entries are not allowed")
    if "interactive" in selected and len(selected) > 1:
        parser.error("--backend interactive cannot be combined with other backends")
    if args.sensors and selected != ["interactive"]:
        parser.error("--sensors requires --backend interactive")
    if args.seed is not None and "relay" not in selected:
        parser.error("--seed requires --backend relay")
    if not 0 <= args.port < 65536:
        parser.error("--port must be between 0 and 65535")
    if args.seed is not None and not 0 <= args.seed < 2**31:
        parser.error("--seed must be between 0 and 2147483647")
    if not 0.1 <= args.speed <= 50:
        parser.error("--speed must be between 0.1 and 50")
    backends = []
    for name in selected:
        if name == "relay":
            from .relay import RelayBackend

            backends.append(RelayBackend(speed=args.speed, seed=args.seed))
        elif name == "interactive":
            from pydantic import TypeAdapter

            from .interactive import InteractiveBackend
            from .sensors import SensorSource, SensorStore

            try:
                sources = (
                    TypeAdapter(list[SensorSource]).validate_json(args.sensors.read_bytes())
                    if args.sensors
                    else []
                )
                backends.append(InteractiveBackend(speed=args.speed, sensors=SensorStore(sources)))
            except (ValueError, OSError) as exc:
                parser.error(str(exc))
        elif name == "sim":
            from .sim import SimBackend

            backends.append(SimBackend(speed=args.speed))
        else:
            from .ros import RosBackend

            backends.append(RosBackend())
    fleet = Fleet(
        backends[0] if len(backends) == 1 else backends,
        grace_s=4,
        agent=args.agent or "External MCP agent",
    )
    server = ConsoleServer(fleet, port=args.port, web_root=args.web_root)
    try:
        server.run()
    except KeyboardInterrupt:
        # Like uvicorn.run(), handle the SIGINT re-raised after graceful shutdown.
        if not fleet.closing:
            raise
    if not server.started:
        raise SystemExit(3)


if __name__ == "__main__":
    main()
