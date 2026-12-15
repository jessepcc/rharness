import argparse
from pathlib import Path
from typing import get_args

import uvicorn

from .api import create_app
from .fleet import Fleet
from .mcp_server import Control


class ConsoleServer(uvicorn.Server):
    def __init__(
        self, fleet: Fleet, *, port: int, web_root: Path | None = None, mcp_control: Control = "all"
    ):
        self.fleet = fleet
        app = create_app(fleet, web_root, mcp_control=mcp_control)
        super().__init__(uvicorn.Config(app, host="127.0.0.1", port=port))

    async def shutdown(self, sockets=None):
        # Uvicorn waits for open responses (including MJPEG) before lifespan teardown.
        self.fleet.begin_shutdown()
        await super().shutdown(sockets=sockets)


def main() -> None:
    parser = argparse.ArgumentParser(description="Local rharness operator console and MCP endpoint")
    parser.add_argument(
        "--backend", choices=["relay", "sim", "ros", "interactive"], default="relay"
    )
    parser.add_argument("--sensors", type=Path, help="interactive sensor source JSON file")
    parser.add_argument("--seed", type=int, help="reproduce a relay layout")
    parser.add_argument("--speed", type=float, default=1, help="local simulation speed multiplier")
    parser.add_argument("--port", type=int, default=8000)
    parser.add_argument("--agent", help="display label supplied by the operator")
    parser.add_argument("--web-root", type=Path)
    parser.add_argument(
        "--mcp-control",
        choices=get_args(Control),
        default="all",
        help="relay MCP dispatch interface (plan also hides the route preview)",
    )
    args = parser.parse_args()
    if args.sensors and args.backend != "interactive":
        parser.error("--sensors requires --backend interactive")
    if args.backend == "interactive" and args.seed is not None:
        parser.error("--seed applies to the relay, the interactive apartment has a fixed layout")
    if args.mcp_control != "all" and args.backend != "relay":
        parser.error("--mcp-control goal or plan requires --backend relay")
    if not 0 <= args.port < 65536:
        parser.error("--port must be between 0 and 65535")
    if args.seed is not None and not 0 <= args.seed < 2**31:
        parser.error("--seed must be between 0 and 2147483647")
    if not 0.1 <= args.speed <= 50:
        parser.error("--speed must be between 0.1 and 50")
    if args.backend == "relay":
        from .relay import RelayBackend

        backend = RelayBackend(speed=args.speed, seed=args.seed)
    elif args.backend == "interactive":
        from pydantic import TypeAdapter

        from .interactive import InteractiveBackend
        from .sensors import SensorSource, SensorStore

        try:
            sources = (
                TypeAdapter(list[SensorSource]).validate_json(args.sensors.read_bytes())
                if args.sensors
                else []
            )
            backend = InteractiveBackend(speed=args.speed, sensors=SensorStore(sources))
        except (ValueError, OSError) as exc:
            parser.error(str(exc))
    elif args.backend == "sim":
        from .sim import SimBackend

        backend = SimBackend(speed=args.speed)
    else:
        from .ros import RosBackend

        backend = RosBackend()
    label = "Reach graph · local" if args.backend == "relay" else "External MCP agent"
    fleet = Fleet(backend, grace_s=4, agent=args.agent or label)
    server = ConsoleServer(
        fleet, port=args.port, web_root=args.web_root, mcp_control=args.mcp_control
    )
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
