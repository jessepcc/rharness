import argparse
import importlib
from pathlib import Path

import uvicorn

from .api import create_app
from .fleet import Fleet
from .site import Site


class ConsoleServer(uvicorn.Server):
    def __init__(self, fleet: Fleet, *, port: int, web_root: Path | None = None):
        self.fleet = fleet
        app = create_app(fleet, web_root)
        super().__init__(uvicorn.Config(app, host="127.0.0.1", port=port))

    async def shutdown(self, sockets=None):
        # Uvicorn waits for open responses (including MJPEG) before lifespan teardown.
        self.fleet.begin_shutdown()
        await super().shutdown(sockets=sockets)


def load_backend(name: str, args: argparse.Namespace):
    if name == "sim":
        from .sim.backend import SimBackend, parse_roster

        roster = parse_roster(args.fleet) if args.fleet else None
        return SimBackend(speed=args.speed, seed=args.seed, roster=roster)
    if name == "ros":
        from .ros import RosBackend

        return RosBackend()
    if name == "moveit":
        from .moveit import MoveItBackend

        if not args.arm:
            raise ValueError("--backend moveit needs --arm with a settings file")
        return MoveItBackend.from_files(args.arm)
    module, _, factory = name.partition(":")
    if not factory:
        raise ValueError(f"unknown backend {name!r}: use sim, ros, moveit or module:factory")
    return getattr(importlib.import_module(module), factory)()


def main() -> None:
    parser = argparse.ArgumentParser(
        prog="rharness", description="Robot fleet harness: MCP endpoint and operator console"
    )
    parser.add_argument(
        "--backend",
        action="append",
        help="sim, ros, moveit or your own module:factory; repeat to join them in one fleet "
        "(default: moveit with --arm, otherwise sim)",
    )
    parser.add_argument(
        "--arm",
        action="append",
        type=Path,
        help="settings JSON for an arm that runs MoveIt 2; repeat for more arms",
    )
    parser.add_argument(
        "--site", type=Path, help="site JSON: zones, sensors, interlocks, documents"
    )
    parser.add_argument("--seed", type=int, help="reproduce one simulated incident")
    parser.add_argument("--speed", type=float, default=1, help="simulation speed, 0.1 to 20")
    parser.add_argument("--fleet", help="simulated robots, such as scout=2,drone=1,operator=1")
    parser.add_argument("--port", type=int, default=8000)
    parser.add_argument("--agent", help="name shown in the console for the connected agent")
    parser.add_argument("--web-root", type=Path)
    args = parser.parse_args()
    selected = args.backend or (["moveit"] if args.arm else ["sim"])
    if len(set(selected)) != len(selected):
        parser.error("duplicate --backend entries are not allowed")
    if "sim" not in selected and (args.seed is not None or args.fleet or args.speed != 1):
        parser.error("--seed, --speed and --fleet need --backend sim")
    if "moveit" not in selected and args.arm:
        parser.error("--arm needs --backend moveit")
    if not 0 <= args.port < 65536:
        parser.error("--port must be between 0 and 65535")
    if args.seed is not None and not 0 <= args.seed < 2**31:
        parser.error("--seed must be between 0 and 2147483647")
    try:
        site = Site.model_validate_json(args.site.read_bytes()) if args.site else None
        backends = [load_backend(name, args) for name in selected]
    except (ValueError, OSError, ImportError, AttributeError) as exc:
        parser.error(str(exc))
    fleet = Fleet(
        backends[0] if len(backends) == 1 else backends,
        site=site,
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
