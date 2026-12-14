import argparse
from pathlib import Path

import uvicorn

from .api import create_app
from .fleet import Fleet


def main() -> None:
    parser = argparse.ArgumentParser(description="Local rharness operator console and MCP endpoint")
    parser.add_argument("--backend", choices=["sim", "ros"], default="sim")
    parser.add_argument("--speed", type=float, default=1, help="local simulation speed multiplier")
    parser.add_argument("--port", type=int, default=8000)
    parser.add_argument(
        "--agent", default="External MCP agent", help="display label supplied by the operator"
    )
    parser.add_argument("--web-root", type=Path)
    args = parser.parse_args()
    if args.backend == "sim":
        from .sim import SimBackend

        backend = SimBackend(speed=args.speed)
    else:
        from .ros import RosBackend

        backend = RosBackend()
    fleet = Fleet(backend, grace_s=4, agent=args.agent)
    uvicorn.run(create_app(fleet, args.web_root), host="127.0.0.1", port=args.port)


if __name__ == "__main__":
    main()
