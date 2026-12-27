"""Install a built wheel in a temporary environment and smoke-test its UI and API."""

from __future__ import annotations

import html.parser
import json
import os
import socket
import subprocess
import sys
import tempfile
import time
import tomllib
import urllib.error
import urllib.request
import zipfile
from pathlib import Path


class AssetParser(html.parser.HTMLParser):
    def __init__(self) -> None:
        super().__init__()
        self.assets: list[str] = []

    def handle_starttag(self, tag: str, attrs: list[tuple[str, str | None]]) -> None:
        values = dict(attrs)
        attribute = "src" if tag == "script" else "href" if tag == "link" else None
        if attribute and values.get(attribute, "").startswith("/"):
            self.assets.append(values[attribute])


def request(url: str, timeout: float = 2) -> tuple[int, bytes]:
    with urllib.request.urlopen(url, timeout=timeout) as response:
        return response.status, response.read()


def main() -> int:
    if len(sys.argv) != 2:
        raise SystemExit("usage: verify_wheel.py WHEEL_OR_DIST_DIR")
    wheel = Path(sys.argv[1]).resolve()
    if wheel.is_dir():
        version = tomllib.loads(Path("pyproject.toml").read_text())["project"]["version"]
        wheel = wheel / f"rharness-{version}-py3-none-any.whl"
    if not wheel.is_file() or wheel.suffix != ".whl":
        raise SystemExit(f"wheel not found: {wheel}")
    with zipfile.ZipFile(wheel) as archive:
        files = set(archive.namelist())
        metadata_path = next(path for path in files if path.endswith(".dist-info/METADATA"))
        metadata = archive.read(metadata_path).decode("utf-8")
        if "License-Expression: Apache-2.0" not in metadata:
            raise RuntimeError("wheel metadata is missing the Apache-2.0 SPDX license expression")
        if not any(path.endswith(".dist-info/licenses/LICENSE") for path in files):
            raise RuntimeError("wheel is missing its Apache-2.0 license text")
        models = {f"rharness/sim/assets/{name}.xml" for name in ("scout", "drone", "operator")}
        if not models <= files:
            raise RuntimeError("wheel is missing simulator model data")
        if "rharness/web/dist/THIRD-PARTY-NOTICES.txt" not in files:
            raise RuntimeError("wheel is missing runtime library and font notices")
        if "rharness/web/dist/index.html" not in files:
            raise RuntimeError("wheel is missing the built operator console")
        if cached := sorted(p for p in files if "__pycache__" in p or p.endswith(".pyc")):
            raise RuntimeError(f"wheel contains bytecode cache files: {cached}")

    with tempfile.TemporaryDirectory(prefix="rharness-wheel-") as temp:
        root = Path(temp)
        venv = root / "venv"
        subprocess.run([sys.executable, "-m", "venv", str(venv)], check=True)
        python = venv / ("Scripts/python.exe" if os.name == "nt" else "bin/python")
        requirement = f"rharness[sim] @ {wheel.as_uri()}"
        subprocess.run(
            [str(python), "-m", "pip", "install", "--no-cache-dir", requirement], check=True
        )
        cli = venv / ("Scripts/rharness.exe" if os.name == "nt" else "bin/rharness")
        subprocess.run([str(cli), "--help"], cwd=root, check=True)
        reported = subprocess.run(
            [str(cli), "--version"], cwd=root, check=True, capture_output=True, text=True
        ).stdout.strip()
        if reported != f"rharness {version}":
            raise RuntimeError(f"expected 'rharness {version}', got {reported!r}")

        with socket.socket() as sock:
            sock.bind(("127.0.0.1", 0))
            port = sock.getsockname()[1]
        log = (root / "server.log").open("wb")
        env = os.environ.copy()
        env.pop("PYTHONPATH", None)
        server = subprocess.Popen(
            [str(cli), "--port", str(port)],
            cwd=root,
            env=env,
            stdout=log,
            stderr=subprocess.STDOUT,
        )
        base = f"http://127.0.0.1:{port}"
        try:
            deadline = time.monotonic() + 45
            while time.monotonic() < deadline:
                if server.poll() is not None:
                    break
                try:
                    status, page = request(base + "/")
                    if status == 200:
                        break
                except (OSError, urllib.error.URLError):
                    time.sleep(0.25)
            else:
                raise RuntimeError("installed server did not serve the UI within 45 seconds")
            if server.poll() is not None:
                raise RuntimeError(f"installed server exited with status {server.returncode}")
            if b'<div id="root"></div>' not in page:
                raise RuntimeError("server response is not the built console index")

            parser = AssetParser()
            parser.feed(page.decode("utf-8"))
            if not parser.assets:
                raise RuntimeError("built console index references no static assets")
            for asset in parser.assets:
                status, _ = request(base + asset)
                if status != 200:
                    raise RuntimeError(f"console asset returned HTTP {status}: {asset}")

            status, state = request(base + "/api/state")
            robots = json.loads(state)["robots"]
            if status != 200 or len(robots) != 4 or not all(r["online"] for r in robots):
                raise RuntimeError("installed API did not return an online fleet")
            print(f"Wheel install, console assets, and simulator passed: {wheel.name}")
        finally:
            server.terminate()
            try:
                server.wait(timeout=10)
            except subprocess.TimeoutExpired:
                server.kill()
                server.wait()
            log.close()
            if server.returncode not in (0, -15, 143):
                print((root / "server.log").read_text(errors="replace"), file=sys.stderr)

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
