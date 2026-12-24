import os
import sys

if sys.platform.startswith("linux"):
    os.environ.setdefault("MUJOCO_GL", "egl")

import pytest
from fakes import Controlled

from rharness.fleet import Fleet


@pytest.fixture
async def fleet():
    """A running fleet of two hand-driven robots."""
    f = Fleet(Controlled(), grace_s=0.1)
    await f.start()
    yield f
    await f.close()
