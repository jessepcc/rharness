"""X5 kinematic fixture, independent of SciPy and Isaac Sim."""

from pathlib import Path

import pytest


@pytest.fixture
def urdf(tmp_path: Path) -> Path:
    # Kinematic chain only, dimensions from Assets/Robots/x5/X5A.urdf.
    joints = [
        ("0 0 .0605", "0", "0 0 1"),
        (".02 0 .04", "0", "0 1 0"),
        ("-.264 0 0", "3.1416", "0 1 0"),
        (".245 0 -.056", "0", "0 1 0"),
        (".06775 .0005 -.0865", "0", "0 0 1"),
        (".02895 0 .0865", "-3.1416", "1 0 0"),
    ]
    parts = []
    for i, (xyz, roll, axis) in enumerate(joints, start=1):
        limit = 3.14 if i == 6 else 10
        parts.append(
            f'<joint name="joint{i}" type="revolute"><origin xyz="{xyz}" rpy="{roll} 0 0"/>'
            f'<axis xyz="{axis}"/><limit lower="{-limit}" upper="{limit}" velocity="1000"/></joint>'
        )
    path = tmp_path / "x5.urdf"
    path.write_text("<robot>" + "".join(parts) + "</robot>")
    return path
