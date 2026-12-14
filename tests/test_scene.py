import importlib
import os
import sys
from contextlib import closing
from itertools import zip_longest

import pytest


@pytest.fixture
def scene():
    if sys.platform.startswith("linux"):
        os.environ.setdefault("MUJOCO_GL", "egl")
    pytest.importorskip("mujoco")
    return importlib.import_module("rharness.scene").Scene()


def dirt_remaining(scene, room):
    return sum(
        body.xpos[2] > 0
        for body in (scene.data.body(i) for i in range(scene.model.nbody))
        if body.name.startswith(f"dirt_{room}_")
    )


def play(scene, robot, skill, params):
    steps = list(scene.plan(robot, skill, params))
    assert [x for x, _ in steps] == sorted(x for x, _ in steps)
    assert steps[-1][0] == 1.0
    return steps


def assert_sorted(scene):
    for color in ("cyan", "amber", "red"):
        block = scene.data.geom(f"{color}_block_geom")
        target = scene.data.site(f"{color}_target").xpos
        assert block.xpos[:2] == pytest.approx(target[:2], abs=0.002)
        assert block.xpos[2] - scene.model.geom(f"{color}_block_geom").size[2] == pytest.approx(
            target[2], abs=0.002
        )


def test_concurrent_skills_and_deterministic_reset(scene):
    initial_qpos = scene.data.qpos.copy()
    initial_mocap = scene.data.mocap_pos.copy()
    initial_desk_dirt = dirt_remaining(scene, "desk")
    assert initial_desk_dirt > 0
    for _ in range(2):
        steps = list(
            zip_longest(
                scene.plan("arm_01", "sort_blocks", {}),
                scene.plan("vacuum_01", "vacuum_room", {"room": "living_room"}),
            )
        )
        assert any(a is not None and a[0] == 1.0 for a, _ in steps)
        assert any(v is not None and v[0] == 1.0 for _, v in steps)
        assert_sorted(scene)
        assert dirt_remaining(scene, "living_room") == 0
        assert dirt_remaining(scene, "desk") == initial_desk_dirt
        play(scene, "vacuum_01", "vacuum_room", {"room": "desk"})
        assert dirt_remaining(scene, "desk") == 0
        desk_edge = scene.data.site("desk_zone").xpos[1] - scene.model.site("desk_zone").size[1]
        assert scene.observe("vacuum_01")[0][1] + 0.216 < desk_edge
        scene.reset()
        assert scene.data.qpos == pytest.approx(initial_qpos)
        assert scene.data.mocap_pos == pytest.approx(initial_mocap)


def test_arm_replans_from_leader_pose_while_holding_block(scene):
    steps = scene.plan("arm_01", "sort_blocks", {})
    for step in steps:
        if step[1] == "Gripped cyan block":
            progress = step[0]
            break
    else:
        pytest.fail("Sort never gripped its first block")

    first_tip = scene.data.site("tool_tip").xpos.copy()
    scene.leader(0.05, -0.03, None)
    second_tip = scene.data.site("tool_tip").xpos.copy()
    assert second_tip[:2] - first_tip[:2] == pytest.approx([0.05, -0.03])
    assert scene.data.body("cyan_block").xpos[:2] == pytest.approx(second_tip[:2])
    remaining = list(steps)
    assert remaining[0] == (progress, "Resuming sort from the current scene")
    assert remaining[-1][0] == 1.0
    assert_sorted(scene)


def test_vacuum_rejects_unreachable_dirt_marker(scene):
    mujoco = importlib.import_module("mujoco")
    marker = int(scene.model.body("dirt_living_room_00").mocapid[0])
    scene.data.mocap_pos[marker, :2] = [5.0, 1.7]
    mujoco.mj_forward(scene.model, scene.data)
    with pytest.raises(ValueError, match="1 dirt markers remain"):
        list(scene.plan("vacuum_01", "vacuum_room", {"room": "living_room"}))


def test_named_cameras_render_and_report_optical_calibration(scene):
    import mujoco
    import numpy as np

    from rharness.rendering import create_renderer

    images = []
    with closing(create_renderer(scene.model, height=320, width=512)) as renderer:
        for robot in ("arm_01", "vacuum_01"):
            renderer.update_scene(scene.data, camera=robot)
            image = renderer.render().copy()
            assert image.shape == (320, 512, 3)
            assert image.std() > 15
            images.append(image)

            xyz, xyzw, field_of_view = scene.camera_calibration(robot)
            camera = scene.data.camera(robot)
            assert xyz == pytest.approx(camera.xpos)
            assert 30 < field_of_view < 60
            matrix = np.empty(9)
            mujoco.mju_quat2Mat(matrix, np.array([xyzw[3], *xyzw[:3]]))
            optical = camera.xmat.reshape(3, 3) * [1, -1, -1]
            assert matrix == pytest.approx(optical.ravel())
    assert not np.array_equal(*images)
