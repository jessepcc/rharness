from io import BytesIO
from math import dist

import pytest
from PIL import Image, ImageDraw

from benchmarks.desk_policy import CYAN_BIN, EXIT, _cyan_xy, tidy

ARM_PARK = (4.325, 1.795)


def snapshot(cyan_pixel=None):
    image = Image.new("RGB", (512, 320), "#b6a17c")
    draw = ImageDraw.Draw(image)
    draw.rectangle((258, 159, 291, 176), fill="#09738c")  # Matching bin is always visible.
    if cyan_pixel is not None:
        u, v = cyan_pixel
        draw.rectangle((u - 9, v - 8, u + 9, v + 8), fill="#09738c")
    buffer = BytesIO()
    image.save(buffer, "JPEG", quality=90)
    return buffer.getvalue()


@pytest.mark.parametrize(
    ("pixel", "expected_x"),
    [((92, 153), 3.107), ((96, 153), 3.127), ((109, 153), 3.197)],
)
def test_image_position_moves_with_cyan_block(pixel, expected_x):
    xy = _cyan_xy(snapshot(pixel))
    assert xy == pytest.approx([expected_x, 1.517], abs=0.012)


class DeskClient:
    def __init__(self, *frames, first_grip=None, stalled=False):
        self.frames = iter(frames)
        self.first_grip = first_grip
        self.stalled = stalled
        self.revision = 0
        self.positions = {"picker": ARM_PARK, "cleaner": (0.675, -1.239)}
        self.attached = False
        self.actions = []
        self.images = []
        self.grips = 0

    def observation(self):
        return {
            "revision": self.revision,
            "robots": [
                {"id": "unrelated", "online": True, "skills": [{"name": "sort_blocks"}]},
                {
                    "id": "picker",
                    "online": True,
                    "pose": [3.88, 2.12, 0],
                    "attached": self.attached,
                    "skills": [{"name": "move_tool"}, {"name": "suction"}],
                },
                {"id": "cleaner", "online": True, "skills": [{"name": "sweep"}]},
            ],
            "sensors": [],
            "desk": {"park_xy": ARM_PARK},
        }

    async def image(self, tool, **arguments):
        assert (tool, arguments) in [
            ("get_snapshot", {"robot": "picker"}),
            ("read_sensor", {"source_id": "registered_camera"}),
        ]
        self.images.append(tool)
        return next(self.frames)

    async def call(self, tool, **arguments):
        if tool == "get_world_state":
            return self.observation()
        assert tool == "dispatch_skill"
        assert arguments["expected_revision"] == self.revision
        assert arguments["wait"] is True
        self.revision += 1
        robot, skill, params = (arguments[key] for key in ("robot", "skill", "params"))
        xy = self.positions[robot]
        status, reached, steps = "succeeded", True, 1
        if skill == "suction":
            assert robot == "picker"
            if params["enabled"]:
                self.grips += 1
                if self.grips == 1 and self.first_grip is not None:
                    status, steps = self.first_grip
                else:
                    self.attached = True
            else:
                assert xy == CYAN_BIN and self.attached
                self.attached = False
        else:
            target = (params["x"], params["y"])
            if robot == "cleaner":
                assert skill == "sweep"
                assert self.positions["picker"] == ARM_PARK and not self.attached
            else:
                assert skill == "move_tool"
            limit = 0.4 if robot == "picker" else 1.0
            distance = dist(xy, target)
            reached = distance <= limit and not self.stalled
            if reached:
                xy = target
            elif not self.stalled:
                xy = tuple(a + (b - a) * limit / distance for a, b in zip(xy, target, strict=True))
            steps = 1 if reached else 20
            self.positions[robot] = xy
        self.actions.append((robot, skill, params, reached))
        return {
            "status": status,
            "feedback": {"steps": steps, "reached": reached, "attached": self.attached, "xy": xy},
            "world": self.observation(),
        }


async def test_policy_waits_for_bounded_moves_and_sweeps_only_after_arm_parks():
    client = DeskClient(snapshot((96, 153)))
    result = await tidy(client)
    assert result["actions"] == len(client.actions)
    assert result["observation"]["revision"] == client.revision
    assert client.images == ["get_snapshot"]
    assert client.positions == {"picker": ARM_PARK, "cleaner": EXIT}
    assert any(not action[-1] for action in client.actions)
    sweep_rows = {
        params["y"]
        for _, skill, params, reached in client.actions
        if skill == "sweep" and reached and params["y"] > EXIT[1]
    }
    assert len(sweep_rows) == 6


async def test_grip_miss_reaims_only_from_a_fresh_changed_image():
    client = DeskClient(snapshot((96, 153)), snapshot((109, 153)), first_grip=("failed", 1))
    result = await tidy(client, camera="registered_camera")
    assert client.grips == 2
    assert client.images == ["read_sensor", "get_snapshot"]
    assert result["pick_xy"][0] == pytest.approx(3.197, abs=0.012)


async def test_unchanged_image_after_grip_miss_aborts_before_sweep():
    frame = snapshot((96, 153))
    client = DeskClient(frame, frame, first_grip=("failed", 1))
    with pytest.raises(RuntimeError, match="did not identify a new aim point"):
        await tidy(client)
    assert client.grips == 1
    assert {action[0] for action in client.actions} == {"picker"}


@pytest.mark.parametrize(("status", "steps"), [("cancelled", 1), ("failed", 0)])
async def test_unconfirmed_grip_does_not_retry(status, steps):
    client = DeskClient(snapshot((96, 153)), first_grip=(status, steps))
    with pytest.raises(RuntimeError, match=status):
        await tidy(client)
    assert client.grips == 1
    assert client.images == ["get_snapshot"]


async def test_missing_block_does_not_act_despite_visible_bin():
    client = DeskClient(snapshot())
    with pytest.raises(RuntimeError, match="not detected"):
        await tidy(client)
    assert client.actions == []


async def test_stalled_arm_exits_without_gripping_or_sweeping():
    client = DeskClient(snapshot((96, 153)), stalled=True)
    with pytest.raises(RuntimeError, match="no progress"):
        await tidy(client)
    assert len(client.actions) == 2
    assert {action[1] for action in client.actions} == {"move_tool"}


async def test_existing_grasp_stops_policy_before_motion():
    client = DeskClient()
    client.attached = True
    with pytest.raises(RuntimeError, match="empty gripper"):
        await tidy(client)
    assert not client.actions
