"""Deterministic MuJoCo scene and verified scripts for the two virtual robots."""

from collections.abc import Iterator
from math import acos, atan2, cos, hypot, pi, sin, tau
from pathlib import Path

import mujoco
import numpy as np

from .contracts import Entity

ARM = "arm_01"
VACUUM = "vacuum_01"
BLOCKS = ("cyan", "amber", "red")
ZONE_ROWS = {"living_room": 7, "desk": 6}
ZONE_FRAMES = {"living_room": 224, "desk": 128}
TRAVEL_HEIGHT = 1.016
TABLE_BLOCK_Z = 0.835
CUP_OFFSET = 0.052
CLEANING_RADIUS = 0.216
BLOCK_CLEARANCE = 0.112
ARM_PARK_OFFSET = (0.355, 0.155)
# Desk floor mat centre x, centre y, half x, half y. Matches the desk_zone site.
DESK_ZONE = (4.045, -0.070, 0.701, 0.778)
ARM_JOINTS = ("shoulder_pan", "elbow_pan", "tool_slide")
VACUUM_JOINTS = ("base_x", "base_y", "base_yaw", "left_wheel", "right_wheel")


def _short_angle(angle: float) -> float:
    return (angle + pi) % tau - pi


class Scene:
    """A single scene. Serialize access to its data, including rendering."""

    def __init__(self) -> None:
        path = Path(__file__).with_name("assets") / "scene.xml"
        self.model = mujoco.MjModel.from_xml_path(str(path))
        self.data = mujoco.MjData(self.model)
        self._arm_origin = self.model.body("arm_base").pos.copy()
        self._bench_origin = self.model.body("bench").pos[:2].copy()
        self._arm_park = self._bench_origin + ARM_PARK_OFFSET
        self._vacuum_origin = self.model.body("vacuum_base").pos.copy()
        self._arm_links = (
            float(self.model.body("arm_elbow").pos[0]),
            float(self.model.body("arm_tool").pos[0]),
        )
        self._block_ids = {
            color: int(self.model.body(f"{color}_block").mocapid[0]) for color in BLOCKS
        }
        self._dirt = {
            room: tuple(
                (body.name, int(body.mocapid[0]))
                for body in (self.model.body(i) for i in range(self.model.nbody))
                if body.name.startswith(f"dirt_{room}_")
            )
            for room in ZONE_ROWS
        }
        self._arm_revision = 0
        self._held: str | None = None
        self._indicators = {
            ARM: self.model.geom("suction_indicator").rgba.copy(),
            VACUUM: self.model.geom("vacuum_indicator").rgba.copy(),
        }
        mujoco.mj_forward(self.model, self.data)
        self._slide_origin_z = float(self.data.site("tool_tip").xpos[2])
        self.reset()

    def reset(self) -> None:
        self._held = None
        self._arm_revision += 1
        mujoco.mj_resetData(self.model, self.data)
        self._indicator(ARM, False)
        self._indicator(VACUUM, False)
        self._set_tool((*self._arm_park, TRAVEL_HEIGHT))

    def plan(self, robot: str, skill: str, params: dict) -> Iterator[tuple[float, str]]:
        if robot == ARM and skill == "sort_blocks" and not params:
            return self._sort()
        if robot == VACUUM and skill == "vacuum_room" and set(params) == {"room"}:
            room = params["room"]
            if isinstance(room, str) and room in ZONE_ROWS:
                return self._vacuum(room)
            raise ValueError(f"Unknown cleaning zone {room!r}")
        raise ValueError(f"Unsupported skill or parameters for {robot}: {skill}")

    def entities(self) -> list[Entity]:
        """Objects an agent can plan around. Positions are ground truth in this simulator."""
        found = []
        for color in BLOCKS:
            target = self.data.site(f"{color}_target").xpos
            found.append(
                Entity(
                    id=f"{color}_block",
                    kind="block",
                    label=f"{color} block",
                    zone="desk",
                    pose=[round(float(v), 4) for v in self._block_position(color)],
                    held_by=ARM if self._held == color else None,
                    attributes={
                        "color": color,
                        "sorted": self._sorted(color),
                        "target_xyz": [round(float(v), 4) for v in target],
                    },
                )
            )
        for room, markers in self._dirt.items():
            remaining = sum(1 for name, _ in markers if self.data.body(name).xpos[2] > 0)
            found.append(
                Entity(
                    id=f"debris_{room}",
                    kind="debris_zone",
                    label=f"{room.replace('_', ' ')} debris",
                    zone=room,
                    attributes={"remaining": remaining, "total": len(markers)},
                )
            )
        return found

    def occupied_zones(self, robot: str) -> frozenset[str]:
        """Zones this robot still occupies, whether or not a skill is running."""
        if robot == ARM:
            tip = self.data.site("tool_tip").xpos[:2]
            parked = self._held is None and float(np.linalg.norm(tip - self._arm_park)) <= 1e-3
            return frozenset() if parked else frozenset({"desk"})
        x, y = self.data.body("vacuum_base").xpos[:2]
        inside = (
            abs(x - DESK_ZONE[0]) <= DESK_ZONE[2] + CLEANING_RADIUS
            and abs(y - DESK_ZONE[1]) <= DESK_ZONE[3] + CLEANING_RADIUS
        )
        return frozenset({"desk"}) if inside else frozenset()

    def observe(self, robot: str) -> tuple[list[float], dict[str, float]]:
        if robot == ARM:
            pose = [float(self._arm_origin[0]), float(self._arm_origin[1]), 0.0]
            names = ARM_JOINTS
        elif robot == VACUUM:
            pos = self.data.body("vacuum_base").xpos
            pose = [float(pos[0]), float(pos[1]), _short_angle(self._joint("base_yaw"))]
            names = VACUUM_JOINTS
        else:
            raise ValueError(f"Unknown robot {robot!r}")
        return pose, {name: self._joint(name) for name in names}

    def camera_calibration(self, robot: str) -> tuple[list[float], list[float], float]:
        """Return world-space position and optical xyzw orientation, and vertical FoV."""
        camera = self.data.camera(robot)
        rotation = camera.xmat.reshape(3, 3).copy()
        rotation[:, 1:] *= -1  # MuJoCo uses x right, y up, z back.
        wxyz = np.empty(4)
        mujoco.mju_mat2Quat(wxyz, rotation.ravel())
        return (
            camera.xpos.tolist(),
            wxyz[[1, 2, 3, 0]].tolist(),
            float(self.model.camera(robot).fovy[0]),
        )

    def leader(self, dx: float, dy: float, grip: bool | None) -> None:
        """Move in the tabletop plane and operate the simulated suction tool."""
        tip = self.data.site("tool_tip").xpos.copy()
        movement = np.clip([dx, dy], -0.05, 0.05)
        tip[:2] = np.clip(
            tip[:2] + movement,
            self._bench_origin + [-0.87, -0.30],
            self._bench_origin + [0.72, 0.18],
        )
        offset = tip[:2] - self._arm_origin[:2]
        distance = float(np.linalg.norm(offset))
        tip[:2] = self._arm_origin[:2] + offset * min(1.0, 0.989 / distance)
        tip[2] = TRAVEL_HEIGHT
        self._arm_revision += 1
        self._set_tool(tip)

        if grip is True and self._held is None:
            color = min(
                BLOCKS,
                key=lambda block: np.linalg.norm(self._block_position(block)[:2] - tip[:2]),
            )
            position = self._block_position(color)
            if np.linalg.norm(position[:2] - tip[:2]) < 0.078:
                self._set_tool((position[0], position[1], position[2] + CUP_OFFSET))
                self._attach(color)
                self._set_tool((position[0], position[1], TRAVEL_HEIGHT))
        elif grip is False and self._held is not None:
            release = self._manual_release(tip[:2])
            if self._available(self._held, release):
                self._set_tool((release[0], release[1], release[2] + CUP_OFFSET))
                self._release(release)
                self._set_tool((release[0], release[1], TRAVEL_HEIGHT))

    def stop(self, robot: str) -> None:
        if robot == ARM and self._held is not None:
            tip = self.data.site("tool_tip").xpos.copy()
            release = self._manual_release(tip[:2])
            if self._available(self._held, release):
                self._set_tool((release[0], release[1], release[2] + CUP_OFFSET))
                self._release(release)
                self._set_tool((release[0], release[1], TRAVEL_HEIGHT))
        elif robot == VACUUM:
            self._indicator(VACUUM, False)

    def _joint(self, name: str) -> float:
        return float(self.data.joint(name).qpos[0])

    def _indicator(self, robot: str, active: bool) -> None:
        geom = "suction_indicator" if robot == ARM else "vacuum_indicator"
        self.model.geom(geom).rgba[:] = (
            (0.20, 0.95, 0.49, 1.0) if active else self._indicators[robot]
        )

    def _set_tool(self, destination: tuple[float, float, float] | np.ndarray) -> None:
        x, y, z = destination
        dx, dy = x - self._arm_origin[0], y - self._arm_origin[1]
        first, second = self._arm_links
        elbow_cos = (dx * dx + dy * dy - first * first - second * second) / (2 * first * second)
        if not -1.0 <= elbow_cos <= 1.0:
            raise ValueError("Arm target lies outside the SCARA workspace")
        elbow = -acos(elbow_cos)
        shoulder = atan2(dy, dx) - atan2(second * sin(elbow), first + second * cos(elbow))
        previous = self._joint("shoulder_pan")
        slide = self._slide_origin_z - z
        slide_min, slide_max = self.model.joint("tool_slide").range
        if not slide_min <= slide <= slide_max:
            raise ValueError("Arm target exceeds the tool slide range")
        self.data.joint("shoulder_pan").qpos[0] = previous + _short_angle(shoulder - previous)
        self.data.joint("elbow_pan").qpos[0] = elbow
        self.data.joint("tool_slide").qpos[0] = slide
        if self._held is not None:
            self.data.mocap_pos[self._block_ids[self._held]] = (x, y, z - CUP_OFFSET)
        mujoco.mj_forward(self.model, self.data)

    def _block_position(self, color: str) -> np.ndarray:
        return self.data.body(f"{color}_block").xpos.copy()

    def _target(self, color: str) -> np.ndarray:
        position = self.data.site(f"{color}_target").xpos.copy()
        position[2] += self.model.geom(f"{color}_block_geom").size[2]
        return position

    def _arm_move(self, target: np.ndarray, frames: int, label: str) -> Iterator[str]:
        origin = self.data.site("tool_tip").xpos.copy()
        for tick in range(1, frames + 1):
            t = tick / frames
            fraction = t * t * (3 - 2 * t)
            self._set_tool(origin + (target - origin) * fraction)
            yield label

    def _attach(self, color: str) -> None:
        position = self._block_position(color)
        contact = position + [0.0, 0.0, CUP_OFFSET]
        tip = self.data.site("tool_tip").xpos
        if self._held is not None or np.linalg.norm(tip - contact) > 0.003:
            raise ValueError(f"Could not acquire the {color} block at the tool tip")
        self._held = color
        self._indicator(ARM, True)

    def _release(self, position: np.ndarray) -> None:
        if self._held is None or not self._available(self._held, position):
            raise ValueError("No clear placement at the tool tip")
        self.data.mocap_pos[self._block_ids[self._held]] = position
        self._held = None
        self._indicator(ARM, False)
        mujoco.mj_forward(self.model, self.data)

    def _available(self, color: str, position: np.ndarray) -> bool:
        return all(
            other == color
            or np.any(np.abs(self._block_position(other)[:2] - position[:2]) >= BLOCK_CLEARANCE)
            for other in BLOCKS
        )

    def _manual_release(self, xy: np.ndarray) -> np.ndarray:
        nearest = min(
            (self._target(color) for color in BLOCKS),
            key=lambda target: np.linalg.norm(target[:2] - xy),
        )
        if np.linalg.norm(nearest[:2] - xy, np.inf) < 0.137:
            return nearest
        return np.array([*xy, TABLE_BLOCK_Z])

    def _sorted(self, color: str) -> bool:
        if self._held == color:
            return False
        layout = self.model.site(f"{color}_target")
        target = self.data.site(f"{color}_target").xpos
        geom = self.data.geom(f"{color}_block_geom")
        position = geom.xpos
        half_size = self.model.geom(f"{color}_block_geom").size
        extents = np.abs(geom.xmat.reshape(3, 3)) @ half_size
        return bool(
            np.all(np.abs(position[:2] - target[:2]) + extents[:2] <= layout.size[:2])
            and abs(position[2] - extents[2] - target[2]) <= 0.003
        )

    def _staging(self, color: str) -> np.ndarray:
        for x in (-0.843, -0.590, -0.337):
            xy = self._bench_origin + [x, -0.123]
            position = np.array([*xy, TABLE_BLOCK_Z])
            if self._available(color, position):
                return position
        raise ValueError("No free staging position for the held block")

    def _next_placement(self, pending: list[str]) -> tuple[str, np.ndarray]:
        if self._held is not None:
            color = self._held
            target = self._target(color)
            return color, target if self._available(color, target) else self._staging(color)
        for color in pending:
            target = self._target(color)
            if self._available(color, target):
                return color, target
        color = pending[0]
        return color, self._staging(color)

    def _sort_script(self) -> Iterator[str]:
        for _ in range(len(BLOCKS) * 2):
            pending = [color for color in BLOCKS if not self._sorted(color)]
            if not pending:
                break
            color, target = self._next_placement(pending)
            if self._held is None:
                position = self._block_position(color)
                tip = self.data.site("tool_tip").xpos
                if tip[2] < TRAVEL_HEIGHT - 0.004:
                    yield from self._arm_move(
                        np.array([*tip[:2], TRAVEL_HEIGHT]), 9, "Raising tool"
                    )
                yield from self._arm_move(
                    np.array([*position[:2], TRAVEL_HEIGHT]), 20, f"Aligning with {color} block"
                )
                yield from self._arm_move(
                    position + [0.0, 0.0, CUP_OFFSET], 8, f"Lowering onto {color} block"
                )
                self._attach(color)
                yield f"Gripped {color} block"

            tip = self.data.site("tool_tip").xpos
            yield from self._arm_move(
                np.array([*tip[:2], TRAVEL_HEIGHT]), 11, f"Lifting {color} block"
            )
            yield from self._arm_move(
                np.array([*target[:2], TRAVEL_HEIGHT]), 23, f"Carrying {color} block"
            )
            yield from self._arm_move(target + [0.0, 0.0, CUP_OFFSET], 9, f"Lowering {color} block")
            self._release(target)
            yield from self._arm_move(
                np.array([*target[:2], TRAVEL_HEIGHT]), 10, f"Released {color} block"
            )
        yield from self._arm_move(
            np.array([*self._arm_park, TRAVEL_HEIGHT]), 14, "Returning arm to standby"
        )
        missing = [color for color in BLOCKS if not self._sorted(color)]
        if missing:
            raise ValueError(f"Placement verification failed for {', '.join(missing)}")

    def _sort(self) -> Iterator[tuple[float, str]]:
        progress, baseline, frames = 0.0, 0.0, 0
        revision = self._arm_revision
        script = self._sort_script()
        while True:
            if revision != self._arm_revision:
                revision = self._arm_revision
                baseline, frames = progress, 0
                script = self._sort_script()
                yield progress, "Resuming sort from the current scene"
                continue
            try:
                message = next(script)
            except StopIteration:
                break
            frames += 1
            progress = min(0.99, baseline + (1 - baseline) * frames / 260)
            yield progress, message
        yield 1.0, "Verified all three blocks in their color-matched targets"

    def _drive(self, xy: np.ndarray, heading: float) -> None:
        pose = self.data.body("vacuum_base").xpos[:2]
        distance = float(np.linalg.norm(xy - pose))
        previous = self._joint("base_yaw")
        turn = _short_angle(heading - previous)
        self.data.joint("base_x").qpos[0] = xy[0] - self._vacuum_origin[0]
        self.data.joint("base_y").qpos[0] = xy[1] - self._vacuum_origin[1]
        self.data.joint("base_yaw").qpos[0] = previous + turn
        self.data.joint("left_wheel").qpos[0] += (distance - turn * 0.124) / 0.028
        self.data.joint("right_wheel").qpos[0] += (distance + turn * 0.124) / 0.028
        mujoco.mj_forward(self.model, self.data)

    def _clean_segment(
        self,
        start: np.ndarray,
        end: np.ndarray,
        room: str,
        samples: np.ndarray,
        visited: np.ndarray,
    ) -> None:
        def swept(points: np.ndarray) -> np.ndarray:
            delta = end - start
            length_squared = delta @ delta
            if length_squared < 1e-12:
                nearest = start
            else:
                t = np.clip((points - start) @ delta / length_squared, 0.0, 1.0)
                nearest = start + t[:, None] * delta
            return np.sum((points - nearest) ** 2, axis=1) <= CLEANING_RADIUS**2

        visited |= swept(samples)
        dirt_ids = [marker for _, marker in self._dirt[room]]
        dirt_pos = self.data.mocap_pos[dirt_ids]
        picked = np.array(dirt_ids)[swept(dirt_pos[:, :2]) & (dirt_pos[:, 2] > 0)]
        if picked.size:
            self.data.mocap_pos[picked, 2] = -2.0
            mujoco.mj_forward(self.model, self.data)

    def _vacuum(self, room: str) -> Iterator[tuple[float, str]]:
        zone = self.data.site(f"{room}_zone").xpos[:2]
        half_size = self.model.site(f"{room}_zone").size[:2]
        bottom, top = zone - half_size, zone + half_size
        sample_x = np.linspace(bottom[0], top[0], 21)
        sample_y = np.linspace(bottom[1], top[1], 17)
        samples = np.array([(x, y) for x in sample_x for y in sample_y])
        visited = np.zeros(len(samples), dtype=bool)

        # Edge offsets and lane spacing keep the entire region inside the brush sweep.
        lanes = np.linspace(bottom[1] + 0.11, top[1] - 0.11, ZONE_ROWS[room])
        left, right = bottom[0] + 0.10, top[0] - 0.10
        # Transit south of the rugs and furniture, then enter the first lane.
        origin = self.data.body("vacuum_base").xpos[:2].copy()
        route = [origin]
        if origin[1] > -0.99:
            route.append(np.array([origin[0], -1.06]))
        route.append(np.array([left, -1.06]))
        sweep_start = len(route)
        for row, y in enumerate(lanes):
            endpoints = (left, right) if row % 2 == 0 else (right, left)
            route.extend(np.array([x, y]) for x in endpoints)

        sweep_end = len(route) - 1
        if room == "desk":
            route.append(np.array([route[-1][0], bottom[1] - CLEANING_RADIUS - 0.05]))

        legs: list[tuple[np.ndarray, np.ndarray, float, float, int, str]] = []
        previous = self._joint("base_yaw")
        for index, (start, end) in enumerate(zip(route[:-1], route[1:], strict=True)):
            dx, dy = end - start
            distance = hypot(dx, dy)
            if distance < 1e-6:
                continue
            angle = atan2(dy, dx)
            turn = _short_angle(angle - previous)
            turn_frames = round(abs(turn) / pi * 6)
            if index < sweep_start:
                phase = "Approaching"
            elif index < sweep_end:
                phase = "Sweeping"
            else:
                phase = "Leaving"
            legs.append((start, end, distance, angle, turn_frames, phase))
            previous = angle

        frame = 0
        total_turn_frames = sum(leg[4] for leg in legs)
        total_distance = sum(leg[2] for leg in legs)
        total_drive_frames = ZONE_FRAMES[room] - total_turn_frames
        cumulative_distance = 0.0
        previous_drive_frames = 0

        for start, end, distance, angle, turn_frames, phase in legs:
            cleaning = phase == "Sweeping"
            self._indicator(VACUUM, cleaning)
            label = f"{phase} {room.replace('_', ' ')}"
            yaw = self._joint("base_yaw")
            turn = _short_angle(angle - yaw)
            for tick in range(1, turn_frames + 1):
                self._drive(start, yaw + turn * tick / turn_frames)
                frame += 1
                yield min(0.99, frame / ZONE_FRAMES[room]), f"{label} · turning"
            cumulative_distance += distance
            cumulative_frames = round(total_drive_frames * cumulative_distance / total_distance)
            drive_frames = cumulative_frames - previous_drive_frames
            previous_drive_frames = cumulative_frames
            before = start
            for tick in range(1, drive_frames + 1):
                xy = start + (end - start) * tick / drive_frames
                self._drive(xy, angle)
                if cleaning:
                    self._clean_segment(before, xy, room, samples, visited)
                before = xy
                frame += 1
                yield min(0.99, frame / ZONE_FRAMES[room]), label
            if not drive_frames:
                self._drive(end, angle)
                if cleaning:
                    self._clean_segment(start, end, room, samples, visited)

        self._indicator(VACUUM, False)
        remaining = [name for name, _ in self._dirt[room] if self.data.body(name).xpos[2] > 0]
        if remaining or not visited.all():
            raise ValueError(
                f"Cleaning verification failed: {len(remaining)} dirt markers remain and "
                f"{visited.mean():.0%} of the zone was swept"
            )
        if room == "desk" and self.data.body("vacuum_base").xpos[1] + CLEANING_RADIUS >= bottom[1]:
            raise ValueError("Vacuum did not clear the shared desk zone")
        yield 1.0, f"Verified {room.replace('_', ' ')}: all dirt collected, full sampled coverage"
