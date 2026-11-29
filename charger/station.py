"""Thin wrapper over RUA's StationClient: the only file that imports hebbian_rua for motion.

Why a wrapper: skills (skills.py) and brains (brain/*) call 5-6 verbs (enable, move_to,
gripper, joints, state, camera) with our units and defaults. If RUA's API shifts on the
day, we fix it here once. Works the same for sim and real: the station decides which.

    async with Robot.connect() as robot:
        await robot.enable()
        await robot.move_to((0.2, 0, 0.12), approach="down", jaw_yaw=0.0)
"""
from __future__ import annotations

import asyncio
import contextlib
from dataclasses import dataclass

from hebbian_rua import StationClient
from hebbian_rua.client.contract.station_api import ArmMode, GraspOrientation, NamedApproach
from hebbian_rua.client.station_types import LeaseHeldElsewhere  # noqa: F401  (re-exported for run.py)

from . import config as C


class MotionError(RuntimeError):
    """A move was refused, stopped short or limited. Skills let it propagate."""


@dataclass
class MoveReport:
    outcome: str
    detail: str | None
    limited: bool


class Robot:
    def __init__(self, station: StationClient, lease, arm_name: str):
        self.station, self.lease, self.name = station, lease, arm_name
        self.arm = station.arm(arm_name)          # read state, enable, stop
        self.moving = lease.arm(arm_name)          # motion (needs the lease)

    @classmethod
    @contextlib.asynccontextmanager
    async def connect(cls, arm: str | None = None):
        async with StationClient() as station:
            name = await station.resolve_arm_name(arm or C.ARM)
            async with station.holding_lease(C.LEASE_LABEL) as lease:
                yield cls(station, lease, name)

    @staticmethod
    async def stop_without_lease(arm: str | None = None) -> None:
        """Stop the arm whoever holds the lease (teleop, viewer, us). RUA always accepts stop."""
        async with StationClient() as station:
            name = await station.resolve_arm_name(arm or C.ARM)
            await station.arm(name).stop()

    # --- reads ------------------------------------------------------------------
    async def state(self):
        return await self.arm.state()

    async def tool_position(self) -> tuple[float, float, float]:
        s = await self.arm.state()
        if s.tool is None:
            raise MotionError("no tool pose yet: enable the arm first")
        return tuple(s.tool.position)

    async def camera_jpeg(self, name: str, tries: int = 6) -> bytes:
        # The first sim frame can time out while the renderer warms up; real USB cams too.
        for attempt in range(tries):
            try:
                return (await self.station.camera_jpeg(name)).jpeg
            except Exception:
                if attempt == tries - 1:
                    raise
                await asyncio.sleep(1.0)

    # --- power ------------------------------------------------------------------
    async def enable(self):
        if (await self.arm.state()).mode != ArmMode.holding:
            r = await self.arm.enable()
            if not r.completed:
                raise MotionError(f"enable failed: {r.outcome} {r.detail}")
        return await self.arm.state()

    async def stop(self):
        return await self.arm.stop()

    # --- motion -----------------------------------------------------------------
    @staticmethod
    def _check(r, what: str, allow_limited: bool = False) -> MoveReport:
        rep = MoveReport(str(r.outcome), r.detail, bool(getattr(r, "was_limited", False)))
        if not r.completed or (rep.limited and not allow_limited):
            raise MotionError(f"{what}: {rep.outcome} ({rep.detail}) limited={rep.limited}")
        return rep

    async def move_to(self, xyz, *, approach: str = "down", jaw_yaw: float = 0.0,
                      speed: float = C.SPEED_FAST, allow_limited: bool = False) -> MoveReport:
        """Tool point to xyz (metres, world). approach 'down' = jaws point at the table."""
        orientation = GraspOrientation(approach=NamedApproach(approach), jaw_yaw_radians=jaw_yaw)
        r = await self.moving.move_to_pose(list(map(float, xyz)), orientation,
                                           max_joint_speed=min(speed, C.MAX_SPEED))
        return self._check(r, f"move_to {tuple(round(v, 3) for v in xyz)}", allow_limited)

    async def preview(self, xyz, *, approach: str = "down", jaw_yaw: float = 0.0):
        orientation = GraspOrientation(approach=NamedApproach(approach), jaw_yaw_radians=jaw_yaw)
        return await self.arm.preview_pose(list(map(float, xyz)), orientation)

    async def move_joints(self, q, *, speed: float = C.SPEED_FAST) -> MoveReport:
        r = await self.moving.move_to_joints(list(map(float, q)), max_joint_speed=min(speed, C.MAX_SPEED))
        return self._check(r, "move_joints")

    async def gripper(self, opening: float) -> MoveReport:
        """0 closed .. 1 open. Closing on the adapter stops at contact: that is fine."""
        r = await self.moving.set_gripper(float(opening))
        return MoveReport(str(r.outcome), r.detail, False)

    async def rehome(self) -> MoveReport:
        return self._check(await self.moving.rehome(), "rehome")
