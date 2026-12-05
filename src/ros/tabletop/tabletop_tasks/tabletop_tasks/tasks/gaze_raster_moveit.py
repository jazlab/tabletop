"""Build and validate the timed gaze raster in a loaded MoveIt scene."""

import asyncio
from copy import copy
from threading import Event

import numpy as np
from moveit.core.robot_trajectory import RobotTrajectory
from moveit_msgs.msg import RobotTrajectory as RobotTrajectoryMsg
from scipy.interpolate import make_interp_spline
from tabletop_rig.exceptions import PlanningError
from trajectory_msgs.msg import JointTrajectoryPoint


async def plan_gaze_raster(moveit, seed, group_name, times, goals):
    """Use locally seeded IK instead of thousands of independent LIN plans."""
    cancelled = Event()
    try:
        return await asyncio.to_thread(
            _plan_gaze_raster,
            moveit,
            seed,
            group_name,
            times,
            goals,
            cancelled,
        )
    finally:
        cancelled.set()


def _xyz(pose):
    return np.array([pose.position.x, pose.position.y, pose.position.z])


def _quat(pose):
    q = pose.orientation
    return np.array([q.x, q.y, q.z, q.w])


def _plan_gaze_raster(moveit, seed, group_name, times, goals, cancelled):
    tip = group_name.removesuffix("_manipulator") + "_eef"
    if len(times) != len(goals) or any(
        g.header.frame_id != "world" for g in goals
    ):
        raise ValueError(
            "Raster requires one world-frame pose per time sample"
        )
    group = seed.robot_model.get_joint_model_group(group_name)
    names, bounds = (
        group.active_joint_model_names,
        group.active_joint_model_bounds,
    )
    # These UR groups contain only revolute joints. Keep equivalent angles
    # on the seed's numeric branch, but never outside the configured bounds.
    joint_bounds = [b[0] for b in bounds]

    def fail(message):
        raise PlanningError(f"Gaze raster: {message}", group_name)

    def check_cancelled():
        if cancelled.is_set():
            raise asyncio.CancelledError("Gaze raster planning cancelled")

    def set_positions(state, values):
        # The installed group-name/vector setter crashed in the mock runtime.
        # Use the same named-position binding as the existing MoveIt interface.
        state.joint_positions = dict(zip(names, values.tolist(), strict=True))

    with moveit.planning_lock, moveit.psm.read_only() as scene:
        # Copy the full seed, including the fixture and the other arm's state.
        state = copy(seed)
        q = np.empty((len(goals), len(names)))
        for i, goal in enumerate(goals):
            check_cancelled()
            suffix = f"at {times[i]:.2f}s, XYZ {_xyz(goal.pose).round(4).tolist()} m"
            if i:
                previous = q[i - 1]
                for _ in range(4):
                    check_cancelled()
                    set_positions(state, previous)
                    if not state.set_from_ik(
                        group_name, goal.pose, tip, 0.015
                    ):
                        continue
                    angles = state.get_joint_group_positions(group_name)
                    angles += (
                        2 * np.pi * np.rint((previous - angles) / (2 * np.pi))
                    )
                    if (
                        not np.isfinite(angles).all()
                        or np.max(abs(angles - previous)) > 0.075
                    ):
                        continue
                    if any(
                        b.position_bounded
                        and not b.min_position <= a <= b.max_position
                        for a, b in zip(angles, joint_bounds, strict=True)
                    ):
                        continue
                    set_positions(state, angles)
                    break
                else:
                    fail(
                        f"no continuous IK solution {suffix}; previous joints {previous.round(4).tolist()}"
                    )
            state.update()
            fk = state.get_pose(tip)
            position_error = np.linalg.norm(_xyz(fk) - _xyz(goal.pose))
            angle_error = 2 * np.arccos(
                np.clip(abs(_quat(fk) @ _quat(goal.pose)), 0, 1)
            )
            if position_error > 0.00075 or angle_error > 0.005:
                fail(
                    f"IK pose error {suffix} ({1e3 * position_error:.2f} mm, {angle_error:.4f} rad)"
                )
            q[i] = state.get_joint_group_positions(group_name)
            if not np.isfinite(q[i]).all():
                fail(f"nonfinite joint values {suffix}")
            if not scene.is_state_valid(
                state, joint_model_group_name=group_name, verbose=False
            ):
                fail(f"collision or joint limit {suffix}")

        # The controller uses quintic interpolation with all three fields.
        # Check that precise interpolation, not only the IK knots.
        ns = np.rint(times * 1e9).astype(np.int64)
        t = ns / 1e9
        zero = np.zeros(len(names))
        spline = make_interp_spline(
            t, q, k=5, bc_type=([(1, zero), (2, zero)], [(1, zero), (2, zero)])
        )
        fraction = np.arange(5) / 5
        intermediate = (t[:-1, None] + np.diff(t)[:, None] * fraction).ravel()
        dense = np.r_[intermediate, t[-1]]
        dense_positions = spline(dense)
        v, a, jerk = (
            np.max(np.abs(spline(dense, d)), axis=0) for d in (1, 2, 3)
        )
        for i, (name, group_bounds) in enumerate(
            zip(names, bounds, strict=True)
        ):
            (bound,) = group_bounds
            if not np.isfinite([v[i], a[i], jerk[i]]).all():
                fail(f"nonfinite dynamics on {name}")
            if bound.position_bounded and (
                dense_positions[:, i].min() < bound.min_position
                or dense_positions[:, i].max() > bound.max_position
            ):
                fail(f"interpolated position exceeds joint bounds on {name}")
            # Margin over the dense sampled check; never accelerate the task
            # to meet its nominal duration if a configuration is unsuitable.
            if bound.velocity_bounded and v[i] > 0.8 * bound.max_velocity:
                fail(
                    f"interpolated velocity exceeds the raster envelope on {name}"
                )
            if (
                bound.acceleration_bounded
                and a[i] > 0.8 * bound.max_acceleration
            ):
                fail(
                    f"interpolated acceleration exceeds the raster envelope on {name}"
                )
            if jerk[i] > 100.0:
                fail(
                    f"interpolated jerk exceeds the raster envelope on {name}"
                )
        targets = np.array([_xyz(g.pose) for g in goals])
        mid_goals = (
            targets[:-1, None]
            + np.diff(targets, axis=0)[:, None] * fraction[1:, None]
        )
        for sample, expected in zip(
            dense_positions[:-1]
            .reshape(-1, 5, len(names))[:, 1:]
            .reshape(-1, len(names)),
            mid_goals.reshape(-1, 3),
            strict=True,
        ):
            check_cancelled()
            set_positions(state, sample)
            state.update()
            if np.linalg.norm(_xyz(state.get_pose(tip)) - expected) > 0.001:
                fail("between-waypoint interpolation departed from the raster")
            if not scene.is_state_valid(
                state, joint_model_group_name=group_name, verbose=False
            ):
                fail(
                    "between-waypoint interpolation failed collision or joint checking"
                )

        message = RobotTrajectoryMsg()
        message.joint_trajectory.joint_names = names
        for position, velocity, acceleration, timestamp in zip(
            q, spline(t, 1), spline(t, 2), ns, strict=True
        ):
            point = JointTrajectoryPoint(
                positions=position.tolist(),
                velocities=velocity.tolist(),
                accelerations=acceleration.tolist(),
            )
            point.time_from_start.sec, point.time_from_start.nanosec = divmod(
                int(timestamp), 10**9
            )
            message.joint_trajectory.points.append(point)
        trajectory = RobotTrajectory(seed.robot_model)
        trajectory.set_robot_trajectory_msg(seed, message)
        trajectory.joint_model_group_name = group_name
        if not scene.is_path_valid(
            trajectory, joint_model_group_name=group_name, verbose=False
        ):
            fail("final trajectory failed collision or joint checking")
        return trajectory
