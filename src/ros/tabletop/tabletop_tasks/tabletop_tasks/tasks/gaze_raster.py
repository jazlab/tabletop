"""Fixed 20 cm gaze-calibration raster and its gentle Cartesian clock."""

import numpy as np


def raster_lanes() -> np.ndarray:
    """Four interleaved 5×5 serpentine grids of Y/Z lane centers, in meters."""
    levels = np.linspace(-0.09, 0.09, 10)
    lanes = []
    # At each parity change, the last and next lanes are only one cell apart.
    for y_parity, z_parity, reverse in (
        (0, 0, False),
        (0, 1, True),
        (1, 1, False),
        (1, 0, True),
    ):
        y, z = levels[y_parity::2], levels[z_parity::2]
        if reverse:
            y, z = y[::-1], z[::-1]
        for i, height in enumerate(z):
            lanes.extend(
                (depth, height) for depth in (y[::-1] if i % 2 else y)
            )
    return np.asarray(lanes)


def _turn_profile():
    """Integrate a planar U-turn with smoothly tapered curvature at both ends."""
    u = np.linspace(0, 1, 401)
    shoulder = 0.11

    def angle(progress):
        q = np.clip(np.minimum(progress, 1 - progress) / shoulder, 0, 1)
        ease = shoulder * (q**3 - q**4 / 2)
        f = np.where(
            progress < shoulder,
            ease,
            np.where(
                progress > 1 - shoulder,
                1 - shoulder - ease,
                progress - shoulder / 2,
            ),
        )
        return np.pi * f / (1 - shoulder), np.pi * (3 * q**2 - 2 * q**3) / (
            1 - shoulder
        )

    phi, _ = angle((u[:-1] + u[1:]) / 2)
    x = np.r_[0, np.cumsum(np.cos(phi)) / len(phi)]
    y = np.r_[0, np.cumsum(np.sin(phi)) / len(phi)]
    x[-1] = 0  # Exact tangent join, without numerical accumulation error.
    return x / y[-1], y / y[-1], angle(u)[1] * y[-1]


def raster_geometry() -> tuple[np.ndarray, np.ndarray]:
    """Dense XYZ offsets and curvature, including the full 100-lane grid."""
    lane = raster_lanes()
    x, y, k = _turn_profile()
    # Outermost turn just touches the 10 cm boundary; straights begin and end
    # slightly inside it. The first and last sweeps enter their end cubes too.
    limit = 0.1 - 0.04 * x.max()
    xyz, curves = [], []
    for i, yz in enumerate(lane):
        sign = -1 if i % 2 else 1
        line = np.linspace(
            -0.092 if i == 0 else -limit,
            0.092 if i == len(lane) - 1 else limit,
            401,
        )
        if i:
            line = line[1:]
        xyz.append(
            np.column_stack((sign * line, np.broadcast_to(yz, (len(line), 2))))
        )
        curves.append(np.zeros(len(line)))
        if i < len(lane) - 1:
            offset = lane[i + 1] - yz
            distance = np.linalg.norm(offset)
            xyz.append(
                np.column_stack(
                    (
                        sign * (limit + distance * x[1:]),
                        yz + y[1:, None] * offset,
                    )
                )
            )
            curves.append(k[1:] / distance)
    return np.concatenate(xyz), np.concatenate(curves)


def raster_samples(period_s: float = 0.12) -> tuple[np.ndarray, np.ndarray]:
    """Sample a ~318 s motion with no pauses between lanes."""
    if not np.isfinite(period_s) or not 0 < period_s <= 0.15:
        raise ValueError("Raster sample period must be in (0, 0.15] seconds")
    pos, curvature = raster_geometry()
    ds = np.linalg.norm(np.diff(pos, axis=0), axis=1)
    speed_squared = np.minimum(0.08, 2.7 / np.maximum(curvature, 1e-9)) ** 2
    speed_squared[[0, -1]] = 0
    # Enforce 0.14 m/s² tangential acceleration in either direction; this
    # limits the speed change approaching and leaving each rounded turn.
    for indices in (range(1, len(pos)), range(len(pos) - 2, -1, -1)):
        direction = 1 if indices.step > 0 else -1
        for i in indices:
            last = i - direction
            speed_squared[i] = min(
                speed_squared[i], speed_squared[last] + 0.28 * ds[min(i, last)]
            )
    speed = np.sqrt(speed_squared)
    timestamp = np.r_[0, np.cumsum(2 * ds / (speed[:-1] + speed[1:]))]
    times = np.linspace(
        0, timestamp[-1], int(np.ceil(timestamp[-1] / period_s)) + 1
    )
    return times, np.column_stack(
        [np.interp(times, timestamp, v) for v in pos.T]
    )
