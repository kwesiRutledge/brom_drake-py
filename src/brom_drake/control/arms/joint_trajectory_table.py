"""
Description:
    A joint trajectory sampled at given times, which can be saved to and loaded from a
    CSV file. Programs that cannot run in the same process exchange trajectories this
    way, such as a tool that computes position commands in its own environment.
"""

import csv
import re
from dataclasses import dataclass
from pathlib import Path
from typing import Optional, Union

import numpy as np

_KINDS = [
    ("position", "rad"),
    ("velocity", "rad_per_s"),
    ("acceleration", "rad_per_s2"),
]


@dataclass(frozen=True, eq=False)
class JointTrajectoryTable:
    """
    *Description*

    A joint trajectory, one row per time.

    *Attributes*

    times: np.ndarray
        The times (s), strictly increasing.
    positions: np.ndarray
        The joint positions (rad; one row per time, one column per joint).
    velocities, accelerations: np.ndarray, optional
        The joint velocities (rad/s) and accelerations (rad/s^2), in the same shape.
    """

    times: np.ndarray
    positions: np.ndarray
    velocities: Optional[np.ndarray] = None
    accelerations: Optional[np.ndarray] = None

    def __post_init__(self):
        times = np.array(self.times, dtype=float)
        object.__setattr__(self, "times", times)
        if times.ndim != 1 or len(times) == 0:
            raise ValueError("A joint trajectory needs a list of at least one time.")
        if not np.all(np.isfinite(times)) or np.any(np.diff(times) <= 0):
            raise ValueError("The times must be finite and strictly increasing.")
        for name in ["positions", "velocities", "accelerations"]:
            values = getattr(self, name)
            if values is None:
                if name == "positions":
                    raise ValueError("A joint trajectory needs positions.")
                continue
            values = np.array(values, dtype=float)
            object.__setattr__(self, name, values)
            if values.ndim != 2 or len(values) != len(times) or values.shape[1] == 0:
                raise ValueError(
                    f"{name} must have one row for each of the {len(times)} times and "
                    f"one column per joint; its shape is {values.shape}."
                )
            if values.shape != self.positions.shape:
                raise ValueError(
                    f"{name} has the shape {values.shape}, but positions has "
                    f"{self.positions.shape}."
                )
            if not np.all(np.isfinite(values)):
                raise ValueError(f"{name} has values that are not finite.")

    @property
    def num_joints(self) -> int:
        return self.positions.shape[1]

    @classmethod
    def from_reference(cls, reference, sample_time: float) -> "JointTrajectoryTable":
        """
        *Description*

        Samples a reference from its start until its end.

        *Parameters*

        reference: PathReference
            Anything with a ``duration`` (s) and an ``evaluate(t)`` that returns the
            joint positions, velocities and accelerations at time t.
        sample_time: float
            The time between samples (s). The last sample is at or just after the
            reference's end.
        """
        if not 0 < sample_time < np.inf:
            raise ValueError(f"sample_time must be positive; received {sample_time}.")
        # (The small number keeps rounding from adding a sample)
        n = int(np.ceil(reference.duration / sample_time - 1e-9))
        times = np.arange(n + 1) * sample_time
        q, v, a = zip(*(reference.evaluate(t) for t in times))
        return cls(times, np.array(q), np.array(v), np.array(a))

    def position_at(self, t: float) -> np.ndarray:
        """
        The joint positions at time t, interpolated linearly; the first ones before the
        table starts, and the last ones after it ends.
        """
        k = int(np.searchsorted(self.times, t, side="right"))
        if k == 0:
            return self.positions[0]
        if k == len(self.times):
            return self.positions[-1]
        fraction = (t - self.times[k - 1]) / (self.times[k] - self.times[k - 1])
        return (1 - fraction) * self.positions[k - 1] + fraction * self.positions[k]

    def save(self, path: Union[str, Path]):
        """
        *Description*

        Writes a CSV file with a header row: ``time_s``, then ``position_1_rad`` and so
        on for each joint, then ``velocity_1_rad_per_s`` and
        ``acceleration_1_rad_per_s2`` and so on, if the table has them.
        """
        names, columns = ["time_s"], [self.times[:, None]]
        for kind, unit in _KINDS:
            values = getattr(self, _plural(kind))
            if values is not None:
                names += [f"{kind}_{j + 1}_{unit}" for j in range(self.num_joints)]
                columns.append(values)
        with open(path, "w", newline="", encoding="utf-8") as file:
            writer = csv.writer(file)
            writer.writerow(names)
            for row in np.hstack(columns):
                writer.writerow([repr(float(value)) for value in row])

    @classmethod
    def load(cls, path: Union[str, Path]) -> "JointTrajectoryTable":
        """
        *Description*

        Reads a CSV file in the format that :py:meth:`save` writes. Columns may be in
        any order, the header row may start with ``#`` (as numpy's ``savetxt`` writes
        it), and columns with other names are ignored.

        *Raises*

        ValueError
            If a needed column is missing, repeated or in another unit, the joints are
            not numbered 1, 2, 3 and so on, or a needed value is not a number.
        """
        with open(path, newline="", encoding="utf-8-sig") as file:
            rows = [
                row for row in csv.reader(file) if any(cell.strip() for cell in row)
            ]
        if not rows:
            raise ValueError(f"{path} is empty.")
        names = [name.strip().lstrip("#").strip() for name in rows[0]]
        if "time_s" not in names or "position_1_rad" not in names:
            raise ValueError(
                f"{path} needs a header row with time_s, position_1_rad, "
                f"position_2_rad and so on; it has {names}."
            )

        def column(name: str) -> np.ndarray:
            if names.count(name) > 1:
                raise ValueError(f"{path} has more than one column {name}.")
            place = names.index(name)
            try:
                return np.array([float(row[place]) for row in rows[1:]])
            except (ValueError, IndexError) as error:
                raise ValueError(
                    f"{path} has a row without a number for {name}."
                ) from error

        fields, joints = {"times": column("time_s")}, None
        for kind, unit in _KINDS:
            pattern = re.compile(rf"{kind}_(\d+)_{unit}")
            found = [(int(m[1]), m[0]) for m in map(pattern.fullmatch, names) if m]
            matched = {name for _, name in found}
            similar = [
                n for n in names if n.startswith(f"{kind}_") and n not in matched
            ]
            if similar:
                raise ValueError(
                    f"{path} has the column {similar[0]}; {kind} columns must be named "
                    f"like {kind}_1_{unit}."
                )
            if not found:
                continue
            numbers = sorted(number for number, _ in found)
            joints = joints or list(range(1, max(numbers) + 1))
            if numbers != joints:
                raise ValueError(
                    f"{path} has {kind} columns for the joints {numbers}; it needs "
                    f"{joints}."
                )
            fields[_plural(kind)] = np.column_stack(
                [column(name) for _, name in sorted(found)]
            )
        return cls(**fields)


def _plural(kind: str) -> str:
    return {"velocity": "velocities"}.get(kind, f"{kind}s")
