"""
Description:
    Tests for finding performers that other installed packages declare.
"""

import importlib
import sys
import tempfile
import textwrap
import unittest
from pathlib import Path

from pydrake.systems.framework import LeafSystem

from brom_drake.productions.roles.all import (
    PerformerInfo,
    find_missing_role_ports,
    find_performers,
    kJointTrajectoryTracker,
    load_performer_factory,
    performer_group,
)

# The fake packages declare their performers for a role of their own, so that the
# results do not depend on which real performers are installed (brom_drake itself
# declares one for JointTrajectoryTracker). The fake performers still have the ports
# of kJointTrajectoryTracker, which find_missing_role_ports checks.
TEST_ROLE = "PerformersTestRole"


def install_fake_package(root: Path, name: str, entry_points: str, module: str):
    """
    Creates an installed package (a module and its dist-info folder) under ``root``.
    """
    (root / f"{name}.py").write_text(textwrap.dedent(module))
    dist_info = root / f"{name}-0.1.0.dist-info"
    dist_info.mkdir()
    (dist_info / "METADATA").write_text(
        f"Metadata-Version: 2.1\nName: {name}\nVersion: 0.1.0\n"
    )
    (dist_info / "entry_points.txt").write_text(textwrap.dedent(entry_points))


TRACKER_MODULE = """
    from pydrake.systems.framework import LeafSystem

    class FakeTracker(LeafSystem):
        def __init__(self, n, with_accelerations=True):
            LeafSystem.__init__(self)
            names = ["arm_joint_position", "arm_joint_velocity",
                     "desired_joint_positions", "desired_joint_velocities"]
            if with_accelerations:
                names.append("desired_joint_accelerations")
            for name in names:
                self.DeclareVectorInputPort(name, n)
            self.DeclareVectorOutputPort(
                "applied_arm_torque", n, lambda context, output: output.SetZero()
            )

    def create_tracker(n=2, **kwargs):
        return FakeTracker(n, **kwargs)

    NOT_A_FACTORY = 3
"""


class PerformersTest(unittest.TestCase):
    def setUp(self):
        self.directory = tempfile.TemporaryDirectory()
        self.root = Path(self.directory.name)
        sys.path.insert(0, str(self.root))
        self.addCleanup(self.directory.cleanup)
        self.addCleanup(sys.path.remove, str(self.root))
        self.addCleanup(importlib.invalidate_caches)

    def install(self, name, entry_points, module=TRACKER_MODULE):
        install_fake_package(self.root, name, entry_points, module)
        importlib.invalidate_caches()

    def test_performer_group1(self):
        """The group is named after the role."""
        expected = "brom_drake.performers.JointTrajectoryTracker"
        self.assertEqual(performer_group(kJointTrajectoryTracker), expected)
        self.assertEqual(performer_group("JointTrajectoryTracker"), expected)
        for bad in ["", " padded ", None]:
            with self.subTest(bad), self.assertRaises(ValueError):
                performer_group(bad)

    def test_find_performers1(self):
        """Performers are listed by role, sorted, without importing their module."""
        self.install(
            "fake_trackers",
            """
            [brom_drake.performers.PerformersTestRole]
            zeta = fake_trackers:create_tracker
            alpha = fake_trackers:create_tracker

            [brom_drake.performers.OfflineMotionPlanner]
            planner = fake_trackers:create_tracker
            """,
        )

        performers = find_performers(TEST_ROLE)

        self.assertEqual([p.name for p in performers], ["alpha", "zeta"])
        self.assertEqual(
            performers[0],
            PerformerInfo(
                name="alpha",
                role_name=TEST_ROLE,
                value="fake_trackers:create_tracker",
                distribution="fake_trackers",
                version="0.1.0",
            ),
        )
        self.assertNotIn("fake_trackers", sys.modules)
        self.assertEqual(find_performers("NoSuchRole"), [])

    def test_load_performer_factory1(self):
        """A loaded factory creates a performer that fills the role."""
        self.install(
            "fake_trackers2",
            """
            [brom_drake.performers.PerformersTestRole]
            fake = fake_trackers2:create_tracker
            """,
        )

        factory = load_performer_factory(TEST_ROLE, "fake")
        performer = factory(n=3)

        self.assertIsInstance(performer, LeafSystem)
        self.assertEqual(
            find_missing_role_ports(kJointTrajectoryTracker, performer), []
        )

        with self.assertRaisesRegex(ValueError, r"Available performers: \['fake'\]"):
            load_performer_factory(TEST_ROLE, "missing")

    def test_load_performer_factory2(self):
        """A name declared by two packages, or a target that is not callable, is refused."""
        for package in ["fake_trackers3", "fake_trackers4"]:
            self.install(
                package,
                f"""
                [brom_drake.performers.PerformersTestRole]
                duplicate = {package}:create_tracker
                broken = {package}:NOT_A_FACTORY
                """,
            )

        with self.assertRaisesRegex(ValueError, "fake_trackers3.*fake_trackers4"):
            load_performer_factory(TEST_ROLE, "duplicate")

        broken = [p for p in find_performers(TEST_ROLE) if p.name == "broken"]
        with self.assertRaisesRegex(TypeError, "not callable"):
            broken[0].load()

    def test_find_missing_role_ports1(self):
        """Missing ports are named, with their direction."""
        self.install(
            "fake_trackers5",
            """
            [brom_drake.performers.PerformersTestRole]
            fake = fake_trackers5:create_tracker
            """,
        )
        factory = load_performer_factory(TEST_ROLE, "fake")

        self.assertEqual(
            find_missing_role_ports(
                kJointTrajectoryTracker, factory(with_accelerations=False)
            ),
            ["input port 'desired_joint_accelerations'"],
        )
        self.assertEqual(
            find_missing_role_ports(kJointTrajectoryTracker, LeafSystem()),
            [
                "input port 'arm_joint_position'",
                "input port 'arm_joint_velocity'",
                "input port 'desired_joint_positions'",
                "input port 'desired_joint_velocities'",
                "input port 'desired_joint_accelerations'",
                "output port 'applied_arm_torque'",
            ],
        )


if __name__ == "__main__":
    unittest.main()
