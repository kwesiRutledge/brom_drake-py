"""
Description
-----------
Tests the InitialConditionManager as the one place for an initial state:
conditions reach the plant when recorded, limits and welded bodies are refused,
velocities reach the built context, collisions are listed, and the state is
reported as plain data.
"""

import json
import unittest

import numpy as np
from pydrake.all import (
    AddMultibodyPlantSceneGraph,
    Box,
    CoulombFriction,
    DiagramBuilder,
    RevoluteJoint,
    RigidTransform,
    RollPitchYaw,
    SpatialInertia,
)

from brom_drake.utils.initial_condition_manager import (
    InitialConditionError,
    InitialConditionManager,
)


class Scene:
    """A free box, a welded box and a one-joint arm (limits ±1 rad, ±2 rad/s)."""

    def __init__(self):
        self.builder = DiagramBuilder()
        self.plant, self.scene_graph = AddMultibodyPlantSceneGraph(self.builder, 1e-3)
        plant = self.plant
        inertia = SpatialInertia.SolidBoxWithMass(1.0, 0.1, 0.1, 0.1)
        self.box = plant.AddModelInstance("box")
        self.box_body = plant.AddRigidBody("box_body", self.box, inertia)
        self.wall = plant.AddModelInstance("wall")
        wall_body = plant.AddRigidBody("wall_body", self.wall, inertia)
        plant.WeldFrames(plant.world_frame(), wall_body.body_frame())
        self.arm = plant.AddModelInstance("arm")
        link = plant.AddRigidBody("link", self.arm, inertia)
        joint = plant.AddJoint(
            RevoluteJoint(
                "joint", plant.world_frame(), link.body_frame(), [0, 0, 1], -1.0, 1.0
            )
        )
        joint.set_velocity_limits([-2.0], [2.0])
        for body in [self.box_body, wall_body]:
            plant.RegisterCollisionGeometry(
                body,
                RigidTransform(),
                Box(0.1, 0.1, 0.1),
                body.name(),
                CoulombFriction(),
            )

    def build(self):
        diagram = self.builder.Build()
        return diagram, diagram.CreateDefaultContext()


class EagerInitialConditionManagerTest(unittest.TestCase):
    def test_pose_reaches_the_plant_before_finalize(self):
        scene = Scene()
        manager = InitialConditionManager(scene.plant)
        manager.add_initial_pose(scene.box, RigidTransform([1.0, 2.0, 3.0]))
        scene.plant.Finalize()
        _, context = scene.build()
        pose = scene.plant.GetFreeBodyPose(
            scene.plant.GetMyContextFromRoot(context), scene.box_body
        )
        np.testing.assert_allclose(pose.translation(), [1.0, 2.0, 3.0])

    def test_configuration_waits_for_finalize_then_applies(self):
        scene = Scene()
        manager = InitialConditionManager(scene.plant)
        manager.add_initial_configuration(scene.arm, [0.5])
        scene.plant.Finalize()
        self.assertEqual(manager.apply_pending(), 1)
        np.testing.assert_allclose(scene.plant.GetDefaultPositions(scene.arm), [0.5])

    def test_configuration_after_finalize_applies_at_once(self):
        scene = Scene()
        scene.plant.Finalize()
        manager = InitialConditionManager(scene.plant)
        manager.add_initial_configuration(scene.arm, [0.3])
        np.testing.assert_allclose(scene.plant.GetDefaultPositions(scene.arm), [0.3])
        manager.add_initial_configuration(scene.arm, [-0.2])  # later replaces
        np.testing.assert_allclose(scene.plant.GetDefaultPositions(scene.arm), [-0.2])

    def test_attach_writes_what_was_recorded_without_a_plant(self):
        scene = Scene()
        scene.plant.Finalize()
        manager = InitialConditionManager()
        manager.add_initial_configuration(scene.arm, [0.4])
        manager.attach(scene.plant)
        np.testing.assert_allclose(scene.plant.GetDefaultPositions(scene.arm), [0.4])

    def test_limits_and_sizes_are_refused(self):
        scene = Scene()
        scene.plant.Finalize()
        manager = InitialConditionManager(scene.plant)
        with self.assertRaisesRegex(InitialConditionError, "arm position 0"):
            manager.add_initial_configuration(scene.arm, [1.5])
        with self.assertRaisesRegex(InitialConditionError, "arm velocity 0"):
            manager.add_initial_configuration(scene.arm, [0.0], velocities=[3.0])
        with self.assertRaisesRegex(InitialConditionError, "size 2"):
            manager.add_initial_configuration(scene.arm, [0.0, 0.0])

    def test_pose_on_a_welded_body_is_refused(self):
        scene = Scene()
        scene.plant.Finalize()
        manager = InitialConditionManager(scene.plant)
        with self.assertRaisesRegex(InitialConditionError, "not a floating base"):
            manager.add_initial_pose(scene.wall, RigidTransform([0, 0, 1]))

    def test_velocities_reach_the_built_context(self):
        scene = Scene()
        scene.plant.Finalize()
        manager = InitialConditionManager(scene.plant)
        manager.add_initial_configuration(scene.arm, [0.1], velocities=[1.5])
        _, context = scene.build()
        manager.apply_to_context(context)
        plant_context = scene.plant.GetMyContextFromRoot(context)
        np.testing.assert_allclose(
            scene.plant.GetVelocities(plant_context, scene.arm), [1.5]
        )

    def test_find_collisions_names_the_bodies(self):
        scene = Scene()
        manager = InitialConditionManager(scene.plant)
        manager.add_initial_pose(scene.box, RigidTransform([0.05, 0, 0]))
        scene.plant.Finalize()
        diagram, context = scene.build()
        pairs = manager.find_collisions(diagram, context)
        self.assertEqual(len(pairs), 1)
        self.assertEqual(sorted(pairs[0][:2]), ["box::box_body", "wall::wall_body"])
        self.assertAlmostEqual(pairs[0][2], 0.05, places=6)
        manager.add_initial_pose(scene.box, RigidTransform([1.0, 0, 0]))
        context = diagram.CreateDefaultContext()
        self.assertEqual(manager.find_collisions(diagram, context), [])

    def test_report_is_plain_data(self):
        scene = Scene()
        scene.plant.Finalize()
        manager = InitialConditionManager(scene.plant)
        manager.add_initial_configuration(scene.arm, [0.2], velocities=[0.1])
        manager.add_initial_pose(
            scene.box, RigidTransform(RollPitchYaw(0, 0, 0.5), [1.0, 0, 0])
        )
        report = json.loads(json.dumps(manager.report()))
        self.assertEqual(
            report["configurations"]["arm"], {"positions": [0.2], "velocities": [0.1]}
        )
        np.testing.assert_allclose(report["poses"]["box::box_body"]["rpy"], [0, 0, 0.5])

    def test_models_in_supporting_cast_still_works_with_a_warning(self):
        from types import SimpleNamespace

        from brom_drake.productions.types.base.supporting_cast import (
            apply_models_in_supporting_cast,
        )

        scene = Scene()
        scene.plant.Finalize()
        production = SimpleNamespace(
            plant=scene.plant,
            initial_condition_manager=InitialConditionManager(scene.plant),
            models_in_supporting_cast=[(scene.box, RigidTransform([0, 2.0, 0]))],
        )
        _, context = scene.build()
        with self.assertWarns(DeprecationWarning):
            apply_models_in_supporting_cast(production, context)
        pose = scene.plant.GetFreeBodyPose(
            scene.plant.GetMyContextFromRoot(context), scene.box_body
        )
        np.testing.assert_allclose(pose.translation(), [0, 2.0, 0])
        self.assertEqual(production.models_in_supporting_cast, [])


if __name__ == "__main__":
    unittest.main()
