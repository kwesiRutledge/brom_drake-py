"""
Description
-----------
Tests HumanoidToteSort1: the scene (the G1 at a cart, a part in the pick tote,
the placement region in the place tote, the warehouse scenery kept out of the
collision checks), its Scenario checks, its cameras, and a full headless run
with the starter's grasp and planner, which moves the part into the place
tote (placement_success) and reports the metrics Saphira compares.
"""

import dataclasses
import json
import os
import tempfile
import unittest

import numpy as np
from pydrake.all import RigidTransform, Role, Simulator

from brom_drake.productions.all import HumanoidTabletop1, HumanoidToteSort1
from brom_drake.productions.ids import ProductionID
from brom_drake.productions.pick_and_place.humanoid_tabletop1 import (
    SOUP_CAN_URL,
    TABLETOP_OBJECT_ORIENTATIONS,
    _object_geometry,
)
from brom_drake.productions.pick_and_place.humanoid_tote_sort1 import (
    HUMANOID_TOTE_SORT1_METRICS,
    TOTE_PARTS,
    tote_part_path,
    part_reach,
)
from brom_drake.productions.starters import humanoid_tote_sort1 as starter
from brom_drake.productions.types.base.scenario import ScenarioError
from brom_drake.productions.types.pick_and_place import PickAndPlaceScriptState

#: How long the part is left to settle in the tote (s)
SETTLE_TIME = 0.5


def _has_model(plant, name: str) -> bool:
    return plant.HasModelInstanceNamed(name)


def _count_geometries(plant, scene_graph, model_name: str, role: Role) -> int:
    inspector = scene_graph.model_inspector()
    model = plant.GetModelInstanceByName(model_name)
    return sum(
        len(inspector.GetGeometries(plant.GetBodyFrameIdOrThrow(b), role))
        for b in plant.GetBodyIndices(model)
    )


class HumanoidToteSort1SceneTest(unittest.TestCase):
    """
    Builds the production once, then simulates it for SETTLE_TIME with the arm
    holding its start configuration.
    """

    @classmethod
    def setUpClass(cls):
        cls.production = production = HumanoidToteSort1(meshcat_port_number=None)
        diagram, diagram_context = production.add_cast_and_build(with_watcher=False)
        plant = production.plant
        plant_context = plant.GetMyContextFromRoot(diagram_context)
        cls.start_clearance = production.scene_clearance(
            production.start_configuration,
            X_WorldObject=production.X_WorldObject,
            object_is_obstacle=True,
        )
        Simulator(diagram, diagram_context).AdvanceTo(SETTLE_TIME)
        cls.X_WorldObject_end = plant.EvalBodyPoseInWorld(
            plant_context, production.object_body
        )

    def test_robot_part_and_id(self):
        production = self.production
        self.assertIsInstance(production, HumanoidTabletop1)
        self.assertEqual(production.id, ProductionID.kHumanoidToteSort1)
        self.assertEqual(production.path_to_object, tote_part_path("orange_block"))
        self.assertEqual(production.plant.num_positions(production.arm), 7)

    def test_part_starts_in_the_pick_tote_and_settles(self):
        """The part starts upright in the pick tote's middle, on its floor,
        and stays there."""
        production = self.production
        X_start = production.X_WorldObject
        np.testing.assert_allclose(X_start.rotation().matrix(), np.eye(3), atol=1e-12)
        np.testing.assert_allclose(
            X_start.translation()[:2], production.pick_tote_center_xy
        )
        floor = production.table_height + production.tote_wall
        self.assertAlmostEqual(production.tote_floor_height, floor)
        lowest = production.object_geometry.lowest_point_height(X_start)
        self.assertAlmostEqual(lowest, floor + production.object_drop_clearance, 9)

        X_end = self.X_WorldObject_end
        np.testing.assert_allclose(
            X_end.translation()[:2], X_start.translation()[:2], atol=2e-3
        )
        self.assertAlmostEqual(
            production.object_geometry.lowest_point_height(X_end), floor, delta=2e-3
        )
        self.assertGreater(self.start_clearance, 0.01)

    def test_placement_region_in_the_place_tote(self):
        """The region rests on the place tote's floor, inside its walls, and
        asks for the part to stand on the face it starts on."""
        production = self.production
        lower, upper = production.placement_region.bounding_box()
        floor = production.table_height + production.tote_wall
        self.assertAlmostEqual(lower[2], floor, places=9)
        inner_lo, inner_hi = HumanoidToteSort1.tote_inside(
            production.place_tote_center_xy, production.place_tote_size
        )
        self.assertTrue(np.all(lower[:2] >= inner_lo) and np.all(upper[:2] <= inner_hi))
        np.testing.assert_allclose(
            (lower[:2] + upper[:2]) / 2.0, production.place_tote_center_xy
        )
        self.assertEqual(len(production.placement_region.allowed_faces), 1)

    def test_totes_collide_and_the_scenery_does_not(self):
        """
        The cart and the totes have collision geometry in the production's
        plant and in the collision-check copy. The warehouse scenery, the
        other parts and the bin label are visual only, and only in the
        production's plant.
        """
        production = self.production
        plant, scene_graph = production.plant, production.scene_graph
        for name in ["table", "pick_tote", "place_tote"]:
            self.assertGreater(
                _count_geometries(plant, scene_graph, name, Role.kProximity), 0
            )
        scenery = [
            "warehouse_floor",
            "warehouse_rack_boxes",
            "warehouse_floor_lines",
            "warehouse_wall",
            "other_part0",
            "other_part1",
            "placement_region",
        ]
        for name in scenery:
            with self.subTest(model=name):
                self.assertTrue(_has_model(plant, name))
                self.assertEqual(
                    _count_geometries(plant, scene_graph, name, Role.kProximity), 0
                )
                self.assertGreater(
                    _count_geometries(plant, scene_graph, name, Role.kPerception), 0
                )

        copy = production.collision_scene.station.plant
        for name in ["table", "pick_tote", "place_tote"]:
            self.assertTrue(_has_model(copy, name))
        for name in scenery[:-1]:
            self.assertFalse(_has_model(copy, name))

    def test_tote_walls(self):
        """Each tote is a floor and four walls with collision: the floor
        spans the outer size, and each wall stands flush with its side,
        tote_height tall."""
        production = self.production
        plant, scene_graph = production.plant, production.scene_graph
        inspector = scene_graph.model_inspector()
        context = plant.CreateDefaultContext()
        top = production.table_height + production.tote_height
        for name, center_xy, size in [
            ("pick_tote", production.pick_tote_center_xy, production.pick_tote_size),
            ("place_tote", production.place_tote_center_xy, production.place_tote_size),
        ]:
            with self.subTest(tote=name):
                body = plant.GetBodyByName(f"{name}_body")
                X = plant.EvalBodyPoseInWorld(context, body)
                ids = inspector.GetGeometries(
                    plant.GetBodyFrameIdOrThrow(body.index()), Role.kProximity
                )
                self.assertEqual(len(ids), 5)
                boxes = []
                for g in ids:
                    shape = inspector.GetShape(g)
                    half = np.array([shape.width(), shape.depth(), shape.height()]) / 2
                    c = X.translation() + inspector.GetPoseInFrame(g).translation()
                    boxes.append((c - half, c + half))
                lower = np.array(center_xy) - np.array(size) / 2
                upper = np.array(center_xy) + np.array(size) / 2
                walls = [b for b in boxes if abs(b[1][2] - top) < 1e-9]
                floors = [b for b in boxes if abs(b[1][2] - top) >= 1e-9]
                self.assertEqual((len(walls), len(floors)), (4, 1))
                (floor,) = floors
                np.testing.assert_allclose(floor[0][:2], lower, atol=1e-9)
                np.testing.assert_allclose(floor[1][:2], upper, atol=1e-9)
                self.assertAlmostEqual(floor[0][2], production.table_height)
                # One wall flush with each side, as thick as tote_wall
                sides = {
                    "-x": lambda b: (b[0][0], b[1][0] - b[0][0], lower[0]),
                    "+x": lambda b: (b[1][0], b[1][0] - b[0][0], upper[0]),
                    "-y": lambda b: (b[0][1], b[1][1] - b[0][1], lower[1]),
                    "+y": lambda b: (b[1][1], b[1][1] - b[0][1], upper[1]),
                }
                for side, measure in sides.items():
                    matches = [
                        w
                        for w in walls
                        if abs(measure(w)[0] - measure(w)[2]) < 1e-9
                        and abs(measure(w)[1] - production.tote_wall) < 1e-9
                    ]
                    self.assertEqual(len(matches), 1, side)
                    self.assertAlmostEqual(matches[0][0][2], production.table_height)

    def test_bin_label(self):
        """The marker is a thin yellow label on the place tote's +x wall, not
        the base class's translucent box."""
        production = self.production
        plant = production.plant
        inspector = production.scene_graph.model_inspector()
        body = plant.GetBodyByName("placement_region_body")
        (gid,) = inspector.GetGeometries(
            plant.GetBodyFrameIdOrThrow(body.index()), Role.kIllustration
        )
        shape = inspector.GetShape(gid)
        self.assertLess(shape.width(), 0.005)
        X = plant.EvalBodyPoseInWorld(plant.CreateDefaultContext(), body)
        x_wall = production.place_tote_center_xy[0] + production.place_tote_size[0] / 2
        self.assertAlmostEqual(X.translation()[0] - shape.width() / 2, x_wall, places=6)
        self.assertLess(
            X.translation()[2], production.table_height + production.tote_height
        )
        rgba = inspector.GetIllustrationProperties(gid).GetProperty("phong", "diffuse")
        self.assertEqual(rgba.a(), 1.0)
        self.assertGreater(rgba.r(), 0.9)
        self.assertLess(rgba.b(), 0.3)

    def test_other_parts_clear_of_the_fingers(self):
        """The other parts sit to either side of the part along x (the fingers
        close along y), inside the pick tote and clear of the part."""
        production = self.production
        plant = production.plant
        context = plant.CreateDefaultContext()
        lo, hi = production.object_geometry.world_bounding_box(production.X_WorldObject)
        inner_lo, inner_hi = HumanoidToteSort1.tote_inside(
            production.pick_tote_center_xy, production.pick_tote_size
        )
        inspector = production.scene_graph.model_inspector()
        for ii in range(len(production.other_parts)):
            body = plant.GetBodyByName(f"other_part{ii}_body")
            X = plant.EvalBodyPoseInWorld(context, body)
            (gid,) = inspector.GetGeometries(
                plant.GetBodyFrameIdOrThrow(body.index()), Role.kIllustration
            )
            shape = inspector.GetShape(gid)
            half = np.array([shape.width(), shape.depth(), shape.height()]) / 2
            p = X.translation()
            self.assertTrue(np.all(p[:2] - half[:2] >= inner_lo - 1e-9))
            self.assertTrue(np.all(p[:2] + half[:2] <= inner_hi + 1e-9))
            # Beside the part along x, not in the fingers' way along y
            self.assertTrue(
                p[0] - half[0] > hi[0] + 0.003 or p[0] + half[0] < lo[0] - 0.003
            )
            self.assertAlmostEqual(p[2] - half[2], production.tote_floor_height)

    def test_default_cameras(self):
        """Four 1280 x 720 cameras, three of them tilted about their view axis."""
        cameras = self.production.default_cameras()
        for camera in cameras:
            self.assertEqual((camera.width, camera.height), (1280, 720))
        self.assertEqual(
            [c.name for c in cameras], ["hero", "closeup", "wide", "front"]
        )
        tilted = 0
        for camera in cameras:
            # Camera x (image right) has a vertical part when it is tilted
            x_up = camera.X_PC.rotation().col(0)[2]
            tilted += abs(x_up) > np.sin(np.deg2rad(0.5))
            self.assertLess(abs(x_up), np.sin(np.deg2rad(3.0)))
        self.assertEqual(tilted, 3)


class HumanoidToteSort1ConstructionTest(unittest.TestCase):
    def test_without_dressing(self):
        """warehouse_dressing=False leaves out the scenery and other parts,
        but keeps the cart, the totes and the label."""
        production = HumanoidToteSort1(
            meshcat_port_number=None, warehouse_dressing=False
        )
        production.add_supporting_cast()
        plant = production.plant
        for name in ["table", "pick_tote", "place_tote", "placement_region"]:
            self.assertTrue(_has_model(plant, name))
        for name in ["warehouse_floor", "other_part0"]:
            self.assertFalse(_has_model(plant, name))

    def test_other_parts_skip_the_part(self):
        """An other part that would touch the part's start is left out."""
        floor = HumanoidToteSort1.table_height + HumanoidToteSort1.tote_wall
        x0, y0 = HumanoidToteSort1.pick_tote_center_xy
        dx, dy = HumanoidToteSort1.other_parts[0][1]
        production = HumanoidToteSort1(
            meshcat_port_number=None,
            X_WorldObject=RigidTransform([x0 + dx, y0 + dy, floor + 0.035]),
        )
        production.add_supporting_cast()
        self.assertFalse(_has_model(production.plant, "other_part0"))
        self.assertTrue(_has_model(production.plant, "other_part1"))

    def test_orientations(self):
        """The parts start as modelled (upright); the soup can, if used,
        still stands upright as in HumanoidTabletop1."""
        self.assertIs(
            HumanoidToteSort1.object_orientations, TABLETOP_OBJECT_ORIENTATIONS
        )
        self.assertIsNotNone(HumanoidToteSort1.object_orientations.get(SOUP_CAN_URL))
        for choice in TOTE_PARTS:
            self.assertIsNone(
                HumanoidToteSort1.object_orientations.get(tote_part_path(choice))
            )

    def test_part_reach(self):
        """How far each part reaches from its origin at any yaw, and the
        default region leaves that much room inside the place tote."""
        self.assertAlmostEqual(
            part_reach(_object_geometry(tote_part_path("orange_block"))),
            np.hypot(0.0225, 0.0225),
        )
        self.assertAlmostEqual(
            part_reach(_object_geometry(tote_part_path("green_cylinder"))),
            np.hypot(0.022, 0.022),
        )
        inner_lo, inner_hi = HumanoidToteSort1.tote_inside(
            HumanoidToteSort1.place_tote_center_xy, HumanoidToteSort1.place_tote_size
        )
        room = (inner_hi - inner_lo - HumanoidToteSort1.placement_region_size[:2]) / 2
        for choice in TOTE_PARTS:
            reach = part_reach(_object_geometry(tote_part_path(choice)))
            self.assertTrue(np.all(room >= reach))

    def test_tote_parts(self):
        """
        Each part is written by the simple URDF writer with the size, mass,
        inertia, color and friction it is declared with; the file is reused,
        and a changed definition gets a new one.
        """
        from pydrake.all import (
            AddMultibodyPlantSceneGraph,
            DiagramBuilder,
            Parser,
            Role,
        )

        expected = {
            "orange_block": ("box", (0.045, 0.045, 0.07), 0.15),
            "blue_block": ("box", (0.05, 0.04, 0.06), 0.13),
            "green_cylinder": ("cylinder", (0.022, 0.065), 0.11),
        }
        self.assertEqual(set(TOTE_PARTS), set(expected))
        with tempfile.TemporaryDirectory() as d:
            for choice, (kind, dims, mass) in expected.items():
                with self.subTest(part=choice):
                    path = tote_part_path(choice, directory=d)
                    self.assertTrue(os.path.isabs(path))
                    self.assertEqual(tote_part_path(choice, directory=d), path)
                    builder = DiagramBuilder()
                    plant, scene_graph = AddMultibodyPlantSceneGraph(builder, 1e-3)
                    (model,) = Parser(plant).AddModels(path)
                    plant.Finalize()
                    (body_index,) = plant.GetBodyIndices(model)
                    body = plant.get_body(body_index)
                    self.assertAlmostEqual(body.default_mass(), mass)
                    inertia = body.default_rotational_inertia().CopyToFullMatrix3()
                    if kind == "box":
                        lx, ly, lz = dims
                        moments = (
                            mass
                            * np.array([ly**2 + lz**2, lx**2 + lz**2, lx**2 + ly**2])
                            / 12.0
                        )
                    else:
                        r, length = dims
                        side = mass * (3 * r**2 + length**2) / 12.0
                        moments = np.array([side, side, mass * r**2 / 2.0])
                    np.testing.assert_allclose(np.diag(inertia), moments)
                    inspector = scene_graph.model_inspector()
                    (gid,) = inspector.GetGeometries(
                        plant.GetBodyFrameIdOrThrow(body_index), Role.kProximity
                    )
                    shape = inspector.GetShape(gid)
                    if kind == "box":
                        np.testing.assert_allclose(
                            [shape.width(), shape.depth(), shape.height()], dims
                        )
                    else:
                        np.testing.assert_allclose(
                            [shape.radius(), shape.length()], dims
                        )
                    friction = inspector.GetProximityProperties(gid).GetProperty(
                        "material", "coulomb_friction"
                    )
                    self.assertEqual(
                        (friction.static_friction(), friction.dynamic_friction()),
                        (1.0, 1.0),
                    )
            # A changed definition is written to a new file
            changed = dataclasses.replace(TOTE_PARTS["blue_block"], mass=0.2)
            self.assertNotEqual(
                tote_part_path(changed, directory=d),
                tote_part_path("blue_block", directory=d),
            )
            self.assertEqual([p for p in os.listdir(d) if p.endswith(".tmp")], [])

    def test_refuses_pedestal_arguments(self):
        with self.assertRaises(TypeError):
            HumanoidToteSort1(meshcat_port_number=None, pedestal_yaw=0.5)
        self.assertNotIn("pedestal_yaw", HumanoidToteSort1.accepted_arguments())
        self.assertIn("warehouse_dressing", HumanoidToteSort1.accepted_arguments())

    def test_scenario_checks(self):
        """The defaults pass; parts outside the pick tote, off its floor or
        out of reach, and regions off the place tote's floor or without room
        for the part, do not."""
        Scenario = HumanoidToteSort1.Scenario
        floor = HumanoidToteSort1.table_height + HumanoidToteSort1.tote_wall

        def part_at(x, y, z, rpy=(0, 0, 0)):
            return {"X_WorldObject": {"xyz": [x, y, z], "rpy": list(rpy)}}

        Scenario.validate({})
        Scenario.validate(
            {
                "path_to_object": "green_cylinder",
                **part_at(0.26, -0.18, floor + 0.0325),
                "placement_center": [0.28, 0.01, floor + 0.06],
                "placement_size": [0.06, 0.06, 0.12],
            }
        )
        # Turned about z is fine
        Scenario.validate(part_at(0.24, -0.20, floor + 0.035, (0, 0, 0.785)))
        for values, message in [
            # Beyond the right hand's reach into the tote
            (part_at(0.29, -0.20, floor + 0.035), "X_WorldObject"),
            # The orange block (4.5 cm) 5.5 cm off center along y: into the wall
            (part_at(0.24, -0.2475 - 0.0075, floor + 0.035), "X_WorldObject"),
            (part_at(0.24, -0.24, floor + 0.035, (0, 0, 0.0)), None),
            (part_at(0.20, -0.2475 - 0.002, floor + 0.035), "pick tote"),
            (part_at(0.24, -0.20, floor + 0.02), "below the pick tote's floor"),
            # On its side: the starter grasps from above, and the region's
            # room for the part assumes it stands upright
            (
                part_at(0.24, -0.20, floor + 0.0225, (1.5708, 0, 0)),
                "must start upright",
            ),
            (part_at(0.24, -0.20, floor + 0.07), "above the pick tote's floor"),
            (
                {"placement_center": [0.27, 0.0, floor + 0.2]},
                "not on the place tote's floor",
            ),
            (
                # Inside the walls as a box, but a part turned in its corner
                # would reach past them
                {
                    "placement_center": [0.26, 0.0, floor + 0.06],
                    "placement_size": [0.095, 0.095, 0.12],
                },
                "with room for the part",
            ),
            # Room for the cylinder, but past where the open fingers reach
            (
                {
                    "path_to_object": "green_cylinder",
                    "placement_center": [0.27, 0.022, floor + 0.06],
                    "placement_size": [0.05, 0.05, 0.12],
                },
                "placement_center",
            ),
            ({"placement_size": [0.16, 0.16, 0.12]}, "placement_size"),
            ({"placement_yaw_range": [0.7, 0.9]}, "placement_yaw_range"),
            ({"placement_yaw_range": [0.1, -1.0]}, "greater than the maximum"),
            ({"path_to_object": "soup_can"}, "path_to_object"),
        ]:
            with self.subTest(values=values):
                if message is None:
                    Scenario.validate(values)
                else:
                    with self.assertRaisesRegex(ScenarioError, message):
                        Scenario.validate(values)

    def test_every_part_plans(self):
        """The starter's grasp and planner plan the whole task for each part."""
        for choice in TOTE_PARTS:
            with self.subTest(part=choice):
                kwargs = HumanoidToteSort1.Scenario.constructor_kwargs(
                    {"path_to_object": choice}
                )
                production = HumanoidToteSort1(
                    meshcat_port_number=None, warehouse_dressing=False, **kwargs
                )
                planning, carry = starter.make_planner(production)
                production.easy_cast_and_build(
                    planning,
                    starter.make_grasp_selection(production),
                    with_watcher=False,
                    carry_planning_algorithm=carry,
                )
                self.assertIsNotNone(production.motion_plan)

    def test_scenario_corners_plan(self):
        """
        Scenarios at the corners of what the checks allow plan with the
        starter: the part at the ends of its range, and the region at the
        ends of its range.
        """
        floor = HumanoidToteSort1.table_height + HumanoidToteSort1.tote_wall
        small = [0.05, 0.05, 0.12]
        for values in [
            {
                "X_WorldObject": {
                    "xyz": [0.27, -0.2475, floor + 0.035],
                    "rpy": [0, 0, 0],
                }
            },
            {
                "path_to_object": "green_cylinder",
                "X_WorldObject": {
                    "xyz": [0.182, -0.152, floor + 0.0325],
                    "rpy": [0, 0, 0],
                },
            },
            {"placement_center": [0.293, 0.02, floor + 0.06], "placement_size": small},
            {
                "placement_center": [0.247, -0.023, floor + 0.06],
                "placement_size": small,
            },
        ]:
            with self.subTest(values=values):
                HumanoidToteSort1.Scenario.validate(values)
                production = HumanoidToteSort1(
                    meshcat_port_number=None,
                    warehouse_dressing=False,
                    **HumanoidToteSort1.Scenario.constructor_kwargs(values),
                )
                planning, carry = starter.make_planner(production)
                production.easy_cast_and_build(
                    planning,
                    starter.make_grasp_selection(production),
                    with_watcher=False,
                    carry_planning_algorithm=carry,
                )
                self.assertIsNotNone(production.motion_plan)

    def test_planner_gives_up(self):
        """A region whose yaw the arm cannot carry the part to (the Scenario
        refuses it) fails to plan instead of hanging."""
        production = HumanoidToteSort1(
            meshcat_port_number=None,
            warehouse_dressing=False,
            placement_yaw_range=[2.5, 3.0],
        )
        planning, carry = starter.make_planner(production)
        with self.assertRaisesRegex(RuntimeError, "found no path"):
            production.easy_cast_and_build(
                planning,
                starter.make_grasp_selection(production),
                with_watcher=False,
                carry_planning_algorithm=carry,
            )

    def test_metrics_need_a_run(self):
        production = HumanoidToteSort1(meshcat_port_number=None)
        with self.assertRaises(ValueError):
            production.metrics()


class HumanoidToteSort1RunTest(unittest.TestCase):
    def test_starter_moves_the_part(self):
        """
        The starter's top-down grasp and RRT-Connect planner move the part
        into the place tote: the script ends in kDone, placement_success is
        True, the metrics have every name Saphira compares, and the metadata
        describes the cart and the totes.
        """
        production = HumanoidToteSort1(meshcat_port_number=None)
        planning, carry = starter.make_planner(production)
        diagram, diagram_context = production.easy_cast_and_build(
            planning,
            starter.make_grasp_selection(production),
            with_watcher=False,
            carry_planning_algorithm=carry,
        )
        metadata = json.loads(production.metadata_path.read_text())
        self.assertNotIn("table", metadata)
        self.assertEqual(metadata["cart"]["height"], production.table_height)
        self.assertEqual(
            metadata["totes"]["place"]["center_xy"],
            list(production.place_tote_center_xy),
        )
        self.assertTrue(metadata["warehouse_dressing"])
        self.assertEqual(
            metadata["other_parts"],
            [
                {"part": "blue_block", "offset_xy": [-0.054, 0.02]},
                {"part": "blue_block", "offset_xy": [0.054, -0.02]},
            ],
        )

        simulator = Simulator(diagram, diagram_context)
        production.add_termination_monitor(simulator)
        simulator.AdvanceTo(production.time_limit)

        self.assertTrue(production.evaluate_placement(diagram_context))
        self.assertEqual(
            production.script_state(diagram_context), PickAndPlaceScriptState.kDone
        )
        metrics = starter.saphira_metrics(production)
        self.assertEqual(set(metrics), set(HUMANOID_TOTE_SORT1_METRICS))
        self.assertIs(starter.SAPHIRA_METRICS, HUMANOID_TOTE_SORT1_METRICS)
        self.assertEqual(metrics["Pick and Place: Placement Success"], 1.0)
        self.assertLess(metrics["Pick and Place: Distance to Region Center"], 0.03)
        self.assertGreater(metrics["Pick and Place: Min Path Clearance"], 0.0)
        self.assertLess(metrics["Pick and Place: Carry Tilt"], np.deg2rad(5.0))

        # The part ends inside the place tote, on its floor
        final = production.X_WorldObject_final
        inner_lo, inner_hi = HumanoidToteSort1.tote_inside(
            production.place_tote_center_xy, production.place_tote_size
        )
        lo, hi = production.object_geometry.world_bounding_box(final)
        self.assertTrue(np.all(lo[:2] >= inner_lo) and np.all(hi[:2] <= inner_hi))
        self.assertAlmostEqual(lo[2], production.tote_floor_height, delta=2e-3)

        metadata = json.loads(production.metadata_path.read_text())
        self.assertEqual(metadata["metrics"], metrics)


if __name__ == "__main__":
    unittest.main()
