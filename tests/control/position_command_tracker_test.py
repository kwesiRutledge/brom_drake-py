"""
Description
-----------
Tests JointTrajectoryTable (sampling, interpolation, CSV files), JointServo (its torque,
its limits, holding commands) and PositionCommandTracker, the performer built from them.
Whole productions with it are tested in tests/productions/tracking.
"""

import tempfile
import unittest
import warnings
from pathlib import Path
from types import SimpleNamespace

import numpy as np
from pydrake.all import (
    ConstantVectorSource,
    DiagramBuilder,
    DiscreteTimeDelay,
    LeafSystem,
    LogVectorOutput,
    PiecewisePolynomial,
    Simulator,
    TrajectorySource,
)

from brom_drake.all import (
    InverseServoShaper,
    JointServo,
    JointTrajectoryTable,
    PositionCommandTracker,
    find_missing_role_ports,
    find_performers,
    kJointTrajectoryTracker,
    load_performer_factory,
)
from brom_drake.stations.classical import TrossenWidowXAIStation, UF850Station

Q = np.array([0.1, -0.3, -1.2, 0.3, 0.2, 0.4])


def uf850_plant(**kwargs):
    station = UF850Station(meshcat_port_number=None, time_step=1e-3, **kwargs)
    station.Finalize()
    return station.controller_plant


def frictionless_station():
    """A UF850 with a torque input and no dry friction."""
    station = UF850Station(
        meshcat_port_number=None, time_step=1e-3, use_built_in_arm_controller=False
    )
    for index in station.plant.GetJointIndices(station.arm):
        joint = station.plant.get_joint(index)
        if joint.num_velocities() == 1 and hasattr(joint, "set_default_dry_friction"):
            joint.set_default_dry_friction(0.0)
    station.Finalize()
    return station


def connect_servo(builder, station, servo):
    """Connects everything but the servo's command."""
    for name, port in [
        ("measured_arm_position", servo.position_port),
        ("measured_arm_velocity", servo.velocity_port),
    ]:
        builder.Connect(station.GetOutputPort(name), port)
    builder.Connect(servo.get_output_port(), station.GetInputPort("applied_arm_torque"))


class Ramp(LeafSystem):
    """Outputs Q + t on every joint."""

    def __init__(self):
        LeafSystem.__init__(self)
        self.DeclareVectorOutputPort(
            "y", 6, lambda context, y: y.SetFromVector(Q + context.get_time())
        )


class JointTrajectoryTableTest(unittest.TestCase):
    def table(self, **kwargs):
        rng = np.random.default_rng(0)
        fields = dict(times=[0.0, 0.1, 0.3], positions=rng.normal(size=(3, 6)))
        return JointTrajectoryTable(**{**fields, **kwargs})

    def test_from_reference(self):
        """Test the samples, up to the end of the reference and not past the next."""
        reference = SimpleNamespace(
            duration=0.3, evaluate=lambda t: (Q * t, Q, np.zeros(6))
        )
        table = JointTrajectoryTable.from_reference(reference, 0.1)
        np.testing.assert_allclose(table.times, [0.0, 0.1, 0.2, 0.3])
        np.testing.assert_allclose(table.positions[-1], 0.3 * Q)
        np.testing.assert_allclose(table.velocities, np.tile(Q, (4, 1)))
        reference.duration = 0.31
        table = JointTrajectoryTable.from_reference(reference, 0.1)
        self.assertAlmostEqual(table.times[-1], 0.4)

    def test_position_at(self):
        """Test interpolating between rows, and holding the ends."""
        table = self.table()
        for t, expected in [
            (-1.0, table.positions[0]),
            (0.1, table.positions[1]),
            (0.15, 0.75 * table.positions[1] + 0.25 * table.positions[2]),
            (0.3, table.positions[2]),
            (9.0, table.positions[2]),
        ]:
            np.testing.assert_allclose(table.position_at(t), expected)

    def test_csv_round_trip(self):
        """Test that a file gives back exactly what was saved."""
        rng = np.random.default_rng(1)
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / "commands.csv"
            for extra in [
                {},
                dict(velocities=rng.normal(size=(3, 6))),
                {k: rng.normal(size=(3, 6)) for k in ["velocities", "accelerations"]},
            ]:
                table = self.table(**extra)
                table.save(path)
                loaded = JointTrajectoryTable.load(path)
                for name in ["times", "positions", "velocities", "accelerations"]:
                    expected, actual = getattr(table, name), getattr(loaded, name)
                    if expected is None:
                        self.assertIsNone(actual)
                    else:
                        np.testing.assert_array_equal(actual, expected)

    def test_files_from_other_programs(self):
        """Test other column orders and extra columns, and the errors for bad files."""
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / "commands.csv"
            path.write_text(
                "# position_2_rad, note, time_s, position_1_rad,\n2,ok,0,1,\n4,,0.5,3,\n\n"
            )
            table = JointTrajectoryTable.load(path)
            np.testing.assert_allclose(table.times, [0.0, 0.5])
            np.testing.assert_allclose(table.positions, [[1, 2], [3, 4]])
            for text, message in [
                ("", "empty"),
                ("t,q1\n0,1\n", "header row with time_s"),
                ("time_s,position_1_rad\n0,x\n", "without a number for position_1_rad"),
                ("time_s,position_1_rad\n0\n", "without a number for position_1_rad"),
                ("time_s,position_1_rad\n", "at least one time"),
                ("time_s,position_1_rad\n1,0\n0,0\n", "strictly increasing"),
                (
                    "time_s,position_1_rad,position_2_rad,velocity_1_rad_per_s\n"
                    "0,1,2,3\n",
                    r"velocity columns for the joints \[1\]; it needs \[1, 2\]",
                ),
                (
                    "time_s,position_0_rad,position_1_rad\n0,1,2\n",
                    r"joints \[0, 1\]; it needs \[1\]",
                ),
                (
                    "time_s,position_1_rad,position_3_rad\n0,1,2\n",
                    r"joints \[1, 3\]; it needs \[1, 2, 3\]",
                ),
                (
                    "time_s,position_1_rad,position_1_rad\n0,1,2\n",
                    r"joints \[1, 1\]; it needs \[1\]",
                ),
                (
                    "time_s,position_1_rad,position_01_rad\n0,1,2\n",
                    r"joints \[1, 1\]; it needs \[1\]",
                ),
                (
                    "time_s,position_1_rad,position_2_deg\n0,1,2\n",
                    "must be named like position_1_rad",
                ),
                (
                    "time_s,time_s,position_1_rad\n0,0,1\n",
                    "more than one column time_s",
                ),
            ]:
                path.write_text(text)
                with self.subTest(message=message):
                    with self.assertRaisesRegex(ValueError, message):
                        JointTrajectoryTable.load(path)

    def test_bad_tables(self):
        """Test the errors for shapes that do not match and values that are not finite."""
        for bad, message in [
            (dict(times=[]), "at least one time"),
            (dict(times=[0.0, 0.1, 0.1]), "strictly increasing"),
            (dict(times=[0.0, 0.1]), "one row for each of the 2 times"),
            (dict(positions=np.full((3, 6), np.nan)), "not finite"),
            (dict(positions=None), "needs positions"),
            (dict(positions=np.zeros((3, 0))), "one column per joint"),
            (dict(velocities=np.zeros((3, 5))), "velocities has the shape"),
        ]:
            with self.subTest(message=message):
                with self.assertRaisesRegex(ValueError, message):
                    self.table(**bad)


class JointServoTest(unittest.TestCase):
    def torque(self, servo, command, q, v):
        """The servo's torque right after it reads a command."""
        builder = DiagramBuilder()
        builder.AddSystem(servo)
        for port, value in [
            (servo.command_port, command),
            (servo.position_port, q),
            (servo.velocity_port, v),
        ]:
            source = builder.AddSystem(ConstantVectorSource(value))
            builder.Connect(source.get_output_port(), port)
        simulator = Simulator(builder.Build())
        simulator.Initialize()
        context = servo.GetMyContextFromRoot(simulator.get_context())
        return servo.get_output_port().Eval(context)

    def test_torque(self):
        """Test each term of the torque, and the effort limits."""
        plant = uf850_plant()
        context = plant.CreateDefaultContext()
        plant.SetPositions(context, Q)
        gravity = -plant.CalcGravityGeneralizedForces(context)
        gain, damping = np.arange(1, 7) * 100.0, np.arange(1, 7) * 1.0
        error, v = np.full(6, 0.01), np.full(6, 0.2)

        def servo():
            return JointServo(plant, position_gain=gain, damping=damping)

        np.testing.assert_allclose(
            self.torque(servo(), Q + error, Q, v),
            gravity + gain * error - damping * v,
        )
        limits = [382.5, 382.5, 243.525, 117.3, 38.25, 38.25]
        for sign in [1, -1]:
            np.testing.assert_allclose(
                self.torque(servo(), Q + sign * 100, Q, v), sign * np.array(limits)
            )

    def test_default_gains(self):
        """Test the documented defaults, and that the damping follows the gain."""
        plant = uf850_plant()
        servo = JointServo(plant)
        np.testing.assert_allclose(servo.position_gain, 10 * servo.effort_limits)
        np.testing.assert_allclose(servo.damping, 0.05 * servo.position_gain)
        servo.configure(position_gain=1000.0)
        np.testing.assert_allclose(servo.damping, np.full(6, 50.0))
        servo.configure(damping=20.0)
        servo.configure(position_gain=2000.0, hold_time=0.01)  # damping was given
        np.testing.assert_allclose(servo.position_gain, np.full(6, 2000.0))
        np.testing.assert_allclose(servo.damping, np.full(6, 20.0))
        servo.configure()  # None changes nothing
        self.assertEqual(servo.hold_time, 0.01)
        np.testing.assert_allclose(servo.position_gain, np.full(6, 2000.0))

    def test_commands_are_held(self):
        """Test that a new command is read every hold_time, and not in between."""
        plant = uf850_plant()
        for hold_time in [0.004, 0.01]:
            servo = JointServo(plant, position_gain=1.0, damping=0.0)
            servo.configure(hold_time=hold_time)  # after construction
            builder = DiagramBuilder()
            builder.AddSystem(servo)
            ramp = builder.AddSystem(Ramp())
            zero = builder.AddSystem(ConstantVectorSource(np.zeros(6)))
            builder.Connect(ramp.get_output_port(), servo.command_port)
            builder.Connect(zero.get_output_port(), servo.position_port)
            builder.Connect(zero.get_output_port(), servo.velocity_port)
            log = LogVectorOutput(servo.get_output_port(), builder, 0.001)
            simulator = Simulator(builder.Build())
            simulator.AdvanceTo(0.05)
            data = log.FindLog(simulator.get_context())
            torque = data.data()[0]
            changes = data.sample_times()[1:][np.abs(np.diff(torque)) > 1e-9]
            # A command takes effect one step after it is read, as in any discrete loop
            expected = np.arange(1, len(changes) + 1) * hold_time + 0.001
            np.testing.assert_allclose(changes, expected, atol=1e-9)
            self.assertGreater(len(changes), 3)

    def test_bad_settings(self):
        """Test the errors for settings that make no sense."""
        plant = uf850_plant()
        for bad, message in [
            (dict(position_gain=-1.0), "position_gain must be"),
            (dict(position_gain=0.0), "position_gain must be positive"),
            (dict(position_gain=[1.0, 2.0]), "position_gain must be"),
            (dict(damping=np.nan), "damping must be"),
            (dict(hold_time=0.0), "hold_time must be positive"),
        ]:
            with self.subTest(**bad):
                with self.assertRaisesRegex(ValueError, message):
                    JointServo(plant, **bad)

    def test_hold_that_does_not_divide_the_time_step(self):
        """Test a 2.5 ms hold at 1 ms steps, starting at 0.0107 s."""
        servo = JointServo(uf850_plant(), position_gain=1.0, damping=0.0)
        servo.configure(hold_time=0.0025)
        builder = DiagramBuilder()
        builder.AddSystem(servo)
        ramp = builder.AddSystem(Ramp())
        zero = builder.AddSystem(ConstantVectorSource(np.zeros(6)))
        clock = builder.AddSystem(DiscreteTimeDelay(1e-3, 1, 1))  # sets the steps
        time = builder.AddSystem(ConstantVectorSource([0.0]))
        builder.Connect(time.get_output_port(), clock.get_input_port())
        builder.Connect(ramp.get_output_port(), servo.command_port)
        builder.Connect(zero.get_output_port(), servo.position_port)
        builder.Connect(zero.get_output_port(), servo.velocity_port)
        simulator = Simulator(builder.Build())
        simulator.get_mutable_context().SetTime(0.0107)
        simulator.Initialize()
        read = []
        for _ in range(30):
            context = servo.GetMyContextFromRoot(simulator.get_context())
            read.append(context.get_discrete_state(0).get_value()[0] - Q[0])
            simulator.AdvanceTo(simulator.get_context().get_time() + 0.001)
        read = np.unique(np.round(read, 9))
        self.assertAlmostEqual(read[0], 0.0107)  # the first command, right away
        self.assertLessEqual(np.max(np.diff(read)), 0.0035 + 1e-9)
        self.assertAlmostEqual(np.mean(np.diff(read[1:])), 0.0025, delta=3e-4)

    def swing(self, damping, q0):
        """The arm's largest late joint speed, held at q0 by a servo, frictionless."""
        station = frictionless_station()
        builder = DiagramBuilder()
        builder.AddSystem(station)
        servo = builder.AddSystem(
            JointServo(station.controller_plant, position_gain=500.0, damping=damping)
        )
        command = builder.AddSystem(ConstantVectorSource(q0 + 0.01))
        builder.Connect(command.get_output_port(), servo.command_port)
        connect_servo(builder, station, servo)
        simulator = Simulator(builder.Build())
        root = simulator.get_mutable_context()
        context = station.plant.GetMyMutableContextFromRoot(root)
        station.plant.SetPositions(context, station.arm, q0)
        # Call the limit off, to see what happens beyond it
        limit, servo.check_stability = servo.check_stability, lambda q: None
        simulator.AdvanceTo(2.0)
        refused = False
        try:
            limit(q0)
        except ValueError:
            refused = True
        return refused, np.max(
            np.abs(station.plant.GetVelocities(context, station.arm))
        )

    def test_stability_limit_is_where_simulations_blow_up(self):
        """Test joint6's damping on both sides of the limit, about 200 N m s/rad."""
        for damping6, expected in [(180.0, False), (220.0, True)]:
            with self.subTest(damping6=damping6):
                refused, speed = self.swing([20.0] * 5 + [damping6], Q)
                self.assertEqual(refused, expected)
                if refused:
                    self.assertGreater(speed, 0.05)
                else:
                    self.assertLess(speed, 1e-3)

    def test_refuses_light_arms(self):
        """Test models with no motor inertia, whose wrists are very light."""
        servo = JointServo(uf850_plant(reflected_inertia=0.0))
        with self.assertRaisesRegex(ValueError, "unstable at a time step.*joint6"):
            servo.check_stability(Q)
        station = TrossenWidowXAIStation(meshcat_port_number=None)
        station.Finalize()
        with self.assertRaisesRegex(ValueError, "motors' inertia"):
            JointServo(station.controller_plant).check_stability(np.zeros(6))
        with self.assertRaisesRegex(ValueError, "unstable"):  # when it starts
            self.torque(servo, Q, Q, np.zeros(6))

    def test_lag_matches_a_simulation(self):
        """Test the documented lag against joint1 turning at 0.5 rad/s, frictionless."""
        for settings in [
            {},
            dict(hold_time=0.02),
            dict(position_gain=2000.0, damping=50.0, hold_time=0.001),
        ]:
            with self.subTest(**settings):
                station = frictionless_station()
                builder = DiagramBuilder()
                builder.AddSystem(station)
                servo = builder.AddSystem(
                    JointServo(station.controller_plant, **settings)
                )
                # A joint1-only ramp: Q, plus 0.5 t on joint1
                ramp = builder.AddSystem(
                    TrajectorySource(
                        PiecewisePolynomial.FirstOrderHold(
                            [0.0, 2.0], np.column_stack([Q, Q + np.eye(6)[0]])
                        )
                    )
                )
                builder.Connect(ramp.get_output_port(), servo.command_port)
                connect_servo(builder, station, servo)
                simulator = Simulator(builder.Build())
                root = simulator.get_mutable_context()
                context = station.plant.GetMyMutableContextFromRoot(root)
                station.plant.SetPositions(context, station.arm, Q)
                simulator.AdvanceTo(1.0)
                lags = []
                for _ in range(40):  # over whole holds
                    simulator.AdvanceTo(root.get_time() + 0.001)
                    q1 = station.plant.GetPositions(context, station.arm)[0]
                    lags.append(root.get_time() - (q1 - Q[0]) / 0.5)
                self.assertAlmostEqual(np.mean(lags), servo.lag[0], delta=6e-4)

    def test_start_in_a_pose_that_is_too_light(self):
        """Test that it is an error, or a warning once the path has been checked."""
        servo = JointServo(uf850_plant(reflected_inertia=0.0))
        with self.assertRaisesRegex(ValueError, "unstable"):
            self.torque(servo, Q, Q, np.zeros(6))
        servo = JointServo(uf850_plant(reflected_inertia=0.0))
        servo._path_is_checked = True
        with self.assertWarnsRegex(UserWarning, "where the arm starts.*unstable"):
            self.torque(servo, Q, Q, np.zeros(6))


class PositionCommandTrackerTest(unittest.TestCase):
    def setUp(self):
        self.plant = uf850_plant()
        self.reference = SimpleNamespace(
            duration=0.1, evaluate=lambda t: (Q + min(t, 0.1), np.ones(6), np.zeros(6))
        )

    def test_fills_the_role_and_is_discovered(self):
        """Test the ports, and finding the performer by name."""
        tracker = PositionCommandTracker(self.plant)
        self.assertEqual(find_missing_role_ports(kJointTrajectoryTracker, tracker), [])
        names = [info.name for info in find_performers(kJointTrajectoryTracker)]
        self.assertIn("position_command", names)
        factory = load_performer_factory(kJointTrajectoryTracker, "position_command")
        tracker = factory(self.plant, None, hold_time=0.002)
        self.assertIsInstance(tracker, PositionCommandTracker)
        self.assertEqual(tracker.servo.hold_time, 0.002)

    def test_shaper_gets_the_trajectory_and_the_servo(self):
        """Test what a shaper is given, and that its commands are used."""
        seen = {}

        def shaper(trajectory, servo):
            seen.update(trajectory=trajectory, servo=servo)
            return JointTrajectoryTable(trajectory.times, trajectory.positions + 1.0)

        tracker = PositionCommandTracker(self.plant, shaper=shaper, hold_time=0.01)
        self.assertIsNone(tracker.commands)
        tracker.prepare(self.reference)
        self.assertIs(seen["servo"], tracker.servo)
        self.assertEqual(len(seen["trajectory"].times), 11)
        self.assertIsNotNone(seen["trajectory"].accelerations)
        np.testing.assert_allclose(tracker.commands.positions[0], Q + 1.0)

    def test_a_shaper_that_was_not_prepared(self):
        """Test the error when the production never gives the whole trajectory."""
        tracker = PositionCommandTracker(self.plant, shaper=lambda table, servo: table)
        context = tracker.CreateDefaultContext()
        for i in range(tracker.num_input_ports()):
            tracker.get_input_port(i).FixValue(context, np.zeros(6))
        with self.assertRaisesRegex(RuntimeError, r"Call prepare\(reference\) first"):
            Simulator(tracker, context).Initialize()

    def test_commands_are_checked(self):
        """Test the errors for commands of the wrong kind or size."""
        five_joints = JointTrajectoryTable([0.0], np.zeros((1, 5)))
        with self.assertRaisesRegex(ValueError, "5 joints, but the arm has 6"):
            PositionCommandTracker(self.plant, commands=five_joints)
        tracker = PositionCommandTracker(
            self.plant, shaper=lambda table, servo: table.positions
        )
        with self.assertRaisesRegex(TypeError, "must be a JointTrajectoryTable"):
            tracker.prepare(self.reference)
        with self.assertRaisesRegex(ValueError, "not both"):
            PositionCommandTracker(
                self.plant, commands=five_joints, shaper=lambda table, servo: table
            )

    def test_commands_for_another_trajectory_warn(self):
        """Test commands in degrees, or for a motion that is over sooner."""
        desired = JointTrajectoryTable.from_reference(self.reference, 0.004)
        for positions, warns in [
            (desired.positions, False),
            (desired.positions + 0.1, False),
            (np.degrees(desired.positions), True),
        ]:
            commands = JointTrajectoryTable(desired.times, positions)
            tracker = PositionCommandTracker(self.plant, commands=commands)
            with warnings.catch_warnings(record=True) as caught:
                warnings.simplefilter("always")
                tracker.prepare(self.reference)
            self.assertEqual(
                any("in radians?" in str(w.message) for w in caught), warns
            )


class InverseServoShaperTest(unittest.TestCase):
    def setUp(self):
        self.plant = uf850_plant()
        self.servo = JointServo(self.plant, hold_time=0.001)

    def trajectory(self, q, v, a, n=5):
        rows = [np.tile(row, (n, 1)) for row in (q, v, a)]
        return JointTrajectoryTable(0.001 * np.arange(n), *rows)

    def test_servo_applies_the_torque_of_the_motion(self):
        """Test the commands against the arm's equations of motion, in every row."""
        rng = np.random.default_rng(0)
        n = 4
        q = Q + rng.uniform(-0.4, 0.4, (n, 6))
        v = rng.uniform(-0.6, 0.6, (n, 6))
        v[1] = [0.01, -0.01, 0.005, 0.0, -0.02, 0.01]  # where the sign is smoothed
        a = rng.uniform(-3.0, 3.0, (n, 6))
        friction = np.array([3.0, 2.0, 2.0, 1.0, 1.0, 0.5])
        # Rows far apart, so that taking them ahead of time hardly matters
        times = 1e6 * np.arange(n)
        commands = InverseServoShaper(friction, friction_speed=0.01)(
            JointTrajectoryTable(times, q, v, a), self.servo
        )
        context = self.plant.CreateDefaultContext()
        for k in range(n):
            self.plant.SetPositions(context, q[k])
            self.plant.SetVelocities(context, v[k])
            expected = (
                self.plant.CalcMassMatrix(context) @ a[k]
                + self.plant.CalcBiasTerm(context)
                + self.servo.joint_damping * v[k]
                + friction * np.tanh(v[k] / 0.01)
            )
            applied = (
                self.servo.position_gain * (commands.positions[k] - q[k])
                - self.servo.damping * v[k]
            )
            np.testing.assert_allclose(applied, expected, atol=1e-4)

    def test_warns_beyond_the_effort_limits(self):
        moving = self.trajectory(Q, np.full(6, 0.1), np.zeros(6))
        with self.assertWarnsRegex(UserWarning, "times the effort limit of .*joint"):
            InverseServoShaper(friction=500.0)(moving, self.servo)
        with warnings.catch_warnings():
            warnings.simplefilter("error")
            InverseServoShaper()(moving, self.servo)

    def test_effort_limits_count_gravity(self):
        """Test the warning just above and below what one joint needs."""
        v, a = np.full(6, 0.1), np.ones(6)
        context = self.plant.CreateDefaultContext()
        self.plant.SetPositions(context, Q)
        self.plant.SetVelocities(context, v)
        needed = np.abs(
            self.plant.CalcMassMatrix(context) @ a
            + self.plant.CalcBiasTerm(context)
            + self.servo.joint_damping * v
            - self.plant.CalcGravityGeneralizedForces(context)
        )
        self.servo.effort_limits = np.full(6, 1e6)
        self.servo.effort_limits[2] = 0.98 * needed[2]
        with self.assertWarnsRegex(UserWarning, "effort limit of .*joint3"):
            InverseServoShaper(friction=0.0)(self.trajectory(Q, v, a), self.servo)
        self.servo.effort_limits[2] = 1.02 * needed[2]
        with warnings.catch_warnings():
            warnings.simplefilter("error")
            InverseServoShaper(friction=0.0)(self.trajectory(Q, v, a), self.servo)

    def test_friction(self):
        """Test the model's friction by default, and none for a joint at rest."""
        v = np.array([0.5, 0.0, 0.0, 0.0, 0.0, -0.5])
        moving = self.trajectory(Q, v, np.zeros(6))
        default, none = [
            InverseServoShaper(friction)(moving, self.servo).positions[0]
            for friction in (None, 0.0)
        ]
        joints = [
            self.plant.get_joint(i)
            for i in self.plant.GetJointIndices()
            if self.plant.get_joint(i).num_velocities() == 1
        ]
        friction = np.array(
            [getattr(j, "default_dry_friction", lambda: 0.0)() for j in joints]
        )
        np.testing.assert_allclose(
            self.servo.position_gain * (default - none),
            friction * np.sign(v),
            atol=1e-9,
        )

    def test_commands_are_taken_ahead_of_time(self):
        """Test that they make up for how long the servo holds each one."""
        servo = JointServo(self.plant, damping=0.0, hold_time=0.01)
        reference = SimpleNamespace(
            duration=0.5,
            evaluate=lambda t: (Q + 0.1 * min(t, 0.5), np.zeros(6), np.zeros(6)),
        )
        desired = JointTrajectoryTable.from_reference(reference, 0.01)
        commands = InverseServoShaper(0.0)(desired, servo)
        early = commands.positions - desired.positions
        np.testing.assert_allclose(early[:-1], 0.1 * 0.0055, atol=1e-9)
        np.testing.assert_allclose(early[-1], 0.0, atol=1e-9)

    def test_bad_values(self):
        for kwargs, message in [
            (dict(friction=-1.0), "friction must be"),
            (dict(friction=np.nan), "friction must be"),
            (dict(friction_speed=0.0), "friction_speed must be positive"),
        ]:
            with self.subTest(**kwargs), self.assertRaisesRegex(ValueError, message):
                InverseServoShaper(**kwargs)
        trajectory = self.trajectory(Q, Q, Q)
        with self.assertRaisesRegex(ValueError, "2 values, but the arm has 6"):
            InverseServoShaper([1.0, 2.0])(trajectory, self.servo)
        positions = JointTrajectoryTable(trajectory.times, trajectory.positions)
        with self.assertRaisesRegex(ValueError, "needs a trajectory with velocities"):
            InverseServoShaper()(positions, self.servo)

    def test_is_discovered(self):
        factory = load_performer_factory(
            kJointTrajectoryTracker, "shaped_position_command"
        )
        tracker = factory(
            self.plant, friction=1.0, friction_speed=0.01, hold_time=0.002
        )
        self.assertEqual(tracker.shaper.friction_speed, 0.01)
        self.assertIsInstance(tracker, PositionCommandTracker)
        np.testing.assert_allclose(tracker.shaper.friction, 1.0)
        self.assertEqual(tracker.servo.hold_time, 0.002)
        with self.assertRaisesRegex(ValueError, "2 values, but the arm has 6"):
            factory(self.plant, friction=[1.0, 2.0])
        with self.assertRaisesRegex(TypeError, "to give shaper, use position_command"):
            factory(self.plant, shaper=InverseServoShaper())


if __name__ == "__main__":
    unittest.main()
