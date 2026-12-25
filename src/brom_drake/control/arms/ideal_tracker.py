"""
Description:
    A tracker that follows the desired joint trajectory perfectly. It is a performer
    of the JointTrajectoryTracker role, used to test planners without tracking error.
"""

import numpy as np
from pydrake.multibody.plant import MultibodyPlant
from pydrake.multibody.tree import ModelInstanceIndex, MultibodyForces
from pydrake.systems.framework import (
    BasicVector,
    Context,
    Diagram,
    EventStatus,
    LeafSystem,
)


class IdealTracker(LeafSystem):
    """
    *Description*

    Fills the JointTrajectoryTracker role without any tracking error: on every
    simulation step it sets the arm's joint positions and velocities in the simulated
    plant to the desired ones. Its "applied_arm_torque" output is the torque a perfect
    tracker would apply (inverse dynamics of the desired trajectory), so torque
    metrics still mean something.

    Like IdealJointPositionController, it writes into the simulated plant's context,
    which only exists once the diagram is built. Bind it before simulating::

        tracker.bind_plant_context(diagram, diagram_context)

    *Parameters*

    plant: MultibodyPlant
        The simulated plant (the one in the station, not a copy).
    arm_model: ModelInstanceIndex, optional
        The arm's model instance. If not given, every joint of the plant is the arm's.
    """

    def __init__(
        self,
        plant: MultibodyPlant,
        arm_model: ModelInstanceIndex = None,
    ):
        LeafSystem.__init__(self)
        self.plant = plant
        self.arm_model = arm_model
        self.plant_context: Context = None

        # The arm's joints, as indices into the plant's positions and velocities
        if arm_model is None:
            n = plant.num_positions()
            self.position_indices = np.arange(n)
            self.velocity_indices = np.arange(plant.num_velocities())
        else:
            n = plant.num_positions(arm_model)
            self.position_indices = plant.GetPositionsFromArray(
                arm_model, np.arange(plant.num_positions())
            ).astype(int)
            self.velocity_indices = plant.GetVelocitiesFromArray(
                arm_model, np.arange(plant.num_velocities())
            ).astype(int)
        self.n = n

        # A context of our own for computing inverse dynamics
        self.dynamics_context = plant.CreateDefaultContext()

        # Ports
        for name in ["arm_joint_position", "arm_joint_velocity"]:
            self.DeclareVectorInputPort(name, BasicVector(n))
        self.desired_ports = [
            self.DeclareVectorInputPort(name, BasicVector(n))
            for name in [
                "desired_joint_positions",
                "desired_joint_velocities",
                "desired_joint_accelerations",
            ]
        ]
        self.DeclareVectorOutputPort(
            "applied_arm_torque", BasicVector(n), self.calc_applied_arm_torque
        )

        self.DeclarePerStepPublishEvent(self._apply_desired_state)

    def bind_plant_context(self, diagram: Diagram, diagram_context: Context):
        """
        *Description*

        Finds the simulated plant's context in the built diagram's context.
        """
        self.plant_context = diagram.GetSubsystemContext(self.plant, diagram_context)

    def _apply_desired_state(self, context: Context) -> EventStatus:
        # Nothing is commanding the arm yet: leave the plant alone.
        if not self.desired_ports[0].HasValue(context):
            return EventStatus.DidNothing()

        if self.plant_context is None:
            raise RuntimeError(
                "IdealTracker.plant_context is not set. Call "
                "tracker.bind_plant_context(diagram, diagram_context) before simulating."
            )

        # Only the arm's entries change
        q = self.plant.GetPositions(self.plant_context).copy()
        v = self.plant.GetVelocities(self.plant_context).copy()
        q[self.position_indices] = self.desired_ports[0].Eval(context)
        v[self.velocity_indices] = self.desired_ports[1].Eval(context)
        self.plant.SetPositions(self.plant_context, q)
        self.plant.SetVelocities(self.plant_context, v)
        return EventStatus.Succeeded()

    def calc_applied_arm_torque(self, context: Context, output: BasicVector):
        # Inverse dynamics at the desired state, with the rest of the plant at rest
        q = np.zeros(self.plant.num_positions())
        if self.plant_context is not None:
            q = self.plant.GetPositions(self.plant_context).copy()
        v = np.zeros(self.plant.num_velocities())
        a = np.zeros(self.plant.num_velocities())
        q[self.position_indices] = self.desired_ports[0].Eval(context)
        v[self.velocity_indices] = self.desired_ports[1].Eval(context)
        a[self.velocity_indices] = self.desired_ports[2].Eval(context)

        self.plant.SetPositions(self.dynamics_context, q)
        self.plant.SetVelocities(self.dynamics_context, v)
        # Gravity (and other force elements) are not in CalcInverseDynamics by default
        forces = MultibodyForces(self.plant)
        self.plant.CalcForceElementsContribution(self.dynamics_context, forces)
        tau = self.plant.CalcInverseDynamics(self.dynamics_context, a, forces)
        output.SetFromVector(tau[self.velocity_indices])
