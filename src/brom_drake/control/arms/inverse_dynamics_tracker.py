"""
Description:
    The default performer of the ``kJointTrajectoryTracker`` role: the same inverse
    dynamics controller that the classical stations use when they control the arm
    themselves.
"""

from typing import Optional, Union

import numpy as np
from pydrake.multibody.plant import MultibodyPlant
from pydrake.multibody.tree import ModelInstanceIndex
from pydrake.systems.controllers import InverseDynamicsController
from pydrake.systems.framework import Diagram, DiagramBuilder
from pydrake.systems.primitives import ConstantVectorSource, Multiplexer, PassThrough

Gain = Union[float, np.ndarray]

#: The gains of the classical stations' built-in arm controller
DEFAULT_KP = 1.0e3


class InverseDynamicsTracker(Diagram):
    """
    *Description*

    Tracks a desired joint trajectory with Drake's ``InverseDynamicsController``.
    With the default arguments, it is the baseline that other trackers are compared
    with. It can fill the ``kJointTrajectoryTracker`` role. ::

                                       ----------------------------
        arm_joint_position ----------> |                          |
        arm_joint_velocity ----------> |                          |
        desired_joint_positions -----> |  InverseDynamicsTracker  | ----> applied_arm_torque
        desired_joint_velocities ----> |                          |
        desired_joint_accelerations -> |                          |
                                       ----------------------------

    The torque is ::

        u = M(q) (a_d + kp (q_d - q) + kd (v_d - v) + ki ∫(q_d - q)) + C(q, v) v + g(q)

    computed with the model in ``plant``.

    *Parameters*

    plant: MultibodyPlant
        A finalized plant with the controller's model of the arm, whose only joints
        are the arm's (e.g., a classical station's ``controller_plant``).

    arm_model: ModelInstanceIndex, optional
        The arm in ``plant``. If given, it is checked to hold every joint of ``plant``.

    kp: float or np.ndarray, optional
        The position gain, for every joint or one per joint. Default is 1e3, as in
        the classical stations.

    kd: float or np.ndarray, optional
        The velocity gain. Default is 2 * sqrt(kp).

    ki: float or np.ndarray, optional
        The integral gain. Default is 0.

    use_desired_velocity: bool, optional
        Whether to track ``desired_joint_velocities`` (default) or a desired
        velocity of zero, as the classical stations' built-in controller does.

    use_desired_acceleration: bool, optional
        Whether to add ``desired_joint_accelerations`` as a feedforward term
        (default), or no feedforward, as the classical stations' built-in
        controller does.

    *Usage*

    .. code-block:: python

        from brom_drake.all import InverseDynamicsTracker, kJointTrajectoryTracker

        station = KinovaGen3Station(use_built_in_arm_controller=False)
        ...
        tracker = InverseDynamicsTracker(station.controller_plant, station.controller_arm)
        kJointTrajectoryTracker.connect_performer_ports_to(builder, tracker)
    """

    def __init__(
        self,
        plant: MultibodyPlant,
        arm_model: Optional[ModelInstanceIndex] = None,
        kp: Gain = DEFAULT_KP,
        kd: Optional[Gain] = None,
        ki: Gain = 0.0,
        use_desired_velocity: bool = True,
        use_desired_acceleration: bool = True,
    ):
        Diagram.__init__(self)
        self.set_name("InverseDynamicsTracker")

        n = plant.num_positions()
        if plant.num_velocities() != n:
            raise ValueError(
                "InverseDynamicsTracker needs a plant whose joints all have as many "
                + f"positions as velocities; this plant has {n} positions and "
                + f"{plant.num_velocities()} velocities (does it have a floating body?)."
            )
        if arm_model is not None and plant.num_positions(arm_model) != n:
            raise ValueError(
                "InverseDynamicsTracker needs a plant whose only joints are the arm's; "
                + f"the arm has {plant.num_positions(arm_model)} of the plant's {n} positions."
            )

        self.kp = np.broadcast_to(np.asarray(kp, dtype=float), (n,)).copy()
        self.kd = (
            2.0 * np.sqrt(self.kp)
            if kd is None
            else np.broadcast_to(np.asarray(kd, dtype=float), (n,)).copy()
        )
        self.ki = np.broadcast_to(np.asarray(ki, dtype=float), (n,)).copy()
        self.use_desired_velocity = use_desired_velocity
        self.use_desired_acceleration = use_desired_acceleration

        builder = DiagramBuilder()
        controller = builder.AddNamedSystem(
            "controller",
            InverseDynamicsController(
                plant,
                kp=self.kp,
                ki=self.ki,
                kd=self.kd,
                has_reference_acceleration=use_desired_acceleration,
            ),
        )

        def add_input(name: str):
            # Every input of the role exists, even when its value is not used
            pass_through = builder.AddNamedSystem(name, PassThrough(n))
            builder.ExportInput(pass_through.get_input_port(), name)
            return pass_through.get_output_port()

        q = add_input("arm_joint_position")
        v = add_input("arm_joint_velocity")
        q_d = add_input("desired_joint_positions")
        v_d = add_input("desired_joint_velocities")
        a_d = add_input("desired_joint_accelerations")

        state = builder.AddNamedSystem("estimated_state", Multiplexer([n, n]))
        builder.Connect(q, state.get_input_port(0))
        builder.Connect(v, state.get_input_port(1))
        builder.Connect(
            state.get_output_port(), controller.get_input_port_estimated_state()
        )

        desired_state = builder.AddNamedSystem("desired_state", Multiplexer([n, n]))
        builder.Connect(q_d, desired_state.get_input_port(0))
        if use_desired_velocity:
            builder.Connect(v_d, desired_state.get_input_port(1))
        else:
            zero = builder.AddNamedSystem(
                "zero_velocity", ConstantVectorSource(np.zeros(n))
            )
            builder.Connect(zero.get_output_port(), desired_state.get_input_port(1))
        builder.Connect(
            desired_state.get_output_port(), controller.get_input_port_desired_state()
        )

        if use_desired_acceleration:
            builder.Connect(a_d, controller.get_input_port_desired_acceleration())

        builder.ExportOutput(controller.get_output_port_control(), "applied_arm_torque")
        builder.BuildInto(self)


def create_performer(
    plant: MultibodyPlant,
    arm_model: Optional[ModelInstanceIndex] = None,
    **config,
) -> InverseDynamicsTracker:
    """
    *Description*

    The factory that brom_drake's performer discovery finds as ``inverse_dynamics``
    for ``kJointTrajectoryTracker``. ``config`` is passed to ``InverseDynamicsTracker``.
    """
    return InverseDynamicsTracker(plant, arm_model, **config)


create_performer.fills_role = "JointTrajectoryTracker"
