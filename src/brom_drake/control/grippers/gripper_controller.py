"""
gripper_controller.py
Description:

        This file defines the GripperController class.
"""

# External Imports
import importlib.resources as impresources

from pydrake.common.value import AbstractValue
from pydrake.multibody.parsing import Parser
from pydrake.multibody.plant import MultibodyPlant
from pydrake.multibody.tree import JacobianWrtVariable
from pydrake.systems.framework import BasicVector, LeafSystem, Context

import os

import numpy as np

# Internal Imports
from .gripper_target import GripperTarget
from brom_drake.robots.gripper_type import GripperType

from brom_drake import robots

# Constants
package_dir = os.path.dirname(os.path.abspath(__file__))

#: How far each Dex1-1 finger's inner face is from the gripper's centre line
#: when its joint is at 0 (meters). A finger's distance from the centre line is
#: this plus its joint's position.
DEX1_FINGER_FACE_OFFSET = 0.02294

#: The Dex1-1 finger joints' limits (meters): -0.02 closes the fingers to about
#: 6 mm apart, 0.0245 opens them to about 95 mm apart.
DEX1_FINGER_JOINT_LIMITS = (-0.02, 0.0245)


class GripperController(LeafSystem):
    """
    *Description*

    A simple gripper controller with two modes: position and velocity.
    Both modes are essentially simple PD controllers.

    *Diagram*

    The GripperController LeafSystem can be represented with the following block diagram. ::

                                -------------------------
                                |                       |
                                |                       |
        gripper_target -------> |   GripperController   | ---> applied_gripper_torques
        gripper_target_type --> |                       |
                                |                       | ---> measured_gripper_position
                                |                       | ---> measured_gripper_velocity
        gripper_state --------> |                       |
                                |                       |
                                |                       |
                                -------------------------

    *Parameters*

    gripper_type: GripperType
        The type of gripper being controlled.

    Kp: np.ndarray, optional
        The proportional gain matrix for the PD controller.
        By default, this is set based on the gripper type.

    Kd: np.ndarray, optional
        The derivative gain matrix for the PD controller.
        By default, this is set based on the gripper type.
    """

    def __init__(
        self, gripper_type: GripperType, Kp: np.ndarray = None, Kd: np.ndarray = None
    ):
        """
        *Description*

        Constructor for the GripperController class.
        :param gripper_type: The type can be "Robotiq_2f_85" or "Unitree_Dex1_1"
        """
        LeafSystem.__init__(self)
        self.type = gripper_type
        self.context = None

        # State input port size depends on what type of gripper we're using
        if self.type == GripperType.Robotiq_2f_85:
            state_size = 12

            # We'll create a simple model of the gripper which is welded to the floor.
            # This will allow us to compute the distance between fingers.
            self.plant = MultibodyPlant(time_step=1.0)  # time step doesn't matter
            gripper_urdf = str(
                impresources.files(robots)
                / "models/robotiq/2f_85_gripper/urdf/robotiq_2f_85.urdf"
            )
            self.gripper = Parser(plant=self.plant).AddModels(gripper_urdf)[0]
            self.plant.WeldFrames(
                self.plant.world_frame(),
                self.plant.GetFrameByName("robotiq_arg2f_base_link"),
            )
            # Finalize the plant used for the gripper
            self.plant.Finalize()
            self.context = self.plant.CreateDefaultContext()
            num_actuators = self.plant.num_actuators()

        elif self.type == GripperType.Unitree_Dex1_1:
            # Two prismatic fingers, one actuator each: the state is their
            # positions and velocities, which give the finger positions directly
            state_size = 4
            self.plant = None
            num_actuators = 2

        else:
            raise RuntimeError("Invalid gripper type: %s" % self.type)

        # Declare input ports
        self.target_port = self.DeclareVectorInputPort("gripper_target", BasicVector(1))
        self.target_type_port = self.DeclareAbstractInputPort(
            "gripper_target_type",
            AbstractValue.Make(GripperTarget.kPosition),
        )
        self.state_port = self.DeclareVectorInputPort(
            "gripper_state",
            BasicVector(state_size),
        )

        # Declare output ports
        self.DeclareVectorOutputPort(
            "applied_gripper_torque",
            BasicVector(num_actuators),
            self.CalcGripperTorque,
        )
        self.DeclareVectorOutputPort(
            "measured_gripper_position",
            BasicVector(1),
            self.CalcGripperPosition,
            {self.time_ticket()},  # indicate that this doesn't depend on any inputs,
        )  # but should still be updated each timestep
        self.DeclareVectorOutputPort(
            "measured_gripper_velocity",
            BasicVector(1),
            self.CalcGripperVelocity,
            {self.time_ticket()},  # indicate that this doesn't depend on any inputs,
        )  # but should still be updated each timestep

        # Create the gain values
        self.Kp, self.Kd = None, None
        self.initialize_gains(Kp, Kd)

    def CalcGripperPosition(self, context: Context, output: BasicVector):
        """
        *Description*

        Calculate the gripper position from the state input port.

        *Parameters*

        context: pydrake.systems.framework.Context
            The current context of the system.

        output: pydrake.systems.framework.BasicVector
            The output vector to store the gripper position.
        """
        state = self.state_port.Eval(context)

        width = self.gripper_width

        # Send a single number to match the hardware
        both_finger_positions = self.ComputePosition(state)
        net_position = 1 / width * np.mean(both_finger_positions)

        output.SetFromVector([net_position])

    def CalcGripperVelocity(self, context, output):
        """
        *Description*

        Calculate the gripper velocity from the state input port.

        *Parameters*

        context: pydrake.systems.framework.Context
            The current context of the system.

        output: pydrake.systems.framework.BasicVector
            The output vector to store the gripper velocity.
        """
        state = self.state_port.Eval(context)

        width = self.gripper_width

        # Send a single number to match the hardware
        both_finger_velocity = self.ComputeVelocity(state)
        net_velocity = 1 / width * np.mean(both_finger_velocity)

        output.SetFromVector([net_velocity])

    def ComputePosition(self, state: np.ndarray) -> np.ndarray:
        """
        *Description*

        Compute the gripper position from state data.
        This is especially useful for the 2F-85 gripper, since the
        state does not map neatly to the finger positions.

        *Parameters*

        state: np.ndarray
            The state vector of the gripper.

        *Returns*

        finger_position: np.ndarray of shape (2,)
            The positions of the gripper fingers.
        """
        # Setup
        finger_position = None

        # Get the finger positions
        if self.type == GripperType.Robotiq_2f_85:
            # For the more complex 2F-85 gripper, we need to do some kinematics
            # calculations to figure out the gripper position
            self.plant.SetPositionsAndVelocities(self.context, state)

            right_finger = self.plant.GetFrameByName("right_inner_finger_pad")
            left_finger = self.plant.GetFrameByName("left_inner_finger_pad")
            base = self.plant.GetFrameByName("robotiq_arg2f_base_link")

            X_lf = self.plant.CalcRelativeTransform(self.context, left_finger, base)
            X_rf = self.plant.CalcRelativeTransform(self.context, right_finger, base)

            lf_pos = -X_lf.translation()[1]
            rf_pos = -X_rf.translation()[1]

            finger_position = np.array([lf_pos, rf_pos])

        elif self.type == GripperType.Unitree_Dex1_1:
            # Each finger's inner face, measured from the centre line
            finger_position = DEX1_FINGER_FACE_OFFSET + np.asarray(state[:2])

        else:
            raise NotImplementedError(
                "Gripper type %s does not have ComputePosition() implemented"
                % self.type
            )

        return finger_position

    def ComputeVelocity(self, state: np.ndarray) -> np.ndarray:
        """
        **Description**

        Compute the gripper velocity from state data.
        This is especially useful for the 2F-85 gripper, since the
        state does not map neatly to the finger positions.

        **Parameters**

        state: np.ndarray
            The state vector of the gripper.

        **Returns**

        finger_velocity: np.ndarray of shape (2,)
            The velocities of the gripper fingers.
        """
        if self.type == GripperType.Robotiq_2f_85:
            # For the more complex 2F-85 gripper, we need to do some kinematics
            self.plant.SetPositionsAndVelocities(self.context, state)
            v = state[-self.plant.num_velocities() :]

            right_finger = self.plant.GetFrameByName("right_inner_finger_pad")
            left_finger = self.plant.GetFrameByName("left_inner_finger_pad")
            base = self.plant.GetFrameByName("robotiq_arg2f_base_link")

            J_lf = self.plant.CalcJacobianTranslationalVelocity(
                self.context,
                JacobianWrtVariable.kV,
                left_finger,
                np.zeros(3),
                base,
                base,
            )
            J_rf = self.plant.CalcJacobianTranslationalVelocity(
                self.context,
                JacobianWrtVariable.kV,
                right_finger,
                np.zeros(3),
                base,
                base,
            )

            lf_vel = -(J_lf @ v)[1]
            rf_vel = (J_rf @ v)[1]

            finger_velocity = np.array([lf_vel, rf_vel])

        elif self.type == GripperType.Unitree_Dex1_1:
            finger_velocity = np.asarray(state[2:4], dtype=float)

        else:
            raise NotImplementedError(
                "Gripper type %s does not have ComputeVelocity() implemented"
                % self.type
            )

        return finger_velocity

    def CalcGripperPosition(self, context: Context, output: BasicVector):
        """
        *Description*

        Callback function for the `measured_gripper_position` output port.
        This method computes the gripper position based on the current state input.

        *Parameters*

        context: pydrake.systems.framework.Context
            The current context of the system.

        output: pydrake.systems.framework.BasicVector
            The output vector to store the gripper position.
        """
        state = self.state_port.Eval(context)

        width = self.gripper_width

        # Send a single number to match the hardware
        both_finger_positions = self.ComputePosition(state)
        net_position = 1 / width * np.mean(both_finger_positions)

        output.SetFromVector([net_position])

    def CalcGripperVelocity(self, context, output):
        state = self.state_port.Eval(context)

        width = self.gripper_width

        # Send a single number to match the hardware
        both_finger_velocity = self.ComputeVelocity(state)
        net_velocity = 1 / width * np.mean(both_finger_velocity)

        output.SetFromVector([net_velocity])

    def CalcGripperTorque(self, context, output):
        # Setup
        state = self.state_port.Eval(context)
        target = self.target_port.Eval(context)
        target_type = self.target_type_port.Eval(context)

        width = self.gripper_width

        # Get PD Gains
        Kp, Kd = self.Kp, self.Kd

        # Collect State of gripper
        finger_position = self.ComputePosition(state)
        finger_velocity = self.ComputeVelocity(state)

        # Set target positions and velocities based on the current control mode
        if target_type == GripperTarget.kPosition:
            target = width - width * target * np.ones(2)
            target_finger_position = target
            target_finger_velocity = np.zeros(2)
        elif target_type == GripperTarget.kVelocity:
            target_finger_position = finger_position
            target_finger_velocity = -width * target
        else:
            raise RuntimeError("Invalid gripper target type: %s" % target_type)

        # Determine applied torques with PD controller
        position_err = target_finger_position - finger_position
        velocity_err = target_finger_velocity - finger_velocity
        if self.type == GripperType.Unitree_Dex1_1:
            # Pushing a Dex1-1 finger's joint forward moves the finger outward
            tau = Kp @ (position_err) + Kd @ (velocity_err)
        else:
            tau = -Kp @ (position_err) - Kd @ (velocity_err)

        output.SetFromVector(tau)

    def find_joint_positions_for_position_target(self, target: float) -> np.ndarray:
        """
        *Description*

        Finds the joint positions of the gripper at which a position target
        (given in the units of the "gripper_target" port) is satisfied.
        Targets that the gripper cannot reach are clamped to its joint limits.

        *Parameters*

        target: float
            The position target (0.0 asks for the fingers to be a full gripper width apart).

        *Returns*

        joint_positions: np.ndarray
            The positions of all of the gripper's joints: six for the Robotiq
            2F-85 (respecting the mimic relationships in its URDF), two for the
            Dex1-1.
        """
        if self.type == GripperType.Unitree_Dex1_1:
            q = self.gripper_width * (1.0 - target) - DEX1_FINGER_FACE_OFFSET
            return np.full(2, np.clip(q, *DEX1_FINGER_JOINT_LIMITS))

        # Setup
        mimic_multipliers = np.array([1.0, -1.0, 1.0, 1.0, -1.0, 1.0])
        finger_joint = self.plant.GetJointByName("finger_joint")
        q_open = finger_joint.position_lower_limits()[0]
        q_closed = finger_joint.position_upper_limits()[0]

        def finger_position_at(q: float) -> float:
            state = np.hstack([q * mimic_multipliers, np.zeros(6)])
            return np.mean(self.ComputePosition(state))

        desired_finger_position = self.gripper_width * (1.0 - target)

        # Clamp unreachable targets
        if desired_finger_position >= finger_position_at(q_open):
            return q_open * mimic_multipliers
        if desired_finger_position <= finger_position_at(q_closed):
            return q_closed * mimic_multipliers

        # Bisect for the angle of the joint which all others mimic
        # (the fingers get closer together as the angle increases)
        for _ in range(50):
            q_middle = 0.5 * (q_open + q_closed)
            if finger_position_at(q_middle) > desired_finger_position:
                q_open = q_middle
            else:
                q_closed = q_middle

        return 0.5 * (q_open + q_closed) * mimic_multipliers

    def initialize_gains(self, Kp: np.ndarray, Kd: np.ndarray):
        """
        *Description*

        Initialize the gains for the gripper controller.

        *Parameters*

        Kp: np.ndarray
            The proportional gain

        Kd: np.ndarray
            The derivative gain
        """
        # Handle proportional gain
        if Kp is not None:
            self.Kp = Kp
        else:
            # Gain depends on gripper type
            if self.type == GripperType.Robotiq_2f_85:
                self.Kp = 10 * np.eye(2)
            elif self.type == GripperType.Unitree_Dex1_1:
                # (N/m) Closing on a 66 mm can from fully open asks for about 13 N
                # per finger, inside the fingers' 20 N limit
                self.Kp = 400 * np.eye(2)
            elif self.type == "hande":
                self.Kp = 100 * np.eye(2)
            else:
                raise NotImplementedError(
                    "Gripper type %s does not have Kp initialized" % self.type
                )

        # Handle derivative gain
        if Kd is not None:
            self.Kd = Kd
        else:
            # Gain depends on gripper type
            if self.type == GripperType.Robotiq_2f_85:
                self.Kd = 2 * np.sqrt(0.01 * self.Kp)
            elif self.type == GripperType.Unitree_Dex1_1:
                # Critically damped for a finger's 0.087 kg
                self.Kd = 2 * np.sqrt(0.087 * self.Kp)
            elif self.type == "hande":
                self.Kd = 2 * np.sqrt(self.Kp)
            else:
                raise NotImplementedError(
                    "Gripper type %s does not have Kd initialized" % self.type
                )

    @property
    def gripper_width(self) -> float:
        """
        *Description*

        Return the gripper width.

        *Returns*

        width: float
            The width of the gripper.
        """
        if self.type == GripperType.Robotiq_2f_85:
            return 0.06
        elif self.type == GripperType.Unitree_Dex1_1:
            # Each inner face's distance from the centre line when fully open
            return DEX1_FINGER_FACE_OFFSET + DEX1_FINGER_JOINT_LIMITS[1]
        elif self.type == "hande":
            return 0.03
        else:
            raise NotImplementedError(
                "Gripper type %s does not have gripper_width implemented" % self.type
            )
