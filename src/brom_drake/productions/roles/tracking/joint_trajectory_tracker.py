"""
Description:
    This file defines the joint trajectory tracking role that can be used in Brom Productions.
"""

from brom_drake.productions.roles.role import Role
from brom_drake.productions.roles.role_port_assignment import (
    PairingType,
    RolePortAssignment,
)

# The low-level tracking controller of a (planner -> tracker -> robot) hierarchy.
# Performers can come from anywhere, including other packages: any LeafSystem (or
# Diagram) with the following ports can fill this role.
#
# Performer ports (n is the number of joints in the arm):
# - "arm_joint_position" (input): The measured joint positions, q (size n).
# - "arm_joint_velocity" (input): The measured joint velocities (size n).
# - "desired_joint_positions" (input): The desired joint positions, q_d(t) (size n).
# - "desired_joint_velocities" (input): The time derivative of q_d(t) (size n).
# - "desired_joint_accelerations" (input): The second time derivative of q_d(t) (size n).
# - "applied_arm_torque" (output): The torque for each of the arm's actuators (size n).
#
# The diagram must contain the external targets: output ports named
# "measured_arm_position", "measured_arm_velocity" and "desired_joint_...", and an input
# port named "applied_arm_torque". To get these names from a MultibodyPlant, wrap it in a
# Diagram that exports its ports. Each "desired_joint_..." target can instead be a
# single-output system with that name (e.g., a named TrajectorySource).
kJointTrajectoryTracker = Role(
    name="JointTrajectoryTracker",
    description="Computes the arm torques that track a desired joint trajectory.",
    port_assignments=[
        RolePortAssignment(
            external_target_name="measured_arm_position",
            performer_port_name="arm_joint_position",
            pairing_type=PairingType.kInput,
        ),
        RolePortAssignment(
            external_target_name="measured_arm_velocity",
            performer_port_name="arm_joint_velocity",
            pairing_type=PairingType.kInput,
        ),
        RolePortAssignment(
            external_target_name="desired_joint_positions",
            performer_port_name="desired_joint_positions",
            pairing_type=PairingType.kInput,
        ),
        RolePortAssignment(
            external_target_name="desired_joint_velocities",
            performer_port_name="desired_joint_velocities",
            pairing_type=PairingType.kInput,
        ),
        RolePortAssignment(
            external_target_name="desired_joint_accelerations",
            performer_port_name="desired_joint_accelerations",
            pairing_type=PairingType.kInput,
        ),
        RolePortAssignment(
            external_target_name="applied_arm_torque",
            performer_port_name="applied_arm_torque",
            pairing_type=PairingType.kOutput,
        ),
    ],
)
