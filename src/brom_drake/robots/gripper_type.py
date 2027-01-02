from enum import Enum


class GripperType(Enum):
    """
    Description
    -----------

    An enum class that defines the type of gripper being used.
    """

    NoGripper = 0
    Robotiq_2f_85 = 1

    #: Unitree's Dex1-1 two-finger gripper, as on the Unitree G1's right wrist
    #: (see ``UnitreeG1RightArmStation``). Its two fingers slide on prismatic joints.
    Unitree_Dex1_1 = 2
