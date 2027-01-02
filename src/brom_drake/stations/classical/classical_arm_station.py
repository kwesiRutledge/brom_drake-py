import numpy as np
from pydrake.all import (
    AddMultibodyPlantSceneGraph,
    ConstantVectorSource,
    Frame,
    InverseDynamicsController,
    ModelInstanceIndex,
    MultibodyPlant,
    Multiplexer,
    OutputPort,
    PassThrough,
    Parser,
    RigidTransform,
)
from pydrake.geometry import (
    Meshcat,
    MeshcatVisualizer,
    MeshcatVisualizerParams,
    Rgba,
    Role,
    SceneGraph,
)
from pydrake.math import RollPitchYaw, RigidTransform, RotationMatrix
from pydrake.multibody.tree import FixedOffsetFrame
from pydrake.systems.framework import Diagram, DiagramBuilder
from pydrake.systems.primitives import Demultiplexer
from importlib import resources as impresources
from pathlib import Path
from typing import Dict, Optional, Sequence, Tuple, Union

# Local imports
from brom_drake.directories import get_brom_dir
from brom_drake.robots.gripper_type import GripperType
from brom_drake.control.grippers.gripper_controller import GripperController
from brom_drake.file_manipulation.urdf import DrakeReadyURDFConverter
from brom_drake.systems.end_effector_wrench_calculator import (
    EndEffectorWrenchCalculator,
)
from brom_drake.utils.meshcat import validate_meshcat_port_number

from brom_drake import robots


def _file_stamp(path: Path) -> Optional[Tuple[int, int]]:
    """The (size, modification time in ns) of a non-empty file, or None."""
    try:
        stat = path.stat()
    except OSError:
        return None
    if stat.st_size == 0:
        return None
    return (stat.st_size, stat.st_mtime_ns)


def set_reflected_inertia(
    plant: MultibodyPlant,
    arm: ModelInstanceIndex,
    reflected_inertia: Union[float, Sequence[float]],
) -> np.ndarray:
    """
    *Description*

    Sets the reflected inertia of each of the arm's actuators, as rotor inertia with
    a gear ratio of 1.

    *Parameters*

    plant: MultibodyPlant
        The plant, before it is finalized.

    arm: ModelInstanceIndex
        The arm in ``plant``.

    reflected_inertia: float or list of floats
        The reflected inertias (kg m^2): one value for every joint, or one per
        joint, in the order that the arm's URDF lists them (the order of the
        station's joint ports too, for every bundled arm).

    *Returns*

    values: np.ndarray
        The reflected inertia of each joint.

    *Raises*

    ValueError
        If a value is negative or not finite, there are too few or too many, or the
        arm has no actuators.
    """
    # Before the plant is finalized, Drake 1.59 and older return no actuators from
    # GetJointActuatorIndices(arm), and no Drake knows the joints' velocity_start().
    actuators = [
        plant.get_joint_actuator(index) for index in plant.GetJointActuatorIndices()
    ]
    actuators = [a for a in actuators if a.model_instance() == arm]
    actuators.sort(key=lambda actuator: int(actuator.joint().index()))

    if not actuators:
        raise ValueError(
            f'The model "{plant.GetModelInstanceName(arm)}" has no actuators to give '
            "a reflected inertia to."
        )

    values = np.asarray(reflected_inertia, dtype=float).reshape(-1)
    if values.size not in (1, len(actuators)) or not np.all(
        np.isfinite(values) & (values >= 0)
    ):
        raise ValueError(
            f"reflected_inertia must be one non-negative value or {len(actuators)} "
            f"(one per joint); received {reflected_inertia}."
        )
    values = np.broadcast_to(values, (len(actuators),)).copy()

    for actuator, inertia in zip(actuators, values):
        actuator.set_default_gear_ratio(1.0)
        actuator.set_default_rotor_inertia(float(inertia))
    return values


class ClassicalArmStation(Diagram):
    """
    *Description*

    The base class of the classical stations: a template system diagram for
    controlling an arm (with an optional gripper) in a simulated environment.
    Use one of its subclasses (e.g., ``UR10eStation`` or ``KinovaGen3Station``);
    constructing ``ClassicalArmStation`` itself raises ``TypeError``.

    *Diagram*

    The diagram's inputs and outputs can be represented as: ::

                                            -----------------
                                            |               |
        gripper_target -------------------->|               |
        (Vector, np.array)                  |   Classical   |
                                            |   Arm         |
        gripper_target_type --------------->|   Station     |
        (Abstract, GripperTarget Enum)      |               |
                                            |               |
        desired_joint_positions ----------->|               |
        (Vector, np.array)                  |               |
                                            |               |
                                            -----------------

    The arm is driven by an ``InverseDynamicsController`` that uses a separate
    model of the robot (``controller_plant``). By default, that model includes a
    static copy of the gripper welded to the arm (``controller_gripper``), so the
    controller compensates for the gripper's weight and ``measured_ee_wrench`` does
    not include it. Pass ``model_gripper_in_controller=False`` to model the arm alone.

    Pass ``use_built_in_arm_controller=False`` to control the arm yourself (e.g.,
    with a performer of ``kJointTrajectoryTracker``). The station then replaces
    ``desired_joint_positions`` with an ``applied_arm_torque`` input, and adds
    ``measured_arm_position`` and ``measured_arm_velocity`` outputs: ::

                                            -----------------
        applied_arm_torque ---------------->|   Classical   |----> measured_arm_position
        (Vector, np.array)                  |   Arm         |----> measured_arm_velocity
                                            |   Station     |
                                            -----------------

    The arm's base (``base_frame_name``, ``base_link`` by default) is welded to
    the world at ``X_WorldBase``
    (the world origin by default), in both the simulated plant and the
    controller plant. The gripper (if any) is welded to the arm's tool flange.

    *Subclassing*

    A subclass supplies only what differs between arms:

    - ``station_name``: the name of the station diagram.
    - ``arm_port_prefix``: the prefix of the arm-related output ports
      (e.g., ``ur10e`` gives ``ur10e_arm_position_measured``).
    - ``flange_frame_name``: the name of the arm's tool flange frame in its model.
    - ``arm_urdf_path()``: the path to the arm's URDF file.

    It can also change:

    - ``base_frame_name``: the frame welded to the world (``base_link`` by default).
    - ``add_gripper()``: how the gripper is added (by default, the Robotiq 2F-85
      when ``gripper_type`` asks for it).

    An arm whose URDF has no motor inertia can also pass a ``reflected_inertia``, as
    ``KinovaGen3Station`` and ``UF850Station`` do (``UR10eStation`` and
    ``TrossenWidowXAIStation`` do not yet).
    """

    #: Name given to the station diagram (and used as a prefix for its subsystems)
    station_name: str = "ClassicalArm_Station"

    #: Prefix for the arm-related output ports (e.g., ``ur10e_arm_position_measured``)
    arm_port_prefix: str = ""

    #: Name of the arm's tool flange frame (the gripper is welded to it)
    flange_frame_name: str = ""

    #: Name of the frame in the arm's model that is welded to the world at
    #: ``X_WorldBase``
    base_frame_name: str = "base_link"

    #: The models (arms, and grippers such as the G1's Dex1-1) already converted
    #: to Drake-ready URDFs in this process, shared by every classical station.
    #: Maps (original URDF, brom directory) to the converted file and its
    #: (size, modification time) when it was written.
    _converted_arm_urdfs: Dict[Tuple[str, str], Tuple[Path, Tuple[int, int]]] = {}

    def __init__(
        self,
        time_step: float = 0.002,
        meshcat_port_number: int = 7001,
        gripper_type: GripperType = GripperType.Robotiq_2f_85,
        model_gripper_in_controller: bool = True,
        X_WorldBase: Optional[RigidTransform] = None,
        use_built_in_arm_controller: bool = True,
        reflected_inertia: Optional[Union[float, Sequence[float]]] = None,
        show_collision_geometry: bool = False,
    ):
        """
        *Description*

        Builds the station's plants, arm and gripper. Call ``Finalize()``
        (after adding any other models to ``plant``) to build the diagram.

        *Parameters*

        time_step: float, optional
            The time step of the station's plants, by default 0.002.

        meshcat_port_number: int, optional
            The port number for meshcat visualization, by default 7001.
            Use None to disable meshcat. Negative values raise ValueError.

        gripper_type: GripperType, optional
            The type of gripper to use, by default GripperType.Robotiq_2f_85.

        model_gripper_in_controller: bool, optional
            Whether the arm controller's model of the robot includes the gripper
            (as a rigid load on the arm's flange), by default True.
            When False, the controller does not compensate for the gripper's weight,
            and the measured end effector wrench includes it.

        X_WorldBase: RigidTransform, optional
            The pose of the arm's base (``base_frame_name``, ``base_link`` by
            default) in the world frame, e.g., the top of a pedestal. By default
            (None), the identity: the base sits at the world origin.

        use_built_in_arm_controller: bool, optional
            Whether the station controls the arm itself, by default True.
            When False, the station has no arm controller: it takes the arm's
            torques on an ``applied_arm_torque`` input and outputs
            ``measured_arm_position`` and ``measured_arm_velocity``, so a
            performer of ``kJointTrajectoryTracker`` can control the arm. It then
            has no ``desired_joint_positions`` input.

        reflected_inertia: float or list of floats, optional
            The reflected inertia of each joint's motor and gearbox (kg m^2), one
            value for every joint or one per joint (in the order that the URDF
            lists them), set on the arm's actuators in both the simulated plant and
            the controller plant. By default (None), the motors have none.
            (A ``<drake:rotor_inertia>`` in the arm's URDF does not help:
            ``DrakeReadyURDFConverter`` does not keep ``drake:`` elements readable.)
            ``station.reflected_inertia`` holds one value per joint, or None if None
            was passed.

            .. versionadded:: 1.3.6

        show_collision_geometry: bool, optional
            Whether Meshcat also draws the collision geometry of everything in the
            scene, by default False. It is drawn in translucent red, in a layer of
            its own (``drake/proximity`` in Meshcat's controls). The usual visual
            geometry stays in ``drake/visualizer``; hide that layer to see
            collision geometry inside it. Has no effect when
            ``meshcat_port_number`` is None.
        """
        if type(self) is ClassicalArmStation:
            raise TypeError(
                "ClassicalArmStation is a base class; construct one of its "
                "subclasses (e.g., UR10eStation or KinovaGen3Station)."
            )

        # Input Processing
        self.meshcat_port_number = validate_meshcat_port_number(meshcat_port_number)
        self.time_step = time_step
        self.model_gripper_in_controller = model_gripper_in_controller
        self.use_built_in_arm_controller = use_built_in_arm_controller
        self.reflected_inertia = reflected_inertia
        self.show_collision_geometry = show_collision_geometry
        self.controller = None
        self.X_WorldBase = (
            RigidTransform() if X_WorldBase is None else RigidTransform(X_WorldBase)
        )

        # The gripper in the controller plant (if any) is created with the gripper
        self.controller_gripper = None

        # Initialize the Diagram
        Diagram.__init__(self)
        self.set_name(self.station_name)

        # Create a diagram builder
        self.builder = DiagramBuilder()

        # Create the plant and scene graph
        self.plant, self.scene_graph = None, None
        self.controller_plant = None
        self.create_plants_and_scene_graph(time_step)

        # Body ID's and Poses for Anything else in the scene
        self.object_ids = []
        self.object_poses = []

        self.AddArm()

        # Which sort of gripper we're using (if any)
        self.gripper_type = gripper_type
        self.gripper_controller = None
        self.add_gripper()

    def add_gripper(self):
        """
        *Description*

        Adds the gripper that ``gripper_type`` names, and its controller, after
        the arm. By default, the Robotiq 2F-85 (or nothing for ``NoGripper``).
        Subclasses with another gripper override this.

        *Raises*

        ValueError
            If the station cannot carry a gripper of ``gripper_type``.
        """
        if self.gripper_type == GripperType.NoGripper:
            return
        if self.gripper_type != GripperType.Robotiq_2f_85:
            raise ValueError(
                f"{type(self).__name__} cannot carry a {self.gripper_type.name} "
                "gripper."
            )
        self.Add2f85Gripper()
        self.add_gripper_controller()

    def arm_urdf_path(self) -> str:
        """
        *Description*

        The path to the arm's URDF file. Each subclass must override this.
        """
        raise NotImplementedError(
            f"{type(self).__name__} must override arm_urdf_path()."
        )

    def add_arm_to_plant_with_ee_frame(
        self,
        arm_urdf_path: str,
        plant: MultibodyPlant,
        new_frame_name: str = "end_effector",
        X_ee: RigidTransform = RigidTransform(),
        X_WorldBase: Optional[RigidTransform] = None,
    ) -> Tuple[ModelInstanceIndex, Frame]:
        """
        *Description*

        This function adds the "arm" object at the arm_urdf_path location to the plant,
        welds its base to the world, and adds a frame named ``new_frame_name``
        at ``X_ee`` in the arm's flange frame.

        *Parameters*

        arm_urdf_path : str
            The path to the URDF file for the arm.
        plant : MultibodyPlant
            The plant to which the arm will be added.
        new_frame_name : str, optional
            The name of the end effector frame to add, by default "end_effector".
        X_ee : RigidTransform, optional
            The pose of the end effector frame in the arm's flange frame.
        X_WorldBase : RigidTransform, optional
            The pose of the arm's base (``base_frame_name``) in the world frame.
            By default (None), the station's ``X_WorldBase``.

        *Returns*

        arm: ModelInstanceIndex
            The model instance index of the arm and the frame of the end effector.

        end_effector_frame: Frame
            The frame of the end effector.
        """
        # Setup
        if X_WorldBase is None:
            X_WorldBase = self.X_WorldBase

        # Add the arm to the provided plant
        arm = Parser(plant=plant).AddModels(arm_urdf_path)[0]

        # Give its motors their inertia
        if self.reflected_inertia is not None:
            self.reflected_inertia = set_reflected_inertia(
                plant, arm, self.reflected_inertia
            )

        # Fix the base of the arm to the world
        plant.WeldFrames(
            plant.world_frame(),
            plant.GetFrameByName(self.base_frame_name, arm),
            X_WorldBase,
        )

        # Add Frame for the end effector
        end_effector_frame = plant.AddFrame(
            FixedOffsetFrame(
                new_frame_name,
                plant.GetFrameByName(self.end_effector_frame_name, arm),
                X_ee,
                arm,
            )
        )

        return arm, end_effector_frame

    def add_gripper_controller(self):
        """
        *Description*

        This function adds a controller for the gripper to the station.
        It is optional and may not be necessary for all stations.
        """
        # Setup

        # Create gripper controller
        self.gripper_controller = self.builder.AddSystem(
            GripperController(self.gripper_type)
        )
        self.gripper_controller.set_name(f"{self.get_name()}_gripper_controller")

    def converted_arm_urdf_path(self) -> str:
        """
        *Description*

        The path to the Drake-ready version of the arm's URDF (see
        ``DrakeReadyURDFConverter``), converting the arm's URDF if needed.

        Converting takes most of the time it takes to build a station (about
        2 s for the UR10e), so each arm is converted once per process and
        brom directory. Later stations for the same arm reuse the file, as long
        as its size and modification time are unchanged (so a file that was
        deleted, or rewritten by another conversion, is converted again).

        *Returns*

        path: str
            The path to the converted URDF.
        """
        return self.converted_urdf_path(self.arm_urdf_path())

    @classmethod
    def converted_urdf_path(cls, urdf_path: str) -> str:
        """
        *Description*

        The path to the Drake-ready version of a URDF (see
        ``DrakeReadyURDFConverter``), converted once per process and brom
        directory, as ``converted_arm_urdf_path()`` explains. Stations use it for
        the arm and for any other model that needs converting (e.g., a gripper).

        *Parameters*

        urdf_path: str
            The URDF to convert.

        *Returns*

        path: str
            The path to the converted URDF.
        """
        key = (
            str(Path(urdf_path).resolve()),
            str(get_brom_dir().resolve()),
        )
        cached = ClassicalArmStation._converted_arm_urdfs.get(key)
        if cached is not None:
            path, stamp = cached
            if _file_stamp(path) == stamp:
                return str(path)

        path = Path(DrakeReadyURDFConverter(str(urdf_path)).convert_urdf()).resolve()
        ClassicalArmStation._converted_arm_urdfs[key] = (path, _file_stamp(path))
        return str(path)

    @classmethod
    def clear_converted_arm_urdf_cache(cls):
        """
        *Description*

        Forgets every converted model (arms and grippers), so the next station
        converts each URDF again (e.g., after editing a model's files).
        """
        ClassicalArmStation._converted_arm_urdfs.clear()

    def end_effector_pose_in_flange(self) -> RigidTransform:
        """
        *Description*

        The pose of the "end_effector" frame in the arm's flange frame. By default,
        13 cm along the flange's z-axis (between the Robotiq 2F-85's fingertips),
        with the same orientation. Subclasses whose flange or gripper differ
        override this; the "end_effector" frame's z-axis should point out of the
        tool.
        """
        return RigidTransform([0.0, 0.0, 0.13])

    def AddArm(self):
        """
        *Description*

        Add the arm (from ``arm_urdf_path()``) to the station's plant and to its
        controller plant, with its base welded at ``X_WorldBase`` in both.
        """
        # Setup
        arm_urdf = self.converted_arm_urdf_path()

        # The arm's tool flange (the gripper is welded to it)
        self.end_effector_frame_name = self.flange_frame_name

        # The "end_effector" frame sits roughly between the gripper's fingertips
        self.X_ee = self.end_effector_pose_in_flange()

        # Add the arm to the plant and to the controller plant
        self.arm, self.arm_ee_frame = self.add_arm_to_plant_with_ee_frame(
            arm_urdf,
            self.plant,
            X_ee=self.X_ee,
        )
        self.controller_arm, self.controller_arm_ee_frame = (
            self.add_arm_to_plant_with_ee_frame(
                arm_urdf,
                self.controller_plant,
                X_ee=self.X_ee,
            )
        )

    def Add2f85Gripper(self):
        """
        *Description*

        Add the Robotiq 2F-85 gripper to the system. The arm must be added first.
        """
        # Setup

        # Add a gripper with actuation to the full simulated plant
        gripper_urdf_path = str(
            impresources.files(robots)
            / "models/robotiq/2f_85_gripper/urdf/robotiq_2f_85.urdf"
        )
        self.gripper = Parser(plant=self.plant).AddModels(gripper_urdf_path)[0]

        # Pose of the gripper's base in the arm's end effector (flange) frame
        self.X_FlangeGripper = RigidTransform(
            RotationMatrix(RollPitchYaw([0.0, 0.0, np.pi / 2])),
        )
        self.plant.WeldFrames(
            self.plant.GetFrameByName(self.end_effector_frame_name, self.arm),
            self.plant.GetFrameByName("robotiq_arg2f_base_link", self.gripper),
            self.X_FlangeGripper,
        )

        if self.model_gripper_in_controller:
            self.add_static_gripper_to_controller_plant()

    def add_static_gripper_to_controller_plant(self):
        """
        *Description*

        Welds a static (joint-free) copy of the Robotiq 2F-85 gripper to the arm
        in the controller plant, at the same pose as the gripper in the simulated plant.

        This way, the arm controller's model includes the gripper's mass and inertia,
        so it compensates for the gripper's weight and the measured end effector wrench
        does not include it. The static gripper is modeled with its fingers open.
        """
        # Setup
        gripper_static_urdf = str(
            impresources.files(robots)
            / "models/robotiq/2f_85_gripper/urdf/robotiq_2f_85_static.urdf"
        )

        # Add the static gripper to the controller plant
        self.controller_gripper = Parser(plant=self.controller_plant).AddModels(
            gripper_static_urdf
        )[0]
        self.controller_plant.WeldFrames(
            self.controller_plant.GetFrameByName(
                self.end_effector_frame_name, self.controller_arm
            ),
            self.controller_plant.GetFrameByName(
                "robotiq_arg2f_base_link", self.controller_gripper
            ),
            self.X_FlangeGripper,
        )

    def ConnectToMeshcatVisualizer(self, port=None):
        self.meshcat = Meshcat(validate_meshcat_port_number(port))
        m = MeshcatVisualizer(self.meshcat)
        m.AddToBuilder(self.builder, self.scene_graph, self.meshcat)

        if self.show_collision_geometry:
            # Translucent, so shapes inside others (such as the contact spheres
            # in the G1's fingers) can be seen
            m.AddToBuilder(
                self.builder,
                self.scene_graph,
                self.meshcat,
                params=MeshcatVisualizerParams(
                    role=Role.kProximity,
                    prefix="proximity",
                    default_color=Rgba(0.9, 0.1, 0.1, 0.35),
                ),
            )

        print(
            "Open %s in a browser to view the meshcat visualizer."
            % self.meshcat.web_url()
        )

    def CreateArmControllerAndConnect(self) -> InverseDynamicsController:
        """
        Description
        -----------
        This function creates a Cartesian arm controller and connects it to the rest of the system.
        :return:
        """
        # Setup
        kp = 1.0e3 * np.ones((self.plant.num_actuated_dofs(self.arm),))
        kd = 2.0 * np.sqrt(kp)

        # Create InverseDynamicsController
        self.controller = self.builder.AddSystem(
            InverseDynamicsController(
                self.controller_plant,
                kp=kp,
                ki=0.0 * kp,
                kd=kd,
                has_reference_acceleration=False,
            )
        )

        # Torques from controller go to the "true" plant
        self.builder.Connect(
            self.controller.get_output_port_control(),
            self.plant.get_actuation_input_port(self.arm),
        )
        self.builder.Connect(
            self.controller.get_output_port_control(),
            self.controller_plant.get_actuation_input_port(self.controller_arm),
        )

        # Connect plant's state to controller
        self.builder.Connect(
            self.plant.get_state_output_port(self.arm),
            self.controller.get_input_port_estimated_state(),
        )

        return self.controller

    def CreateGripperControllerAndConnect(self):
        """
        *Description*

        Connects the gripper controller to:
        - The Gripper Actuators (done via the plant of the station)

        and exports some of the gripper controller's inputs and outputs
        (so that they become the inputs and outputs of the station).
        """
        # Setup
        gripper_controller = self.gripper_controller

        # Export the inputs of the gripper controller to the diagram
        self.builder.ExportInput(
            gripper_controller.GetInputPort("gripper_target"),
            "gripper_target",
        )
        self.builder.ExportInput(
            gripper_controller.GetInputPort("gripper_target_type"),
            "gripper_target_type",
        )

        # Connect gripper controller to the plant
        self.builder.Connect(
            self.plant.get_state_output_port(self.gripper),
            gripper_controller.GetInputPort("gripper_state"),
        )
        self.builder.Connect(
            gripper_controller.GetOutputPort("applied_gripper_torque"),
            self.plant.get_actuation_input_port(self.gripper),
        )

        # Send gripper position and velocity as an output
        # self.builder.ExportOutput(
        #     gripper_controller.GetOutputPort("measured_gripper_position"),
        #     "measured_gripper_position",
        # )
        # self.builder.ExportOutput(
        #     gripper_controller.GetOutputPort("measured_gripper_velocity"),
        #     "measured_gripper_velocity",
        # )

    def create_plants_and_scene_graph(self, time_step: float = 0.001):
        """
        *Description*

        This function creates the plant and scene graph for the diagram.

        *Parameters*

        time_step : float
            The time step for the MultibodyPlant.
        """
        # Setup

        # Algorithm
        self.plant, self.scene_graph = AddMultibodyPlantSceneGraph(
            builder=self.builder,
            time_step=time_step,
        )
        self.plant.set_name(f"{self.get_name()}_Plant")
        self.scene_graph.set_name(f"{self.get_name()}_SceneGraph")

        # Create plant for controller
        self.controller_plant = self.builder.AddSystem(
            MultibodyPlant(time_step=time_step)
        )
        self.controller_plant.set_name(f"{self.get_name()}_ControllerPlant")

    def ExportArmPositionInputPort(self):
        """
        *Description*

        Creates the input port for the arm position (i.e. the joint position)
        for the station.
        This requires creating a special connection to the arm controller
        via a multiplexer.
        """
        # Setup
        controller = self.controller
        controller_plant = controller.get_multibody_plant_for_control()

        # Create multiplexer to provide input to arm controller
        mux_for_controller = self.builder.AddSystem(
            Multiplexer(
                [
                    self.plant.num_positions(self.arm),
                    self.plant.num_velocities(self.arm),
                ]
            ),
        )

        # Create constant velocity source
        constant_velocity_source = self.builder.AddSystem(
            ConstantVectorSource(
                np.zeros((controller_plant.num_actuated_dofs(self.arm),)),
            ),
        )

        # Connect the multiplexer to the controller
        self.builder.Connect(
            constant_velocity_source.get_output_port(),
            mux_for_controller.get_input_port(1),
        )
        self.builder.Connect(
            mux_for_controller.get_output_port(),
            controller.get_input_port_desired_state(),
        )

        # Export the second input port of the multiplexer
        self.builder.ExportInput(
            mux_for_controller.get_input_port(0),
            "desired_joint_positions",
        )

    def ExportArmControllerPorts(self):
        """
        *Description*

        This function creates the input and output ports for the diagram
        that are related to the built-in arm controller.
        """
        # Create commanded arm torque output
        self.builder.ExportOutput(
            self.controller.get_output_port_control(),
            f"{self.arm_port_prefix}_arm_torque_commanded",
        )

        # Create desired position input
        self.ExportArmPositionInputPort()

        self.export_arm_measurement_ports(self.controller.get_output_port_control())

    def ConnectArmTorqueInput(self):
        """
        *Description*

        Used instead of the built-in arm controller when
        ``use_built_in_arm_controller`` is False. Exports an ``applied_arm_torque``
        input that drives the arm's actuators directly, and the measured arm state
        as ``measured_arm_position`` and ``measured_arm_velocity``. These are the
        names that ``kJointTrajectoryTracker`` connects to, so any tracker that
        fills that role can control the arm.
        """
        n_arm = self.plant.num_actuated_dofs(self.arm)

        # One system receives the torques and sends them everywhere they are needed
        torque_pass_through = self.builder.AddSystem(PassThrough(n_arm))
        torque_pass_through.set_name(f"{self.station_name}_ArmTorqueInput")
        self.builder.ExportInput(
            torque_pass_through.get_input_port(), "applied_arm_torque"
        )
        self.builder.Connect(
            torque_pass_through.get_output_port(),
            self.plant.get_actuation_input_port(self.arm),
        )
        # (As with the built-in controller, the controller plant receives them too)
        self.builder.Connect(
            torque_pass_through.get_output_port(),
            self.controller_plant.get_actuation_input_port(self.controller_arm),
        )
        self.builder.ExportOutput(
            torque_pass_through.get_output_port(),
            f"{self.arm_port_prefix}_arm_torque_commanded",
        )

        self.export_arm_measurement_ports(torque_pass_through.get_output_port())

    def export_arm_measurement_ports(self, arm_torque_port: OutputPort):
        """
        *Description*

        Exports the measured arm position and velocity, and the end effector
        wrench computed from them and the torques sent to the arm.

        *Parameters*

        arm_torque_port: OutputPort
            The port that carries the torques applied to the arm's actuators.
        """
        # Create Multiplexer to extract the arm position and velocity
        demux = self.builder.AddSystem(
            Demultiplexer(
                self.plant.num_multibody_states(self.arm),
                self.plant.num_positions(self.arm),
            ),
        )
        demux.set_name(f"{self.station_name}_Demux")

        self.builder.Connect(
            self.plant.get_state_output_port(self.arm),
            demux.get_input_port(0),
        )
        self.builder.ExportOutput(
            demux.get_output_port(0),
            f"{self.arm_port_prefix}_arm_position_measured",
        )
        self.builder.ExportOutput(
            demux.get_output_port(1),
            f"{self.arm_port_prefix}_arm_velocity_measured",
        )
        if not self.use_built_in_arm_controller:
            # The names that kJointTrajectoryTracker connects to
            self.builder.ExportOutput(demux.get_output_port(0), "measured_arm_position")
            self.builder.ExportOutput(demux.get_output_port(1), "measured_arm_velocity")

        # Compute and output end-effector wrenches based on measured joint torques
        wrench_calculator = self.builder.AddSystem(
            EndEffectorWrenchCalculator(
                self.controller_plant,
                self.controller_plant.GetFrameByName("end_effector"),
            ),
        )
        wrench_calculator.set_name("wrench_calculator")

        self.builder.Connect(
            demux.get_output_port(0), wrench_calculator.GetInputPort("joint_positions")
        )
        self.builder.Connect(
            demux.get_output_port(1), wrench_calculator.GetInputPort("joint_velocities")
        )
        self.builder.Connect(
            arm_torque_port,
            wrench_calculator.GetInputPort("joint_torques"),
        )

        self.builder.ExportOutput(
            wrench_calculator.get_output_port(),
            "measured_ee_wrench",
        )

    def ExportGripperStatePort(self):
        """
        *Description*

        This function exports the gripper's state
        as a port of the diagram.
        """
        # Setup

        # Export the state of the gripper
        self.builder.ExportOutput(
            self.plant.get_state_output_port(self.gripper),
            "gripper_state",
        )

    def Finalize(self):
        """
        *Description*

        This finalizes the diagram by:

        - Finalizing all plants in the diagram
        - Setting up the visualizer (if desired)
        - Creating and connecting the arm controller (or, without the built-in
          controller, exporting the arm's torque input)
        - Creating and connecting the gripper controller (if desired)
        - Building the diagram
        """
        # Setup

        # Finalize all plants
        self.plant.Finalize()
        self.controller_plant.Finalize()

        # # Set up the scene graph
        # self.builder.Connect(
        #     self.scene_graph.get_query_output_port(),
        #     self.plant.get_geometry_query_input_port()
        # )

        # self.builder.Connect(
        #     self.plant.get_geometry_pose_output_port(),
        #     self.scene_graph.get_source_pose_port(self.plant.get_source_id())
        # )

        # Export the scene graph's query object (used, e.g., by cameras that record videos)
        self.builder.ExportOutput(
            self.scene_graph.get_query_output_port(),
            "query_object",
        )

        # Export the poses and velocities of every body (used, e.g., by
        # pick-and-place productions to watch the object)
        self.builder.ExportOutput(
            self.plant.get_body_poses_output_port(),
            "body_poses",
        )
        self.builder.ExportOutput(
            self.plant.get_body_spatial_velocities_output_port(),
            "body_spatial_velocities",
        )

        # Connect Meshcat, if desired
        if self.use_meshcat():
            self.ConnectToMeshcatVisualizer(port=self.meshcat_port_number)

        # Create Arm and Gripper Controllers
        if self.use_built_in_arm_controller:
            self.CreateArmControllerAndConnect()
            self.ExportArmControllerPorts()
        else:
            self.ConnectArmTorqueInput()

        if self.gripper_type != GripperType.NoGripper:
            self.CreateGripperControllerAndConnect()
            self.ExportGripperStatePort()

        # Build the diagram
        self.builder.BuildInto(self)

    def use_meshcat(self) -> bool:
        """
        *Description*

        This function returns whether or not to use meshcat for visualization.
        :return: (bool) Whether or not to use meshcat for visualization.
        """
        return self.meshcat_port_number is not None
