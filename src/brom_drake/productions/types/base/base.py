import datetime
import difflib
import inspect
import json
import uuid
from pathlib import Path
from typing import Any, Dict, Mapping, Union, Tuple, List, Optional, Sequence

import numpy as np
from pydrake.math import RigidTransform
from pydrake.multibody.plant import MultibodyPlant

from pydrake.systems.framework import (
    Context,
    Diagram,
    DiagramBuilder,
    LeafSystem,
    OutputPort,
)

# Internal Imports
from brom_drake.directories import get_brom_dir
from brom_drake.watchers.diagram_watcher import DiagramWatcherOptions
from brom_drake.watchers.port_watcher.plotter import FigureNamingConvention
from brom_drake.productions.roles.role import Role
from brom_drake.productions.types.base.scenario import SuggestedSetting
from brom_drake.productions.ids import ProductionID
from brom_drake.utils import Performer
from brom_drake.watchers.diagram_watcher.add_watcher import add_watcher_and_build
from brom_drake.utils.initial_condition_manager import InitialConditionManager
from brom_drake.utils.meshcat import validate_meshcat_port_number
from brom_drake.systems.video import (
    CameraSpec,
    GridSource,
    RenderSettings,
    VideoRecorder,
    add_cameras_to_builder,
    combine_videos_into_grid,
)


def _same_seed(a: Optional[np.ndarray], b: Optional[np.ndarray]) -> bool:
    """Whether two inverse kinematics seeds (or two Nones) are the same."""
    if a is None or b is None:
        return a is None and b is None
    return a.shape == b.shape and bool(np.all(a == b))


class BaseProduction:
    """
    *Description*

    Base class for all productions.

    *Attributes*

    builder : DiagramBuilder
        The DiagramBuilder used to build the production.

    diagram : Diagram
        The Diagram of the production.
        This is None and must be built using the build_production method.

    diagram_context : Context
        The Context of the production's Diagram.
        This is None and must be built using the build_production method.

    performers : List[Performer]
        A list of all performers added to the production.

    watcher : Optional[DiagramWatcher]
        The DiagramWatcher for the production.
        This is None, unless the production is built with a watcher.

    plant : Optional[MultibodyPlant]
        The MultibodyPlant of the production, if applicable.
        This is None by default.

    scene_graph : Optional[SceneGraph]
        The SceneGraph of the production, if applicable.
        This is None by default.

    initial_condition_manager : InitialConditionManager
        The InitialConditionManager used to manage initial conditions
        for the production.

    video_recorders : Dict[str, VideoRecorder]
        The VideoRecorder for each camera requested with add_cameras,
        keyed by camera name. Empty until the production is built.

    """

    #: The ``easy_cast_and_build`` parameters that take a performer for one of
    #: the production's roles, mapped to that role (for example
    #: ``{"tracker": kJointTrajectoryTracker}``). Tools such as Saphira read it,
    #: through the catalog, to find which argument fills which role without
    #: guessing from names. Parameters that take something other than a
    #: performer, such as an offline ``planning_algorithm`` function, are not
    #: listed. Each key must be a parameter of ``easy_cast_and_build`` and each
    #: role one of ``suggested_roles``.
    #:
    #: .. versionadded:: 1.3.3
    role_parameters: Dict[str, Role] = {}

    def __init__(self, **kwargs):
        # Every production passes its leftover keyword arguments up to here.
        # Reject anything that no class in the hierarchy recognized, so that a
        # typo (e.g., start_config instead of start_configuration) fails loudly
        # instead of being silently ignored.
        if kwargs:
            raise self._unexpected_arguments_error(kwargs)

        self._brom_dir = get_brom_dir()

        # Create a builder for the production
        self.builder = DiagramBuilder()

        # Create the diagram and diagram_context placeholders
        self.diagram = None
        self.diagram_context = None

        # Save a list of the performers
        self.performers = []

        # Create an extra place to save DiagramWatcher objects
        self.watcher = None

        # Create an initial condition manager. It holds the production's whole
        # initial state, and attaches to the plant when self.plant is set.
        self.initial_condition_manager = InitialConditionManager()

        # Create a place to save the plant and scene_graph, if needed
        self.plant, self.scene_graph = None, None

        # Create metadata dictionary, and the file it is saved to (set when
        # the production is built)
        self._metadata = {}
        self.metadata_path: Optional[Path] = None

        # Configurations solved from poses (see configuration_for_pose)
        # (pose, seed or None, configuration) for each name
        self._configurations_for_poses: Dict[
            str, Tuple[RigidTransform, Optional[np.ndarray], np.ndarray]
        ] = {}

        # Cameras requested for video recording (attached during build_production)
        self._camera_specs: List[CameraSpec] = []
        self._video_output_dir: Path = self._brom_dir / "videos"
        self._renderer_backend: str = ""
        self._render_settings: Optional[RenderSettings] = None
        self.video_recorders: Dict[str, VideoRecorder] = {}

    def configuration_for_pose(
        self,
        name: str,
        pose: RigidTransform,
        q_seed: Optional[np.ndarray] = None,
    ) -> np.ndarray:
        """
        *Description*

        The robot configuration that reaches ``pose``, from
        ``solve_pose_ik_problem(pose)``. The answer is saved under ``name``
        (e.g., "start" or "goal") and reused while ``pose`` and ``q_seed`` are
        unchanged, so reading a configuration property several times solves
        inverse kinematics only once.

        *Parameters*

        name: str
            Which configuration this is (e.g., "start" or "goal").

        pose: RigidTransform
            The pose to reach.

        q_seed: np.ndarray, optional
            Passed on as ``solve_pose_ik_problem(pose, q_seed=q_seed)``, for
            productions whose solver accepts a seed (such as those using
            ``ArmSwappableMixin``). By default (None), no seed is passed.

        *Returns*

        q: np.ndarray
            The configuration (a copy, so changing it does not change the saved one).
        """
        seed = None if q_seed is None else np.array(q_seed, dtype=float)

        saved = self._configurations_for_poses.get(name)
        if (
            saved is not None
            and saved[0].IsExactlyEqualTo(pose)
            and _same_seed(saved[1], seed)
        ):
            return saved[2].copy()

        if seed is None:
            q = np.array(self.solve_pose_ik_problem(pose))
        else:
            q = np.array(self.solve_pose_ik_problem(pose, q_seed=seed))
        self._configurations_for_poses[name] = (RigidTransform(pose), seed, q)
        return q.copy()

    @classmethod
    def suggested_simulation_settings(
        cls,
        scenario: Optional[Mapping[str, Any]] = None,
        performers: Optional[Mapping[str, str]] = None,
    ) -> Dict[str, SuggestedSetting]:
        """
        *Description*

        The values this production suggests for its ``"simulation"`` Scenario
        fields (such as ``time_step``) in one case, so that the simulation suits
        the robot and the performers cast. A caller such as Saphira applies them
        to every case it runs, unless the case sets the field itself, and
        reports each value with its reason. They are not a variation of their
        own: varying the robot or the cast brings its suggested settings along.

        The base production suggests nothing, so its Scenario defaults apply.
        Productions whose robots or performers need other settings override
        this, without building anything.

        *Arguments*

        scenario: Mapping[str, Any], optional
            The case's Scenario values (missing fields take their defaults), for
            example the ``arm`` it simulates.
        performers: Mapping[str, str], optional
            Role name to performer name (its entry point name, such as
            ``"armour"``), for the performers the case casts. A role not listed
            is played by the production's default.

        *Returns*

        dict
            Field name to :py:class:`~brom_drake.productions.types.base.scenario.SuggestedSetting`.

        .. versionadded:: 1.3.4
        """
        return {}

    @property
    def plant(self) -> Optional[MultibodyPlant]:
        """
        The production's plant. Setting it attaches the
        ``initial_condition_manager`` to it, so recorded initial conditions are
        written into the plant as soon as they can be.

        .. versionchanged:: 1.3.2
            ``plant`` became a property that attaches the initial condition
            manager. It was a plain attribute.
        """
        return self.__dict__.get("_plant")

    @plant.setter
    def plant(self, plant: Optional[MultibodyPlant]):
        self._plant = plant
        manager = self.__dict__.get("initial_condition_manager")
        if manager is not None and plant is not None:
            manager.attach(plant)

    @property
    def meshcat_port_number(self):
        return self._meshcat_port_number

    @meshcat_port_number.setter
    def meshcat_port_number(self, port):
        self._meshcat_port_number = validate_meshcat_port_number(port)

    @classmethod
    def accepted_arguments(cls) -> List[str]:
        """
        *Description*

        The keyword arguments accepted by this production's constructor: the
        named parameters of every ``__init__`` in its class hierarchy.

        *Returns*

        names: List[str]
            The accepted argument names, sorted.
        """
        names = set()
        for klass in cls.__mro__:
            init = klass.__dict__.get("__init__")
            if init is None:
                continue
            for parameter in inspect.signature(init).parameters.values():
                if parameter.name == "self":
                    continue
                if parameter.kind in (
                    inspect.Parameter.VAR_KEYWORD,
                    inspect.Parameter.VAR_POSITIONAL,
                ):
                    continue
                names.add(parameter.name)
        return sorted(names)

    def _unexpected_arguments_error(self, unexpected: Dict) -> TypeError:
        accepted = self.accepted_arguments()
        lines = [
            f"{type(self).__name__} got unexpected keyword argument(s): "
            + ", ".join(repr(name) for name in unexpected)
            + "."
        ]
        for name in unexpected:
            matches = difflib.get_close_matches(name, accepted, n=1, cutoff=0.6)
            if matches:
                lines.append(f"  Did you mean {matches[0]!r} instead of {name!r}?")
        lines.append("  Accepted arguments: " + ", ".join(accepted) + ".")
        return TypeError("\n".join(lines))

    def default_cameras(self) -> List[CameraSpec]:
        """
        *Description*

        The cameras used by :py:meth:`add_cameras` when no cameras are given.
        Productions override this with views framed for their scene; this
        generic version is an angled overview of the area around the origin.

        *Returns*

        camera_specs: List[CameraSpec]
            The default cameras.
        """
        return [
            CameraSpec.looking_at(
                "overview", position=[2.0, -2.0, 1.6], target=[0.0, 0.0, 0.5]
            ),
        ]

    def add_cameras(
        self,
        camera_specs: Optional[Sequence[CameraSpec]] = None,
        output_dir: Union[str, Path] = None,
        renderer_backend: str = "",
        render_settings: Optional[RenderSettings] = None,
    ):
        """
        *Description*

        Requests that the production record a video from each of the given cameras.
        Must be called BEFORE the production is built (e.g., before
        add_cast_and_build). Each camera is written to ``<output_dir>/<name>.mp4``
        once :py:meth:`save_videos` is called after the simulation.

        *Parameters*

        camera_specs: Sequence[CameraSpec], optional
            The cameras to record from. Default is None, which uses this
            production's :py:meth:`default_cameras`.

        output_dir: Union[str, Path], optional
            The directory to write videos to. Defaults to ``BROM_DIR/videos``
            (or ``./brom/videos``), resolved when the production is created.

        renderer_backend: str, optional
            The VTK rendering backend. Use "" for Drake's default (EGL on Linux,
            which works without a display).

        render_settings: RenderSettings, optional
            Background, lights and shadows shared by all cameras, e.g.
            ``RenderSettings.studio()``. Default is None (Drake's defaults).

        *Usage*

        ::

            production.add_cameras([
                CameraSpec.looking_at("front", position=[1.5, 0, 1], target=[0, 0, 0.3]),
            ])
            diagram, diagram_context = production.add_cast_and_build()

            simulator = Simulator(diagram, diagram_context)
            simulator.AdvanceTo(5.0)

            video_paths = production.save_videos()
        """
        if self.diagram is not None:
            raise RuntimeError(
                "add_cameras() must be called before the production is built."
            )

        if camera_specs is None:
            camera_specs = self.default_cameras()

        existing = {spec.name for spec in self._camera_specs}
        for spec in camera_specs:
            if spec.name in existing:
                raise ValueError(f"A camera named '{spec.name}' was already added.")
            existing.add(spec.name)

        self._camera_specs.extend(camera_specs)
        self._video_output_dir = (
            Path(output_dir) if output_dir is not None else self._brom_dir / "videos"
        )
        self._renderer_backend = renderer_backend
        if render_settings is not None:
            self._render_settings = render_settings

    def _attach_cameras(self):
        """
        *Description*

        Adds a camera and VideoRecorder to the builder for every requested CameraSpec.
        Called by build_production just before the diagram is built.
        """
        if len(self._camera_specs) == 0:
            return

        if self.scene_graph is None:
            raise RuntimeError(
                f"Production {type(self).__name__} has no SceneGraph, "
                "so it cannot record videos."
            )

        query_object_port = self._find_camera_query_object_port()

        recorders = add_cameras_to_builder(
            builder=self.builder,
            scene_graph=self.scene_graph,
            camera_specs=self._camera_specs,
            plant=self.plant,
            output_dir=self._video_output_dir,
            renderer_backend=self._renderer_backend,
            query_object_port=query_object_port,
            render_settings=self._render_settings,
        )
        self.video_recorders = {
            spec.name: recorder for spec, recorder in zip(self._camera_specs, recorders)
        }

    def _find_camera_query_object_port(self) -> OutputPort:
        """
        *Description*

        Finds the port (in this production's builder) that cameras should read
        geometry from:

        - the SceneGraph's own query port, if the SceneGraph was added directly
          to the builder, or
        - the exported "query_object" port of a nested diagram (e.g., a station)
          that contains the SceneGraph.

        *Returns*

        query_object_port: OutputPort
            The port to connect cameras to.
        """
        top_level_systems = self.builder.GetSystems()
        if self.scene_graph in top_level_systems:
            return self.scene_graph.get_query_output_port()

        for system in top_level_systems:
            if not isinstance(system, Diagram):
                continue
            if not system.HasOutputPort("query_object"):
                continue
            if self.scene_graph in system.GetSystems():
                return system.GetOutputPort("query_object")

        raise NotImplementedError(
            f"Production {type(self).__name__} keeps its SceneGraph inside a nested "
            'diagram that does not export a "query_object" output port, so cameras '
            "cannot be attached. Export the SceneGraph's query output port from that "
            'diagram as "query_object" to enable video recording.'
        )

    def save_videos(
        self,
        grid: bool = False,
        grid_name: str = "all_cameras",
        grid_columns: Optional[int] = None,
        grid_tile_size: Optional[Tuple[int, int]] = None,
    ) -> Dict[str, Path]:
        """
        *Description*

        Finalizes every video recorded by the production. Call this after the
        simulation is finished.

        With ``grid=True``, also writes ``<output_dir>/<grid_name>.mp4``: one video
        that shows every camera side by side, aligned by simulation time.

        *Parameters*

        grid: bool, optional
            Whether to also write the combined grid video. Default is False.

        grid_name: str, optional
            The file name (without ".mp4") and dictionary key of the grid video.
            Must not match a camera's name. Default is "all_cameras".

        grid_columns: int, optional
            The number of columns in the grid. Default is ceil(sqrt(n_cameras)).

        grid_tile_size: Tuple[int, int], optional
            The (width, height) of each tile. Default is the first camera's
            resolution; other cameras are scaled to fit.

        *Returns*

        video_paths: Dict[str, Path]
            The path of each written MP4, keyed by camera name (and by
            ``grid_name`` for the grid video). Cameras that captured no frames
            are left out.
        """
        if grid and grid_name in self.video_recorders:
            raise ValueError(
                f'grid_name "{grid_name}" is also the name of a camera; '
                "choose a different grid_name."
            )

        video_paths = {}
        for name, recorder in self.video_recorders.items():
            path = recorder.save()
            if path is not None:
                video_paths[name] = path

        if grid and len(video_paths) > 0:
            sources = [
                GridSource(
                    name=name,
                    path=path,
                    fps=self.video_recorders[name].fps,
                    first_frame_time=self.video_recorders[name].first_frame_time,
                )
                for name, path in video_paths.items()
            ]
            video_paths[grid_name] = combine_videos_into_grid(
                sources,
                output_path=self._video_output_dir / f"{grid_name}.mp4",
                columns=grid_columns,
                tile_size=grid_tile_size,
            )

        return video_paths

    def _record_metadata(self):
        """
        *Description*

        This method should be called at the end of the production's build_production method.
        It can be used to record any metadata about the production that may be useful for
        later analysis or debugging.
        """
        # Record the production ID and number of performers, at least.
        self._metadata["production_id"] = self.id.value
        self._metadata["num_performers"] = len(self.performers)
        self._metadata["cameras"] = [spec.name for spec in self._camera_specs]
        if self.plant is not None:
            self._metadata["initial_conditions"] = (
                self.initial_condition_manager.report(self.plant)
            )

        # Record metadata about when the "report file" will be written
        record_time_dt = datetime.datetime.now()
        self._metadata["record_time"] = record_time_dt.strftime("%Y-%m-%d_%H-%M-%S")

        # Add more metadata as needed

        # Save the metadata to a new json file
        record_time_str = record_time_dt.strftime("%Y-%m-%d_%H-%M-%S")
        self.metadata_path = (
            self._brom_dir
            / "productions"
            / f"build_metadata_{record_time_str}_{uuid.uuid4().hex}.json"
        )
        self.metadata_path.parent.mkdir(parents=True, exist_ok=True)
        with open(self.metadata_path, "x") as f:
            json.dump(self._metadata, f, indent=4)

    def save_metadata(self, path: Optional[Union[str, Path]] = None) -> Path:
        """
        *Description*

        Writes the production's metadata, as it is now, to a json file. The
        metadata is first written when the production is built; call this
        after a run to save what the run added (e.g., its result).

        *Parameters*

        path: str or Path, optional
            Where to write the metadata. By default, the file written when
            the production was built (``metadata_path``), which is
            overwritten.

        *Returns*

        path: Path
            The file written.

        *Raises*

        ValueError
            If no path is given and the production has not been built.
        """
        if path is None:
            if self.metadata_path is None:
                raise ValueError(
                    "Build the production first, or give a path to save the metadata to."
                )
            path = self.metadata_path
        path = Path(path)
        path.parent.mkdir(parents=True, exist_ok=True)
        with open(path, "w") as f:
            json.dump(self._metadata, f, indent=4)
        return path

    def add_supporting_cast(self):
        """
        *Description*

        This method must be implemented by the subclass.
        It should add all "secondary" elements to the builder (i.e., the
        cast members that the user doesn't need to worry about).

        """
        pass

    @property
    def suggested_roles(self) -> List[Role]:
        """
        *Description*

        This method should be implemented by the subclass.
        It should return a list of roles that are suggested for the production.

        *Returns*

        suggested_roles: List[Role]
            A list of roles that are suggested for the production.
        """
        return []

    def fill_role(
        self,
        role: Role,
        system: Performer,
    ):
        """
        *Description*

        This method connects the performer's ports to the role's ports on
        this production's builder (using
        ``role.connect_performer_ports_to``) and records the performer in
        ``self.performers``. Subclasses may extend it.

        *Parameters*

        role: Role
            The role to be filled.

        system: Performer
            The system to fill the role with.
        """
        # Setup
        builder = self.builder

        # Call the member method of the role object
        role.connect_performer_ports_to(builder, system)

        # Save the performer
        self.performers.append(system)

    def add_main_cast(
        self,
        cast: List[Tuple[Role, Performer]] = [],
    ):
        # Setup

        # Fulfill each role-performer pair in the casting_call list
        for role, performer in cast:
            self.fill_role(role, performer)

    def build_production(
        self,
        with_watcher: bool = True,
        figure_naming_convention: FigureNamingConvention = FigureNamingConvention.kFlat,
        watcher_options: Optional[DiagramWatcherOptions] = None,
    ) -> Tuple[Diagram, Context]:
        """
        *Description*

        This method builds the production.
        It assumes that all components have been added to the builder.

        *Parameters*

        with_watcher: bool, optional
            Whether to build the production with a DiagramWatcher.
            Default is True.

        figure_naming_convention: FigureNamingConvention, optional
            The naming convention to use for figures in the watcher.
            Default is FigureNamingConvention.kFlat.

        watcher_options: DiagramWatcherOptions, optional
            Full watcher configuration; overrides figure_naming_convention when set.

        *Returns*

        diagram: Diagram
            The built Diagram of the production.

        diagram_context: Context
            The Context of the built Diagram.
            If with_watcher is True, this will be the Context of the DiagramWatcher, as well.

        .. versionchanged:: 1.3.2
            Also writes the initial conditions (velocities included) into the
            built context, and saves them in the build metadata under
            ``initial_conditions``.
        """
        # Setup
        builder = self.builder

        # Write all initial conditions into the plant (most already are)
        if self.plant is not None:
            self.initial_condition_manager.set_all_initial_conditions(plant=self.plant)

        # Attach any cameras requested with add_cameras()
        self._attach_cameras()

        # Build the diagram
        if with_watcher:
            self.watcher, self.diagram, self.diagram_context = add_watcher_and_build(
                builder,
                figure_naming_convention=figure_naming_convention,
                options=watcher_options,
            )
        else:
            self.diagram = builder.Build()
            self.diagram_context = self.diagram.CreateDefaultContext()

        # Velocities have no plant default, so they go into the built context
        if self.plant is not None:
            self.initial_condition_manager.apply_to_context(
                self.diagram_context, self.plant
            )

        # Record metadata about the production
        self._record_metadata()

        return self.diagram, self.diagram_context

    def add_cast_and_build(
        self,
        main_cast_members: Tuple[Role, Performer] = [],
        with_watcher: bool = True,
        figure_naming_convention: FigureNamingConvention = FigureNamingConvention.kFlat,
        watcher_options: Optional[DiagramWatcherOptions] = None,
    ) -> Tuple[Diagram, Context]:
        # Setup

        # Add the cast to the production
        self.add_supporting_cast()
        self.add_main_cast(cast=main_cast_members)

        return self.build_production(
            with_watcher=with_watcher,
            figure_naming_convention=figure_naming_convention,
            watcher_options=watcher_options,
        )

    @property
    def id(self) -> ProductionID:
        """
        *Description*

        The unique identifier for the production.

        If not defined, returns ProductionID.kNotDefined.

        *Returns*

        ProductionID
            The unique identifier for the production.
        """
        return ProductionID.kNotDefined
