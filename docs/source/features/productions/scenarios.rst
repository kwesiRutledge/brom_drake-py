Scenarios
=========

A production's ``Scenario`` lists the initial conditions that a caller may
change from outside (for example, a table's height or a shelf's pose), with
each value's type and allowed range. Tools such as Saphira read it to run one
production under several checked sets of values.

Values arrive as plain JSON. :py:meth:`Scenario.validate
<brom_drake.productions.types.base.scenario.Scenario.validate>` checks them
against the declaration and reports every problem at once in a
:py:class:`~brom_drake.productions.types.base.scenario.ScenarioError`.

Declaring a Scenario
--------------------

Declare the scenario as a dataclass nested in the production, and declare each
field with ``param``:

.. code-block:: python

    from dataclasses import dataclass

    from brom_drake.productions.types.base import FloatParam, PoseParam, param


    class ChemLab1(KinematicMotionPlanningProduction):
        @dataclass
        class Scenario(KinematicMotionPlanningProduction.Scenario):
            table_height: float = param(FloatParam(0.05, 0.5, "m"), default=0.1)
            shelf_pose: dict = param(
                PoseParam(xyz_min=(-1.0, 0.0, 0.0), xyz_max=(1.0, 1.5, 1.5)),
                default=None,
            )

Rules:

- Every field name must be a keyword argument of the production's constructor
  (or of a parent class's constructor). Callers apply a value by passing it as
  that keyword argument.
- A default of ``None`` means "use the constructor's own default". A
  required constructor argument (such as ``GraspSelection1``'s
  ``path_to_object``) may also be a field, with the default ``None``, which
  then means "keep the value in the user's script". Callers must not pass
  ``None`` on to the constructor for such a field.
- Use ``mutually_exclusive`` for arguments that are alternatives, for example
  ``mutually_exclusive = (("start_configuration", "start_pose"),)``.
- When you rename a field, list its old name in ``renamed_fields``, for example
  ``renamed_fields = {"circle_plane": "path_plane"}``, so that stored values still work.
  Keep the old constructor argument, too, as ``CircleCalibration1`` does.
- Put the fields that several productions share in their parent class's ``Scenario``, and
  subclass it: ``class Scenario(WristPathTrackingProduction.Scenario)``. Declare a field
  again only to narrow it (to the arms a production supports, for example).
- Use ``subject`` to say what the field changes; see below.

Subjects
--------

Each field has a subject, so a caller can vary only one part of the scene:

.. list-table::
   :header-rows: 1

   * - ``subject``
     - What the field changes
     - Examples
   * - ``"robot"``
     - the arm, its base, start, goal or gripper command
     - ``start_configuration``, ``goal_pose``, ``pedestal_yaw``
   * - ``"object"``
     - the object the robot manipulates
     - ``path_to_object``, ``X_WorldObject``
   * - ``"environment"`` (the default)
     - everything else in the scene, and where objects may be placed
     - ``table_height``, ``shelf_pose``, ``placement_center``
   * - ``"simulation"``
     - how the scene is simulated, not what is in it
     - ``time_step``

.. code-block:: python

    X_WorldObject: dict = param(OBJECT_POSE, subject="object")

A field that re-declares a parent Scenario's field, for example to narrow its
range, keeps the parent's subject unless it gives its own. The start and goal
fields of the base production types are already ``"robot"``.
:py:meth:`Scenario.schema
<brom_drake.productions.types.base.scenario.Scenario.schema>` lists each
field's ``subject``.

Simulation settings
-------------------

A ``"simulation"`` field is not an initial condition: varying the start state
leaves it alone. Instead, each case gets the value that suits the robot it
simulates. A production says what that is in
:py:meth:`~brom_drake.productions.types.base.base.BaseProduction.suggested_simulation_settings`,
a class method that takes the case's Scenario values and returns a
:py:class:`~brom_drake.productions.types.base.scenario.SuggestedSetting` (a value
and a reason) for each field it has an opinion on. A caller such as Saphira
applies these to every case unless the case sets the field itself, and reports
the reason.

.. code-block:: python

    CornellTech2.suggested_simulation_settings()
    # {"time_step": SuggestedSetting(value=0.001, reason="suggested for the Kinova Gen3")}

brom_drake's suggestions cover its robots and its own performers only. A
performer from another package that needs different settings, such as a smaller
time step, states them in its own package; the caller combines them with the
production's suggestion.

Use :py:func:`~brom_drake.productions.types.base.scenario.time_step_param` to
declare a ``time_step`` field. CircleCalibration1 suggests 1 ms on the Trossen
WidowX AI and the UFACTORY 850, CornerTracking1 1 ms on the UFACTORY 850, and
CornellTech2 1 ms on the Kinova Gen3.

Parameter types
---------------

.. list-table::
   :header-rows: 1

   * - Type
     - JSON value
     - Bounds
   * - ``FloatParam(min, max, units="")``
     - a number
     - ``min`` to ``max``
   * - ``VectorParam(length, min, max, units="")``
     - a list of ``length`` numbers
     - ``min[i]`` to ``max[i]`` for each entry
   * - ``VectorParam(None, min, max, units="")``
     - a non-empty list of any length
     - ``min`` to ``max`` (single numbers) for every entry
   * - ``PoseParam(xyz_min, xyz_max, rpy_min, rpy_max)``
     - ``{"xyz": [...], "rpy": [...]}`` or ``{"xyz": [...], "wxyz": [...]}``
     - per component; see below
   * - ``ChoiceParam(choices, units="")``
     - a string ID, one of the keys of ``choices``
     - the declared IDs; see below

``true`` and ``false``, NaN and infinity are never accepted as numbers.

.. _choice-parameters:

Choice parameters
~~~~~~~~~~~~~~~~~

A ``ChoiceParam`` picks one of a fixed set of values that the production
declares, for example which object to grasp. ``choices`` maps each ID to the
value it stands for:

.. code-block:: python

    ChoiceParam({
        "ycb_005_tomato_soup_can": "package://drake_models/ycb/005_tomato_soup_can.sdf",
        "ycb_009_gelatin_box": "package://drake_models/ycb/009_gelatin_box.sdf",
    })

On the wire, a value is only the ID (``"ycb_009_gelatin_box"``). The value it
stands for (here, the model URL) is looked up in the declaration when the
production is built, so a caller can choose among the declared values but can
never send a path, a URL or other text that reaches the constructor.

IDs are the only strings a scenario may contain. They must match
``^[a-z0-9][a-z0-9_]{0,63}$`` (lowercase letters, digits and underscores, at
most 64 characters; ``CHOICE_ID_PATTERN`` in
``brom_drake.productions.types.base.scenario``). ``ChoiceParam`` refuses
other IDs when it is declared, and ``validate`` refuses any string that is not
one of the declared IDs. Saphira and the Wrench API check the same pattern.

The base production types (``KinematicMotionPlanningProduction``,
``OfflineDynamicMotionPlanningProduction`` and
``MotionPlanningAndGraspingProduction``) declare their start and goal fields
with loose bounds and ``VectorParam(None, ...)``, because the joint count
depends on the arm. A production should re-declare those fields with its
arm's joint count and limits and its own workspace.

.. _pose-orientation-convention:

Pose orientation convention
---------------------------

A pose is ``"xyz"`` (metres) plus **exactly one** orientation:

- ``"rpy"``: ``[roll, pitch, yaw]`` in radians, or
- ``"wxyz"``: a unit quaternion ``[w, x, y, z]``, **scalar first**, the same
  order as Drake's ``Quaternion(wxyz)`` (not Eigen's internal ``x, y, z, w``).
  Its norm must be within 0.001 of 1; such values are renormalized, so a
  hand-typed ``[0.7071, 0, 0, 0.7071]`` is fine.

.. code-block:: text

    {"xyz": [0.0, 0.75, 0.66], "rpy": [0.0, 0.0, -1.5708]}
    {"xyz": [0.0, 0.75, 0.66], "wxyz": [0.7071, 0.0, 0.0, -0.7071]}

Both describe the same pose. ``validate`` converts a quaternion to
roll-pitch-yaw with Drake's ``RollPitchYaw`` and always returns poses in the
``rpy`` form.

**Every angle is expressed in [-π, π].** Drake's conversion returns roll and
yaw in [-π, π] and pitch in [-π/2, π/2]. Because both input forms are checked
against the same ``rpy_min`` and ``rpy_max``, those bounds must lie inside
[-π, π]:

- A ``PoseParam`` whose ``rpy_min`` or ``rpy_max`` falls outside [-π, π] is
  refused when it is declared.
- An ``rpy`` value outside [-π, π] is refused, and the error gives the same
  angle in [-π, π]. For example, write a yaw of 4.71 rad (270°) as -1.57 rad.
- A range that wraps past π, such as yaw from 270° to 90° through 0°, cannot be
  written as one interval. Use the interval in [-π, π] that covers what you
  need.

Keep pitch bounds inside [-π/2, π/2] when you can. A pitch beyond ±π/2 given as
``rpy`` describes the same rotation as a quaternion whose converted pitch lies
inside ±π/2 with roll and yaw shifted by π, so it can pass as ``rpy`` and fail
as ``wxyz``.

Shared presets
--------------

``brom_drake.productions.scenario_presets`` holds the specs Brom's own
productions use, so productions with the same arm share the same numbers:

.. list-table::
   :header-rows: 1

   * - Name
     - What it allows
   * - ``UR10E_CONFIGURATION``
     - 6 joints, each within +/-2*pi except the elbow (+/-pi), from the UR10e URDF
   * - ``UR10E_TARGET_POSE``
     - x and y within +/-1.3 m, z from -0.2 to 1.5 m (the UR10e's reach)
   * - ``KINOVA_GEN3_CONFIGURATION``
     - any number of joints (6 or 7, following ``arm_variant``), each within +/-pi
   * - ``KINOVA_GEN3_TARGET_POSE``
     - x and y within +/-0.9 m, z from -0.2 to 1.2 m (the Gen3's reach)
   * - ``placed_object_pose(xyz_min, xyz_max, roll=0.0)``
     - an object that may turn about the vertical axis but not tip over
       (roll and pitch within 0.05 rad of ``roll`` and 0)
   * - ``SHELF_POSE``, ``TABLE_LENGTH``, ``TABLE_WIDTH``, ``TABLE_HEIGHT``
     - the shelf and table ranges of the ChemLab productions
   * - ``DRAKE_YCB_OBJECTS``
     - one of the YCB objects in ``DRAKE_YCB_OBJECT_URLS`` (see below)
   * - ``ROBOTIQ_2F_85_OBJECTS``
     - one of those YCB objects, or an object from an installed package that the
       Robotiq 2F-85 can close around (see :doc:`objects_to_grasp`)

``ROBOTIQ_2F_85_OBJECTS`` is the object catalog of ``GraspSelection1``. Its choices
depend on which object packages are installed; without any, they are
``DRAKE_YCB_OBJECTS``, which lists the YCB objects from Drake's ``drake_models`` package that the Robotiq 2F-85
(85 mm opening) can grasp as GraspSelection1 places them, lying on a large
face:

.. list-table::
   :header-rows: 1

   * - ID
     - Model
   * - ``ycb_005_tomato_soup_can``
     - ``package://drake_models/ycb/005_tomato_soup_can.sdf``
   * - ``ycb_009_gelatin_box``
     - ``package://drake_models/ycb/009_gelatin_box.sdf``
   * - ``ycb_010_potted_meat_can``
     - ``package://drake_models/ycb/010_potted_meat_can.sdf``

Drake also ships the cracker box, sugar box and mustard bottle, which are too
wide for the gripper in that pose. A user's own script may still load any of
them with a ``package://`` URL.

Each of these models has one body, and its collision geometry is one Box or
Cylinder plus 8 small Spheres at the corners of its bounding box, so an
``ObjectGeometry`` lists 9 shapes. The first use of a ``drake_models`` URL
downloads the models archive that Drake pins (cached in
``~/.cache/drake/package_map``), which needs network access to github.com.

Joint limits are copied by hand from the arm models, since reading them from
the plant would mean building it. Workspace boxes are in the world frame, whose
origin is at the arm's base.

To declare a Scenario for a new production, extend its production type's
Scenario and re-declare the start and goal fields with your arm's preset:

.. code-block:: python

    from dataclasses import dataclass

    from brom_drake.productions.scenario_presets import (
        UR10E_CONFIGURATION,
        UR10E_TARGET_POSE,
        placed_object_pose,
    )
    from brom_drake.productions.types.base import param


    class MyLab(KinematicMotionPlanningProduction):
        @dataclass
        class Scenario(KinematicMotionPlanningProduction.Scenario):
            start_configuration: list = param(UR10E_CONFIGURATION)
            start_pose: dict = param(UR10E_TARGET_POSE)
            goal_configuration: list = param(UR10E_CONFIGURATION)
            goal_pose: dict = param(UR10E_TARGET_POSE)
            box_pose: dict = param(
                placed_object_pose(xyz_min=(-1.0, -1.0, 0.0), xyz_max=(1.0, 1.0, 1.0))
            )

        def __init__(self, box_pose=None, **kwargs):
            ...

A test in Brom (``tests/productions/scenario_contract_test.py``) checks every
production with a Scenario: each field must be a constructor keyword argument
with the same default (or the default ``None`` for a required argument).

Checks that compare fields
--------------------------

``validate`` checks each field on its own, against its type and range. Some
values are only wrong together: a start configuration with the wrong number
of joints for the chosen arm, or an object out of the arm's reach from where
its pedestal stands. For these, override ``check_fields_together``. It is
called at the end of ``validate``, once every field has passed its own check,
and what it appends to ``problems`` is reported with the other problems in
the ``ScenarioError``:

.. code-block:: python

    @dataclass
    class Scenario(MotionPlanningAndGraspingProduction.Scenario):
        arm: str = param(ARM_CHOICES, "ur10e")
        start_configuration: list = param(VectorParam(None, -6.3, 6.3, "rad"))

        @classmethod
        def check_fields_together(cls, values, problems):
            spec = ARM_SPECS[ArmChoice(values["arm"])]
            q = values["start_configuration"]
            if q is not None and len(q) != spec.num_dofs:
                problems.append(
                    f"start_configuration has {len(q)} joints; "
                    f"{values['arm']} has {spec.num_dofs}."
                )

``values`` holds every field, in the wire format: the values being validated,
and the defaults of the fields that were not given
(``Scenario.values_with_defaults``). A default of ``None`` still means "use the
constructor's own default", so look that default up where a check needs it.

``WarehouseLogistics1.Scenario`` checks its start configuration against the
chosen arm's joint count and limits, the pedestal against the conveyor and
the shelf rack, the object's pose against the tote, the placement region
against the shelves, and the object and the placement region against the
arm's reach from the pedestal.

Reading the schema
------------------

``Scenario.schema()`` returns JSON with one entry per field (``name``,
``kind``, ``default``, ``units``, ``description`` and the bounds) and the
``mutually_exclusive`` groups. A pose entry also lists
``"orientation_keys": ["rpy", "wxyz"]``. A choice entry has
``"kind": "choice"`` and lists its sorted IDs in ``"choices"``, but not the
values they stand for.

Building a production from scenario values
------------------------------------------

``Scenario.constructor_kwargs(values)`` validates the values and converts them
to constructor arguments: vectors become numpy arrays, poses become Drake
``RigidTransform`` objects and choice IDs become the values they stand for.

.. code-block:: python

    kwargs = ShelfPlanning1.Scenario.constructor_kwargs(
        {"shelf_pose": {"xyz": [0.4, 1.2, 0.6], "rpy": [0.0, 0.0, 0.52]}}
    )
    production = ShelfPlanning1(**kwargs)

For GraspSelection1, merge the converted values over the script's own
arguments:

.. code-block:: python

    kwargs = GraspSelection1.Scenario.constructor_kwargs(
        {"path_to_object": "ycb_005_tomato_soup_can"}
    )
    production = GraspSelection1(
        **{
            "path_to_object": "my_object.urdf",
            "gripper_choice": GripperType.Robotiq_2f_85,
            "grasp_gripper_command": np.array([0.7]),
            **kwargs,
        }
    )
