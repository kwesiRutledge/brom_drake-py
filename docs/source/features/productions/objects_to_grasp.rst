Objects to Grasp
================

Productions with a manipuland take its model as ``path_to_object``: a URDF or SDF file, or a
``package://`` URL. brom_drake can also list ready-made objects and give you their URLs.

Finding and using an object
---------------------------

A few of Drake's YCB objects are always listed. To add 20 workplace objects (tools, tape rolls,
drives, boxes and bottles), install the ``objects`` extra:

.. code-block:: shell

    pip install "brom-drake[objects]"
    brom objects list --tag industrial

.. code-block:: python

    import numpy as np
    from brom_drake.all import GraspSelection1, GripperType, find_objects, object_url

    for info in find_objects(gripper=GripperType.Robotiq_2f_85):
        print(info.object_id, info.mass_kg, info.tags)

    production = GraspSelection1(
        path_to_object=object_url("pill_bottle"),
        gripper_choice=GripperType.Robotiq_2f_85,
        grasp_gripper_command=np.array([0.9]),
    )

``GraspSelection1``'s :doc:`Scenario <scenarios>` offers the same IDs, so a caller can vary the
object without editing your script:

.. code-block:: python

    GraspSelection1.Scenario.constructor_kwargs({"path_to_object": "pill_bottle"})

The objects are checked with ``GraspSelection1``. Other productions load them too, but may need a
different grip command, pose or grasp: for example, ``WarehouseLogistics1``'s starter script, which
is tuned for the sugar box, drops some of them on the way to the shelf.

Working offline
---------------

The ``objects`` extra's models are installed with the package, so they need no network access.
Drake's YCB objects are downloaded the first time one is used, and cached in
``~/.cache/drake/package_map``.

Offering objects from your own package
--------------------------------------

Any installed package can add objects. Declare a function in the entry point group
``brom_drake.objects``, for example in ``pyproject.toml``:

.. code-block:: toml

    [project.entry-points."brom_drake.objects"]
    my_objects = "my_objects:object_package"

The function takes no arguments and describes the package's objects:

.. code-block:: python

    def object_package():
        return {
            "package_name": "my_objects",  # the name in package:// URLs
            "package_dir": str(Path(__file__).parent),
            "objects": {
                "my_part": {
                    "model": "models/my_part.sdf",  # relative to package_dir
                    # The rest is optional
                    "name": "My part",
                    "mass_kg": 0.2,
                    "size_m": [0.1, 0.05, 0.05],
                    "tags": ["industrial"],
                    "grippers": ["robotiq_2f_85"],
                }
            },
        }

List a gripper only if it can close around the object from above, in the model's own
orientation: that is how ``GraspSelection1`` places it. An object ID may use lowercase letters,
digits and underscores.

A package whose description cannot be read is ignored, with a warning that says why. An ID that
two packages use is listed twice by ``find_objects``, refused by ``object_url``, and left out of
Scenarios.

.. warning::

    Importing brom_drake's productions calls this function in every installed package that
    declares one, so keep it fast, and only install object packages you trust.
