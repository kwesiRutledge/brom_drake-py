"Drakeify"-My-URDF
==================

.. image:: ../_static/images/drakeify/BromDrakeifyURDF0.gif
    :alt: Drakeify My URDF Animation showing a URDF file being created for a target Drake model.
    :align: center

*Take a URDF file from the wild and convert it into something that Drake can use with the* 
:py:class:`~brom_drake.file_manipulation.urdf.drake_ready_urdf_converter.converter.DrakeReadyURDFConverter`
*!*

Summary
-------

The class :py:class:`~brom_drake.file_manipulation.urdf.drake_ready_urdf_converter.converter.DrakeReadyURDFConverter` can be used to automatically create a URDF file for any Drake model.
We recommend using the convenience method :py:func:`~brom_drake.file_manipulation.urdf.drakeify.drakeify_my_urdf` to quickly create a Drake-compatible URDF; it will internally
use the :py:class:`~brom_drake.file_manipulation.urdf.drake_ready_urdf_converter.converter.DrakeReadyURDFConverter` class.

Example Usage
-------------

A full example is shown in the :code:`examples/conversion` directory of the repository, but a partial example snippet is included here:

.. code-block:: python

    from brom_drake.file_manipulation.urdf.drakeify import drakeify_my_urdf

    def main():
        # Setup
        urdf_file_path = str(
            impresources.files(robots) / "models/ur/ur10e.urdf"
        )

        # Convert the URDF
        new_urdf_path = drakeify_my_urdf(
            urdf_file_path,
            overwrite_old_logs=True,
            log_file_name="drakeify-my-urdf1.log",
        )

In this example, we import the :py:func:`~brom_drake.file_manipulation.urdf.drakeify.drakeify_my_urdf` function and use it to convert a URDF file located at ``urdf_file_path`` into a Drake-compatible URDF file.
The converted URDF file path is stored in ``new_urdf_path`` and the conversion process is logged in ``drakeify-my-urdf1.log``.

That's it! You have successfully converted a URDF file into a Drake-compatible URDF file using the :py:class:`~brom_drake.file_manipulation.urdf.drake_ready_urdf_converter.converter.DrakeReadyURDFConverter` class via the :py:func:`~brom_drake.file_manipulation.urdf.drakeify.drakeify_my_urdf` function!

There are some additional options that you can use to make more useful meshes during the conversion process.
One such option is an option which allows you to specify the desired mesh format for the converted URDF file.

Consider this code snippet:

.. code-block:: python

    from brom_drake.file_manipulation.urdf.drakeify import drakeify_my_urdf
    from brom_drake.file_manipulation.urdf.drake_ready_urdf_converter.converter import (
        MeshReplacementStrategy,
    )

    def main():
        # Setup
        urdf_file_path = str(
            impresources.files(robots) / "models/erlenmeyer_flask/500ml.urdf"
        )

        # Convert the URDF
        new_urdf_path = drakeify_my_urdf(
            urdf_file_path,
            overwrite_old_logs=True,
            log_file_name="drakeify-my-urdf1.log",
            # For you (yes, you!): Comment out the line below, to see what the default collision mesh looks like
            collision_mesh_replacement_strategy=MeshReplacementStrategy.kWithConvexDecomposition,
        )

In this example, we specify the option ``collision_mesh_replacement_strategy`` to use convex decomposition when creating collision meshes for the converted URDF file.
This is important when trying to create URDFs for objects that are non-convex in shape. 
In case you did not know, most simulators will replace a single body with a non-convex shape WITH ITS CONVEX HULL during collision checking.
If you want to have more accurate collision checking, then using convex decomposition is a great way to achieve that!
This often requires breaking up your single non-convex body into multiple convex bodies, which is what convex decomposition flag does for you here.

Again, examples of this use case can be found in the :code:`examples/conversion` directory of the repository.

Replacing Colors
----------------

You can also give every visual element in the converted URDF the same color by passing ``replace_colors_with``
to :py:func:`~brom_drake.file_manipulation.urdf.drakeify.drakeify_my_urdf`.
The value must be an RGBA list of exactly four numbers:

.. code-block:: python

    new_urdf_path = drakeify_my_urdf(
        urdf_file_path,
        overwrite_old_logs=True,
        log_file_name="drakeify-my-urdf1.log",
        replace_colors_with=[1.0, 0.5, 0.2, 0.1],
    )

Every ``<material>`` in the converted file then contains ``<color rgba="1.0 0.5 0.2 0.1"/>``.
Visual elements that had no material receive a new one, and any existing color is overwritten.
If ``replace_colors_with`` is ``None`` (the default), colors are left unchanged.
A list that does not contain exactly four values raises a ``ValueError`` when the conversion runs.

Where the Output Goes
---------------------

:py:func:`~brom_drake.file_manipulation.urdf.drakeify.drakeify_my_urdf` returns the path of the new file.
By default, for an input named ``ur10e.urdf``, the converted file is written to ``brom/models/ur10e/ur10e.drake.urdf``,
where ``brom/models`` is relative to the directory the program is run from.
If the ``BROM_DIR`` environment variable is set to a non-empty value, the file is written under ``$BROM_DIR/models`` instead.
The log file (``log_file_name``) is written to the same directory as the converted URDF.
Rerunning on the same URDF rewrites the converted file at that location, but does not delete other files already in the model directory.

The log file is appended to by default, so repeated conversions accumulate in one log.
Pass ``overwrite_old_logs=True`` to truncate the log at the start of each conversion.
Avoid this when another conversion shares the same log path.

Existing files for the target model, for other models, and directly under ``brom/models`` are all preserved
(individual output files, such as the converted URDF, can still be overwritten by a new conversion).
To remove one model's directory explicitly, call ``clean_up_models_dir()`` on the converter's ``file_manager``
(a :py:class:`~brom_drake.file_manipulation.urdf.drake_ready_urdf_converter.converter.DrakeReadyURDFConverter` attribute),
and only when nothing else is using that directory.

Choosing a Collision Mesh Strategy
----------------------------------

The ``collision_mesh_replacement_strategy`` argument of
:py:func:`~brom_drake.file_manipulation.urdf.drakeify.drakeify_my_urdf` takes a
:py:class:`~brom_drake.file_manipulation.urdf.drake_ready_urdf_converter.config.MeshReplacementStrategy`.
For collision elements, the converter supports three of its values:

- ``kWithObj`` (the default): each collision mesh is converted to an OBJ file and the element keeps a single ``<mesh>`` geometry.
- ``kWithMinimalEnclosingCylinder``: the collision element's mesh is replaced by one ``<cylinder>`` that encloses it,
  with the ``<origin>`` updated to position the cylinder. The result is a coarse approximation, but it is cheap to check for collisions.
- ``kWithConvexDecomposition``: the mesh is split into several convex parts. Each part is saved as
  ``meshes/<mesh name>/<mesh name>_part_<i>.obj`` next to the converted URDF and becomes its own ``<collision>`` element.
  A collision element that contains no mesh is copied unchanged.

``kDoNotReplace`` is not supported for collision elements: passing it raises a ``ValueError`` when the conversion runs.

Transmissions and a Custom Output Path
--------------------------------------

:py:func:`~brom_drake.file_manipulation.urdf.drakeify.drakeify_my_urdf` does not expose every conversion option.
The remaining ones are fields of
:py:class:`~brom_drake.file_manipulation.urdf.drake_ready_urdf_converter.config.DrakeReadyURDFConverterConfig`,
which you pass to :py:class:`~brom_drake.file_manipulation.urdf.drake_ready_urdf_converter.converter.DrakeReadyURDFConverter`
directly:

.. code-block:: python

    from brom_drake.file_manipulation.urdf.drake_ready_urdf_converter.config import (
        DrakeReadyURDFConverterConfig,
    )
    from brom_drake.file_manipulation.urdf.drake_ready_urdf_converter.converter import (
        DrakeReadyURDFConverter,
    )

    config = DrakeReadyURDFConverterConfig(
        output_urdf_file_path="./brom/resources/my_robot.urdf",
        add_missing_actuators=False,
    )
    new_urdf_path = DrakeReadyURDFConverter(urdf_file_path, config=config).convert_urdf()

- ``add_missing_actuators`` (default ``True``): every joint whose ``type`` is present and is not ``fixed`` is treated as actuated.
  If the URDF has no ``<transmission>`` for such a joint, the converter appends a ``SimpleTransmission`` for it.
  Joints that already have a transmission are left alone. Set this to ``False`` to add no transmissions.
- ``output_urdf_file_path`` (default ``None``): where the converted URDF is written.
  When it is ``None``, the file goes to the default location described in "Where the Output Goes" above.
  The log file is written to the directory that contains the converted URDF.
- Visual meshes are always converted to OBJ files (``MeshReplacementStrategies.visual_meshes`` defaults to ``kWithObj``,
  the only value the converter accepts for visual meshes). Any other value raises a ``ValueError`` when the conversion reaches a visual mesh.
