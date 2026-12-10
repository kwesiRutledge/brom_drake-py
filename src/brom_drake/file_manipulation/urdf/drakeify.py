"""
convenience.py
Description:

    This file contains a couple of convenience functions that are useful for the user of the URDF conversion
    feature.
"""

from typing import List, Union
from pathlib import Path

# Internal Imports
from .drake_ready_urdf_converter.converter import DrakeReadyURDFConverter
from brom_drake.file_manipulation.urdf.drake_ready_urdf_converter.config import (
    MeshReplacementStrategy,
    MeshReplacementStrategies,
    DrakeReadyURDFConverterConfig,
)


def drakeify_my_urdf(
    urdf_file_path: Union[str, Path],
    overwrite_old_logs: bool = False,
    overwrite_old_models: bool = False,
    log_file_name: str = "conversion.log",
    collision_mesh_replacement_strategy: MeshReplacementStrategy = MeshReplacementStrategy.kWithObj,
    replace_colors_with: Union[None, List[float]] = None,
) -> Path:
    """
    *Description*

    This function provides a convenience function for the user to convert a URDF file
    into a "Drake-ready" URDF file.

    *Parameters*

    urdf_file_path: str
        A string representing the path to the URDF file that you would like to convert.

    overwrite_old_models: bool (optional)
        Retained for compatibility; it has no effect, whether True or False.
        Existing model directories and files are never deleted, although an
        individual output file (such as the converted URDF) can still be
        overwritten by a new conversion.
        Default is False.

    overwrite_old_logs: bool (optional)
        If True, the log file is truncated at the start of the conversion.
        If False, new messages are appended to the existing log file.
        Default is False.

    log_file_name: str (optional)
        A string representing the name of the log file.
        Default is "conversion.log".

    collision_mesh_replacement_strategy: MeshReplacementStrategy (optional)
        An enum representing the strategy for replacing collision meshes.
        Default is MeshReplacementStrategy.kWithObj.

    replace_colors_with: List[float] (optional)
        An RGBA color (exactly four values) that replaces the color of every
        visual element's material in the converted URDF. Visual elements without
        a material get a new one. If None, colors are left unchanged.
        A list of any other length causes a ValueError during conversion.
        Default is None.

    *Returns*

    Path
        The path to the newly converted URDF file.
    """
    # Input Processing
    if not isinstance(urdf_file_path, str) and not isinstance(urdf_file_path, Path):
        raise ValueError(
            f"urdf_file_path must be of type str or Path; received {urdf_file_path} of type {type(urdf_file_path)}."
        )

    if isinstance(urdf_file_path, str):
        urdf_file_path = Path(urdf_file_path)

    # Create config for converter
    config = DrakeReadyURDFConverterConfig(
        overwrite_old_logs=overwrite_old_logs,
        overwrite_old_models=overwrite_old_models,
        log_file_name=log_file_name,
        mesh_replacement_strategies=MeshReplacementStrategies(
            collision_meshes=collision_mesh_replacement_strategy,
        ),
        replace_colors_with=replace_colors_with,
    )

    # Use converter
    converter = DrakeReadyURDFConverter(
        urdf_file_path,
        config=config,
    )

    # Convert the URDF
    new_urdf_path = converter.convert_urdf()

    return new_urdf_path
