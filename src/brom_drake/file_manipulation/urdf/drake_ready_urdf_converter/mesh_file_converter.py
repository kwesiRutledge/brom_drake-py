import hashlib
import logging
import os
from pathlib import Path
from typing import Tuple
import xml.etree.ElementTree as ET

import trimesh

try:
    from ament_index_python.packages import get_package_share_directory

    _AMENT_INDEX_AVAILABLE = True
except ImportError:
    _AMENT_INDEX_AVAILABLE = False

# Internal imports
from brom_drake.file_manipulation.urdf.drake_ready_urdf_converter.util import (
    URDF_CONVERSION_LOG_LEVEL_NAME,
)


class MeshFileConverter:
    """
    **Description**

    This class will convert a mesh file to a different format using
    the trimesh library.

    **Parameters**

    mesh_file_path: str
        The path to the mesh file that we want to convert.
        This path should be given RELATIVE to the URDF that we are converting.

    urdf_dir: Path
        The directory where the URDF file is located.

    new_urdf_dir: Path
        The directory where the new URDF file will be saved.

    logger: logging.Logger
        The logger to use for logging messages.
    """

    def __init__(
        self,
        mesh_file_path: str,
        urdf_dir: Path,
        new_urdf_dir: Path,
        logger: logging.Logger,
    ):
        """
        **Description**

        This class will convert a mesh file to a different format.

        **Parameters**

        mesh_file_path: str
            The path to the mesh file that we want to convert.
            This path should be given RELATIVE to the URDF that we are converting.

        urdf_dir: Path
            The directory where the URDF file is located.

        new_urdf_dir: Path
            The directory where the new URDF file will be saved.

        logger: logging.Logger
            The logger to use for logging messages.
        """
        # Input Processing

        # Setup
        self.mesh_file = mesh_file_path
        self.urdf_dir = urdf_dir
        self.new_urdf_dir = new_urdf_dir
        self.logger = logger

    def convert(
        self,
        output_file_path: Path = None,
    ):
        # Setup
        if output_file_path is None:
            output_file_path = self.define_output_path(output_file_path)

        # Use trimesh to convert
        # print(f"urdf_dir: {self.urdf_dir}")
        # print(f"true_path: {self.true_mesh_file_path()}")
        # print(
        #     str(self.urdf_dir / self.true_mesh_file_path())
        # )
        mesh = trimesh.load_mesh(str(self.urdf_dir / self.true_mesh_file_path()))

        os.makedirs(self.define_output_path(output_file_path).parent, exist_ok=True)
        export_kwargs = {}
        if self.define_output_path(output_file_path).suffix.lower() == ".obj":
            # Always write vertex normals: Drake's VTK renderer (used by cameras)
            # rejects OBJ files without them.
            export_kwargs["include_normals"] = True
        mesh.export(self.define_output_path(output_file_path), **export_kwargs)

        # Define the relative output path
        return self.define_output_path(output_file_path)

    @property
    def output_mesh_directory(self) -> Path:
        new_urdf_dir = self.new_urdf_dir
        return new_urdf_dir

    def define_output_path(self, output_mesh_file: Path = None) -> Path:
        """
        **Description**

        This function will define the output path for the CONVERTED mesh file.

        **Parameters**

        output_mesh_file: Path
            The output path for the mesh file.

        **Returns**

        converted_mesh_file_path: Path
            The output path for the converted mesh file.
            This should be the same as the input mesh file, if given.
        """
        # Input Processing
        if output_mesh_file is not None:
            return output_mesh_file

        # Setup
        mesh_file_name = self.mesh_file

        # Check to see if the file type is supported
        for suffix in self.supported_suffixes:
            if suffix in str(mesh_file_name):
                # Strip off all parts of the file that might contain:
                # - The package name
                # - "../"
                # - "./"
                clean_mesh_file_name = str(mesh_file_name)
                if "package://" in clean_mesh_file_name:
                    clean_mesh_file_name = clean_mesh_file_name.replace(
                        "package://", ""
                    )
                    clean_mesh_file_name = clean_mesh_file_name[
                        clean_mesh_file_name.find("/") + 1 :
                    ]
                elif "file://" in clean_mesh_file_name:
                    clean_mesh_file_name = clean_mesh_file_name.replace("file://", "")
                    if os.path.isabs(clean_mesh_file_name):
                        # If path is absolute, save the new mesh file in a folder
                        # named after a hash of the source folder, so that meshes
                        # with the same name in different folders (e.g.,
                        # visual/base.stl and collision/base.stl) stay apart.
                        source_path = Path(clean_mesh_file_name)
                        folder = hashlib.sha256(
                            str(source_path.parent).encode()
                        ).hexdigest()[:8]
                        clean_mesh_file_name = f"{folder}/{source_path.name}"
                    else:
                        clean_mesh_file_name = clean_mesh_file_name[
                            clean_mesh_file_name.find("/") + 1 :
                        ]

                clean_mesh_file_name = clean_mesh_file_name.replace("../", "")
                clean_mesh_file_name = clean_mesh_file_name.replace("./", "")

                # If we pass this point, then we know that the file type is supported
                # Clean all parts of the file name that are not the name
                output_mesh_file = clean_mesh_file_name.replace(suffix, ".obj")

                # Prepend a models directory to the path
                return self.output_mesh_directory / output_mesh_file

        # If we pass this point, then we know that the file type is not supported
        raise ValueError(
            f"File type {mesh_file_name} is not supported by this function!\n"
            + f"Make sure that the file type is one of the following: {self.supported_suffixes}"
        )

    def find_file_path_in_package(
        self,
        max_depth: int = 10,
    ) -> Path:
        """
        Description
        -----------
        This method will find the file path in the package.

        :param max_depth: The maximum depth to search for the package directory.
        :return:
        """

        # Setup
        mesh_file_name = self.mesh_file

        # Extract the package name and the package directory from mesh file name
        package_dir, package_name = self.find_package_directory_including_mesh(
            max_depth=max_depth
        )

        # Create the output file path from what we now know
        return package_dir / Path(
            mesh_file_name.replace(f"package://{package_name}/", "")
        )

    def find_package_directory_including_mesh(
        self,
        max_depth: int = 10,
    ) -> Tuple[Path, str]:
        # If ament_index_python is available (ROS 2 environment), use it directly.
        if _AMENT_INDEX_AVAILABLE:
            # Extract the package name from "package://pkg_name/..."
            package_name = self.mesh_file.split("/")[2]
            package_dir = Path(get_package_share_directory(package_name))
            self.logger.info(
                f"[MeshFileConverter] Resolved package '{package_name}' via ament index at {package_dir}."
            )
            return package_dir, package_name

        # Fallback: walk up the directory tree looking for package.xml.
        original_urdf_dir = Path(self.urdf_dir)

        package_found = False
        candidate_path = original_urdf_dir
        search_depth = 1
        while not package_found:
            if (candidate_path / "package.xml").exists():
                self.logger.info(
                    f"[MeshFileConverter] Found package path at {candidate_path}."
                )
                package_found = True
            else:
                candidate_path = candidate_path.parent
                search_depth += 1

            if search_depth > max_depth:
                raise ValueError(
                    f"Could not find package path for file {original_urdf_dir} after searching {max_depth} directories."
                )

        # Should now have found the package directory
        package_dir = candidate_path

        # Open the package.xml file and find the name of the package
        package_xml = ET.ElementTree(file=package_dir / "package.xml")
        package_root = package_xml.getroot()
        package_name = package_root.find("name").text

        return package_dir, package_name

    def mesh_file_path_is_relative(self):
        """
        Description:
            This function will check if the mesh file path is relative.
        """
        # Algorithm
        mesh_file = self.mesh_file

        # Ignore this if the mesh file contains a package prefix
        if mesh_file.startswith("package:"):
            return False

        # Handle file:// URIs by checking whether the URI payload is absolute.
        if mesh_file.startswith("file://"):
            mesh_file = mesh_file.replace("file://", "")
            return not os.path.isabs(mesh_file)

        # Treat any non-package, non-absolute path (including ../...) as relative.
        return not os.path.isabs(mesh_file)

        # raise FileNotFoundError(
        #     f"File {complete_file_path} does not exist in directory {os.getcwd()}!"
        # )

    @property
    def supported_suffixes(self):
        return [".stl", ".dae", ".DAE", ".STL", ".obj", ".OBJ", ".ply", ".PLY"]

    def true_mesh_file_path(self, max_depth: int = 10) -> Path:
        """
        Description
        -----------
        This function will return the true mesh file path.
        """
        # Algorithm
        if self.mesh_file.startswith("package:"):
            return self.find_file_path_in_package(max_depth=max_depth)
        elif self.mesh_file_path_is_relative():
            mesh_file = self.mesh_file.replace("file://", "")
            return Path(mesh_file)
        elif os.path.isabs(self.mesh_file.replace("file://", "")):
            return Path(self.mesh_file.replace("file://", ""))
        else:
            raise ValueError(
                f"Mesh file path {self.mesh_file} is not supported by this function!\n"
                + 'Make sure that the "filename" attribute contains a relative path (e.g., starts with "./")\n'
                ' or a package path (i.e., starts with "package:").'
            )
