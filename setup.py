from setuptools import find_packages, setup
import codecs
import os

if __name__ == "__main__":
    here = os.path.abspath(os.path.dirname(__file__))

    with codecs.open(os.path.join(here, "README.md"), encoding="utf-8") as f:
        long_description = "\n" + f.read()

    setup(
        name="brom_drake",
        version="{{VERSION_PLACEHOLDER}}",
        python_requires=">=3.14",
        author="Kwesi Rutledge",
        author_email="thesolitaryecrivain@gmail.com",
        url="https://github.com/kwesiRutledge/brom_drake-py",
        description="A set of convenient logging and testing tools for the Drake robotics toolbox.",
        long_description_content_type="text/markdown",
        long_description=long_description,
        # packages=find_packages(where='src/brom_drake'),
        include_package_data=True,
        install_requires=[
            "drake>=1.54.0",
            "meshcat",
            "matplotlib",
            "networkx",
            "numpy",
            "pycollada",
            "scipy",
            "trimesh",
            "coacd",
        ],
        extras_require={
            "test": [
                "pytest",
                "pytest-cov",
                "imageio>=2.31",
                "imageio-ffmpeg>=0.5",
            ],
            "objects": ["brom-drake-objects>=0.1.0"],
            "video": ["imageio>=2.31", "imageio-ffmpeg>=0.5"],
            "dev": ["ipdb", "typer", "black"],
            "ros2": ["ament-index-python"],
        },
        entry_points={
            "console_scripts": ["brom = brom_drake.cli:main"],
            # brom_drake's own performers, found by brom_drake.all.find_performers
            "brom_drake.performers.JointTrajectoryTracker": [
                "inverse_dynamics = brom_drake.control.arms.inverse_dynamics_tracker:create_performer",
                "position_command = brom_drake.control.arms.position_command_tracker:create_performer",
                "shaped_position_command = brom_drake.control.arms.inverse_servo_shaper:create_performer",
            ],
            "brom_drake.performers.OnlineMotionPlanner": [
                "offline_planner_adapter = brom_drake.motion_planning.systems.offline_planner_adapter:create_performer",
            ],
        },
        keywords=["drake", "robotics", "testing", "logging"],
        classifiers=[
            "Programming Language :: Python :: 3",
        ],
    )
