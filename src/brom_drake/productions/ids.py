from enum import Enum, unique


@unique
class ProductionID(Enum):
    """
    **Description**

    A unique ID assigned to each production type.
    """

    #: Undefined Production ID (Used to Detect Errors in Production Construction)
    kNotDefined = "NotDefined"

    #: Show Me This Model Production
    kShowMeThisModel = "ShowMeThisModel"

    #: Shelf Planning 1 Production, a simple kinematic motion planning task
    kShelfPlanning1 = "ShelfPlanning1"

    #: Chem Lab Planning 1 Production, a simple kinematic motion planning task
    kChemLab1 = "ChemLab-Planning1"

    #: Chem Lab Planning 2 Production, a more complex dynamic motion planning task
    kChemLab2 = "ChemLab-Planning2"

    #: Cornell Tech 1 Production, a dynamic motion planning task for a Kinova Gen3 arm on a robot cart
    kCornellTech1 = "CornellTech1"

    """
    Chem Lab 3, a Pick and Place task in the Chem Lab environment

    .. warning::
        
        This production is currently not functional due to issues with the Chem Lab environment model
    """
    kChemLab3 = "ChemLab-Planning3"

    #: Demonstrate Static Grasp, visualizes a static scene of the gripper in a grasping pose with an object
    #: Useful for debugging grasp poses
    kDemonstrateStaticGrasp = "Demonstrate-StaticGrasp"

    #: Attempt Grasp with Puppeteer, uses the Puppeteer system to attempt a grasp
    #: on a free object that is lying on a movable floor
    kAttemptGraspWithPuppeteer = "Attempt-Grasp-WithPuppeteer"

    #: Attempt Grasp with Static Wrist, attempts a grasp with a static wrist pose
    #: on a free object that is lying on a movable floor
    kAttemptGraspWithStaticWrist = "Attempt-Grasp-WithStaticWrist"

    #: Grasp Selection 1, a copy of Attempt Grasp with Puppeteer that serves as the
    #: starting point for grasp selection productions
    kGraspSelection1 = "GraspSelection1"

    #: Warehouse Logistics 1, a pick-and-place task in a warehouse cell where the
    #: arm (UR10e or Kinova Gen3) is chosen when the production is constructed
    kWarehouseLogistics1 = "WarehouseLogistics1"
    #: Humanoid Tabletop 1, a pick-and-place task where a Unitree G1 humanoid,
    #: standing at a table, moves a can with its right hand
    kHumanoidTabletop1 = "HumanoidTabletop1"
    #: Humanoid Tote Sort 1, a Unitree G1 humanoid at a work cart in a warehouse
    #: moves a part from a pick tote to a place tote with its right hand
    kHumanoidToteSort1 = "HumanoidToteSort1"

    #: Circle Calibration 1, an arm's wrist follows a circle, driven by a performer of
    #: the JointTrajectoryTracker role (the arm: Trossen WidowX AI or UFACTORY 850)
    kCircleCalibration1 = "CircleCalibration1"

    #: Corner Tracking 1, a UFACTORY 850's wrist follows a rounded rectangle at process
    #: speed, then holds still, driven by a performer of the JointTrajectoryTracker role
    kCornerTracking1 = "CornerTracking1"

    #: Cornell Tech 2, CornellTech1's workcell with an obstacle, driven by an online
    #: motion planner and a joint trajectory tracker (two roles)
    kCornellTech2 = "CornellTech2"
