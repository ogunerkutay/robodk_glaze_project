"""Import the two-conveyor glazing cell into the active RoboDK station.

No RoboDK station is saved. Conveyor.STEP is imported twice as source and
outfeed equipment, with a station-only placement that puts both conveyor feet
on the same Z=0 floor plane as the KR20 robot base.
"""

from pathlib import Path
import json
from math import sqrt

from robodk import robolink
from robodk.robomath import pi, rotx, transl


ROOT = Path(__file__).resolve().parent
PARTS = ROOT / "assets"
CONVEYOR_STEP = ROOT / "reference" / "Conveyor.STEP"
ROBOT_STATION = ROOT / "station" / "RoboDK Project-Station KUKA KR 20 R1810.rdk"

# Raw STEP placement data. The bottom of Conveyor.STEP is Z=807.778 mm and
# the belt face is at Z=1622.664 mm, so these shifts establish Z=0 as floor.
CONVEYOR_TOP = (1493.481, 1215.442, 1622.664)
INFEED_SHIFT = (-400.0, -3477.442, -807.778)
OUTFEED_SHIFT = (-400.0, 1034.558, -807.778)
INFEED_TOP_WORLD = tuple(a + b for a, b in zip(CONVEYOR_TOP, INFEED_SHIFT))
OUTFEED_TOP_WORLD = tuple(a + b for a, b in zip(CONVEYOR_TOP, OUTFEED_SHIFT))

# Match the raised lanes and reversed cups built by build_glazing_cell.py.
BELT_WIDTH = 30.0
BELT_BOTTOM_Z = 5.0
BELT_HEIGHT = 24.0
BELT_TOP_Z = BELT_BOTTOM_Z + BELT_HEIGHT
CUP_RADIUS = 48.0
SUPPORT_INNER_X = 30.0 - BELT_WIDTH / 2
CUP_CENTER_Z = BELT_TOP_Z + sqrt(CUP_RADIUS**2 - SUPPORT_INNER_X**2)
CUP_LENGTH = 110.0
HORIZONTAL_TCP_CUP_OFFSET = 56.0
CUP_CENTERS_X = (-180.0, 0.0, 180.0)
CUP_START_Y = 1350.0
INPUT_FEED_DISTANCE = 240.0
OUTFEED_CUP_CENTER_Y = -1530.0
OUTFEED_RIM_CLEARANCE = 2.0
OUTFEED_CUP_CENTER_Z = BELT_TOP_Z + OUTFEED_RIM_CLEARANCE + CUP_LENGTH / 2

MARKER_COUNT = 8
MARKER_LENGTH = 100.0
MARKER_SPAN = 3300.0 - MARKER_LENGTH
MARKER_MIN_Y = -3300.0 / 2 + MARKER_LENGTH / 2
MARKER_PITCH = MARKER_SPAN / MARKER_COUNT

HOOK_TCP_DEPTH = 205.0
GRIPPER_FRAME_POSE = transl(0, 0, -HOOK_TCP_DEPTH) * rotx(pi)
# The rear pusher stays parallel with the cup axis. It retracts 60 mm in +Y
# and then moves straight along -Y to contact the closed cup bottoms.
REAR_PUSHER_CLOSED_POSE = transl(0, 155, -261)
REAR_PUSHER_OPEN_POSE = transl(0, 215, -261)

INFEED_PICK_LOCAL = (
    0.0,
    CUP_START_Y + INPUT_FEED_DISTANCE,
    CUP_CENTER_Z + HORIZONTAL_TCP_CUP_OFFSET,
)
INFEED_APPROACH_LOCAL = (
    INFEED_PICK_LOCAL[0],
    INFEED_PICK_LOCAL[1],
    INFEED_PICK_LOCAL[2] + 160.0,
)
# With the bottom-up drain orientation, the cup centre is 56 mm forward of
# the TCP. The mouth/rim then rests 2 mm over the raised 29 mm lane top.
OUTFEED_PLACE_LOCAL = (
    0.0,
    OUTFEED_CUP_CENTER_Y - HORIZONTAL_TCP_CUP_OFFSET,
    OUTFEED_CUP_CENTER_Z,
)
OUTFEED_APPROACH_LOCAL = (
    OUTFEED_PLACE_LOCAL[0],
    OUTFEED_PLACE_LOCAL[1],
    OUTFEED_PLACE_LOCAL[2] + 160.0,
)
# Do not lift the tool vertically after releasing mouth-down cups: the front
# forks could catch the cup rims. Retreat horizontally back toward the tank
# first, at the same Z and orientation, then use a joint move home.
OUTFEED_RETREAT_LOCAL = (
    OUTFEED_PLACE_LOCAL[0],
    OUTFEED_PLACE_LOCAL[1] - 180.0,
    OUTFEED_PLACE_LOCAL[2],
)
BATH_APPROACH_WORLD = (1093.481, 0.0, 1120.0)
# The cup body is now substantially submerged below the Z=540 glaze surface,
# while the gripper remains above the tank rim.
BATH_DIP_WORLD = (1093.481, 0.0, 560.0)
# A six-segment scoop makes the drain turn a smooth rolling motion instead of
# three visible 30-degree pivots.
DRAIN_TILT_15_WORLD = (1093.481, 12.5, 1155.0)
DRAIN_TILT_30_WORLD = (1093.481, 25.0, 1190.0)
DRAIN_TILT_45_WORLD = (1093.481, 35.0, 1205.0)
DRAIN_TILT_60_WORLD = (1093.481, 45.0, 1220.0)
DRAIN_TILT_75_WORLD = (1093.481, 55.0, 1230.0)
DRAIN_BOTTOM_UP_WORLD = (1093.481, 65.0, 1240.0)


def require(value, description):
    if not value.Valid():
        raise RuntimeError("Could not create or find " + description)
    return value


def existing(name, item_type):
    return RDK.Item(name, item_type)


def delete_if_present(name, item_type):
    value = existing(name, item_type)
    if value.Valid():
        value.Delete()


def replace_object(name, filename, parent, color):
    delete_if_present(name, robolink.ITEM_TYPE_OBJECT)
    value = require(RDK.AddFile(str(filename), parent), name)
    value.setName(name)
    value.setColor(color)
    return value


def pose_rows(pose):
    """Return a JSON-safe copy of RoboDK's complete 4-by-4 pose matrix."""
    return [list(row) for row in pose.rows]


def add_frame(name, parent, pose):
    delete_if_present(name, robolink.ITEM_TYPE_FRAME)
    value = require(RDK.AddFrame(name, parent), name)
    if parent:
        value.setParent(parent)
    value.setPose(pose)
    value.setVisible(False)
    return value


def replace_target(name, parent, robot, pose):
    delete_if_present(name, robolink.ITEM_TYPE_TARGET)
    value = require(RDK.AddTarget(name, parent, robot), name)
    value.setAsCartesianTarget()
    value.setPose(pose)
    # The targets remain usable in the tree but do not clutter the 3D view.
    value.setVisible(False)
    return value


def add_conveyor(name, shift):
    value = require(RDK.AddFile(str(CONVEYOR_STEP)), name)
    value.setName(name)
    value.setPose(transl(*shift))
    return value


def add_belt_markers(prefix, parent):
    for index in range(MARKER_COUNT):
        marker = replace_object(
            f"{prefix}BeltFlightMarker_{index:02d}",
            PARTS / "BeltFlightMarker.stl",
            parent,
            [0.03, 0.18, 0.11, 1.0],
        )
        marker.setPose(transl(0, MARKER_MIN_Y + index * MARKER_PITCH, 0))


def remove_previous_layout():
    """Remove only items created by earlier revisions of this importer."""
    targets = (
        "GlazingPick",
        "GlazingPickApproach",
        "GlazingInfeedPick",
        "GlazingInfeedApproach",
        "GlazingBathDip",
        "GlazingBathApproach",
        "GlazingDrainTilt15",
        "GlazingDrainTilt30",
        "GlazingDrainTilt45",
        "GlazingDrainTilt60",
        "GlazingDrainTilt75",
        "GlazingDrainBottomUp",
        "GlazingOutfeedPlace",
        "GlazingOutfeedApproach",
        "GlazingOutfeedRetreat",
    )
    for name in targets:
        delete_if_present(name, robolink.ITEM_TYPE_TARGET)

    for name in ("GlazingCell",):
        delete_if_present(name, robolink.ITEM_TYPE_PROGRAM_PYTHON)

    for name in (
        "GlazingBeltMotion",
        "GlazingConveyorFrame",
        "GlazingInfeedBeltMotion",
        "GlazingInfeedFrame",
        "GlazingOutfeedBeltMotion",
        "GlazingOutfeedFrame",
        "GlazingInfeedCupCarrier",
        "GlazingOutfeedCupCarrier",
        "GlazingWorkFrame",
        "TripleCupGripperFrame",
        "TripleCupBottomClampPivot",
        "TripleCupRearPusherSlide",
    ):
        delete_if_present(name, robolink.ITEM_TYPE_FRAME)

    for name in (
        "SixDrivenBeltStrips",
        "InfeedSixDrivenBeltStrips",
        "OutfeedSixDrivenBeltStrips",
        "GlazingCup_1",
        "GlazingCup_2",
        "GlazingCup_3",
        "GlazingTank",
        "GlazingBath",
        "GlazingConveyor",
        "GlazingInfeedConveyor",
        "GlazingOutfeedConveyor",
        "TripleCupHookRack_Visual",
        "TripleCupExternalGripperFixed",
        "TripleCupBottomSupport",
        "TripleCupRearPusher",
    ):
        delete_if_present(name, robolink.ITEM_TYPE_OBJECT)

    for prefix in ("Infeed", "Outfeed"):
        for index in range(MARKER_COUNT):
            delete_if_present(f"{prefix}BeltFlightMarker_{index:02d}", robolink.ITEM_TYPE_OBJECT)

    # Both tool names were created by earlier revisions of this importer.
    for name in ("TripleCupHookRack", "TripleCupExternalGripper"):
        delete_if_present(name, robolink.ITEM_TYPE_TOOL)


RDK = robolink.Robolink(args="-NOSPLASH")
robot = RDK.Item("", robolink.ITEM_TYPE_ROBOT)
if not robot.Valid():
    require(RDK.AddFile(str(ROBOT_STATION)), "KR20 RoboDK station")
    robot = require(RDK.Item("", robolink.ITEM_TYPE_ROBOT), "KR20 robot")

RDK.Render(False)
remove_previous_layout()

infeed_conveyor = add_conveyor("GlazingInfeedConveyor", INFEED_SHIFT)
outfeed_conveyor = add_conveyor("GlazingOutfeedConveyor", OUTFEED_SHIFT)
# Keep product frames at explicit station coordinates. Imported STEP roots can
# retain transient local transforms when a station is rebuilt repeatedly.
infeed_frame = add_frame("GlazingInfeedFrame", 0, transl(*INFEED_TOP_WORLD))
outfeed_frame = add_frame("GlazingOutfeedFrame", 0, transl(*OUTFEED_TOP_WORLD))
work_frame = add_frame("GlazingWorkFrame", 0, transl(0, 0, 0))
infeed_carrier = add_frame("GlazingInfeedCupCarrier", infeed_frame, transl(0, 0, 0))
outfeed_carrier = add_frame("GlazingOutfeedCupCarrier", outfeed_frame, transl(0, 0, 0))

replace_object(
    "InfeedSixDrivenBeltStrips",
    PARTS / "SixDrivenBeltStrips.stl",
    infeed_frame,
    [0.08, 0.36, 0.24, 1.0],
)
replace_object(
    "OutfeedSixDrivenBeltStrips",
    PARTS / "SixDrivenBeltStrips.stl",
    outfeed_frame,
    [0.08, 0.36, 0.24, 1.0],
)
add_belt_markers("Infeed", infeed_frame)
add_belt_markers("Outfeed", outfeed_frame)
replace_object("GlazingTank", PARTS / "GlazingTank.stl", work_frame, [0.25, 0.29, 0.31, 1.0])
replace_object("GlazingBath", PARTS / "GlazingBath.stl", work_frame, [0.08, 0.33, 0.47, 0.92])

cup_poses = {}
for number, cup_x in enumerate(CUP_CENTERS_X, start=1):
    name = f"GlazingCup_{number}"
    cup = replace_object(name, PARTS / f"{name}.stl", infeed_carrier, [0.91, 0.87, 0.76, 1.0])
    cup.setPose(transl(cup_x, CUP_START_Y, CUP_CENTER_Z))
    cup_poses[name] = pose_rows(cup.Pose())
RDK.setParam("GlazingCellInfeedCupLocalPoses", json.dumps(cup_poses))
RDK.setParam("GlazingCellInfeedMarkerPhase", "0")
RDK.setParam("GlazingCellOutfeedMarkerPhase", "0")

tool = require(
    robot.AddTool(transl(0, 0, HOOK_TCP_DEPTH), "TripleCupExternalGripper"),
    "TripleCupExternalGripper",
)
gripper_frame = add_frame("TripleCupGripperFrame", tool, GRIPPER_FRAME_POSE)
rear_pusher_slide = add_frame(
    "TripleCupRearPusherSlide",
    gripper_frame,
    REAR_PUSHER_OPEN_POSE,
)
replace_object(
    "TripleCupExternalGripperFixed",
    PARTS / "TripleCupExternalGripperFixed.stl",
    gripper_frame,
    [0.68, 0.70, 0.73, 1.0],
)
replace_object(
    "TripleCupRearPusher",
    PARTS / "TripleCupRearPusher.stl",
    rear_pusher_slide,
    [0.35, 0.39, 0.43, 1.0],
)
robot.setPoseTool(tool)

replace_target("GlazingInfeedApproach", infeed_frame, robot, transl(*INFEED_APPROACH_LOCAL) * rotx(pi))
replace_target("GlazingInfeedPick", infeed_frame, robot, transl(*INFEED_PICK_LOCAL) * rotx(pi))
replace_target("GlazingBathApproach", work_frame, robot, transl(*BATH_APPROACH_WORLD) * rotx(pi))
replace_target("GlazingBathDip", work_frame, robot, transl(*BATH_DIP_WORLD) * rotx(pi))
replace_target(
    "GlazingDrainTilt15",
    work_frame,
    robot,
    transl(*DRAIN_TILT_15_WORLD) * rotx(-11.0 * pi / 12.0),
)
replace_target(
    "GlazingDrainTilt30",
    work_frame,
    robot,
    transl(*DRAIN_TILT_30_WORLD) * rotx(-5.0 * pi / 6.0),
)
replace_target(
    "GlazingDrainTilt45",
    work_frame,
    robot,
    transl(*DRAIN_TILT_45_WORLD) * rotx(-3.0 * pi / 4.0),
)
replace_target(
    "GlazingDrainTilt60",
    work_frame,
    robot,
    transl(*DRAIN_TILT_60_WORLD) * rotx(-2.0 * pi / 3.0),
)
replace_target(
    "GlazingDrainTilt75",
    work_frame,
    robot,
    transl(*DRAIN_TILT_75_WORLD) * rotx(-7.0 * pi / 12.0),
)
replace_target(
    "GlazingDrainBottomUp",
    work_frame,
    robot,
    transl(*DRAIN_BOTTOM_UP_WORLD) * rotx(-pi / 2.0),
)
replace_target(
    "GlazingOutfeedApproach",
    outfeed_frame,
    robot,
    transl(*OUTFEED_APPROACH_LOCAL) * rotx(-pi / 2.0),
)
replace_target(
    "GlazingOutfeedRetreat",
    outfeed_frame,
    robot,
    transl(*OUTFEED_RETREAT_LOCAL) * rotx(-pi / 2.0),
)
replace_target(
    "GlazingOutfeedPlace",
    outfeed_frame,
    robot,
    transl(*OUTFEED_PLACE_LOCAL) * rotx(-pi / 2.0),
)

# Reassert these after replacing the targets. RoboDK can retain a transient
# station-relative transform when an identically named frame was just removed.
infeed_frame.setPose(transl(*INFEED_TOP_WORLD))
outfeed_frame.setPose(transl(*OUTFEED_TOP_WORLD))

program = require(RDK.AddFile(str(ROOT / "GlazingCell.py")), "GlazingCell Python program")
program.setName("GlazingCell")
program.setVisible(False)

robot.setJoints([0, -90, 90, 0, 0, 0])
RDK.Render(True)
print("Imported raised static belt lanes and cup carriers without saving. Run GlazingCell for the full cycle.")
