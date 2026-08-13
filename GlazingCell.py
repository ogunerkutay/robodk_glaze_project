"""RoboDK controller for the two-conveyor, three-mug glazing cell.

The green lanes are fixed geometry. Only the cup carriers travel; the dark
marker bands advance inside the conveyor boundaries to indicate belt rotation.
Each mug enters bottom-first, is externally clamped, dipped, tipped bottom-up
to drain, then released mouth-down onto the outfeed lanes.

GlazingCell()          Run three bounded production cycles.
GlazingCell(cycle)     Run one cycle.
GlazingCell(loop, 5)   Run five cycles, reusing the virtual cup batch.
GlazingCell(reset)     Return cups, carriers, markers, and robot home.
"""

import json
import sys
import time

from robodk import robolink
from robodk.robomath import Mat, eye, transl


CUPS = ("GlazingCup_1", "GlazingCup_2", "GlazingCup_3")
INFEED_CARRIER = "GlazingInfeedCupCarrier"
OUTFEED_CARRIER = "GlazingOutfeedCupCarrier"
TOOL = "TripleCupExternalGripper"
GRIPPER_FRAME = "TripleCupGripperFrame"
REAR_PUSHER_SLIDE = "TripleCupRearPusherSlide"
POSE_PARAM = "GlazingCellInfeedCupLocalPoses"

INFEED_APPROACH = "GlazingInfeedApproach"
INFEED_PICK = "GlazingInfeedPick"
BATH_APPROACH = "GlazingBathApproach"
BATH_DIP = "GlazingBathDip"
DRAIN_TILT_30 = "GlazingDrainTilt30"
DRAIN_TILT_15 = "GlazingDrainTilt15"
DRAIN_TILT_45 = "GlazingDrainTilt45"
DRAIN_TILT_60 = "GlazingDrainTilt60"
DRAIN_TILT_75 = "GlazingDrainTilt75"
DRAIN_BOTTOM_UP = "GlazingDrainBottomUp"
OUTFEED_PLACE = "GlazingOutfeedPlace"
OUTFEED_RETREAT = "GlazingOutfeedRetreat"
INFEED_FRAME = "GlazingInfeedFrame"
WORK_FRAME = "GlazingWorkFrame"
OUTFEED_FRAME = "GlazingOutfeedFrame"

INPUT_FEED_DISTANCE = 240.0
OUTPUT_FEED_DISTANCE = 420.0
# Keep carrier animation independent from robot speed: each 240 mm feed uses
# 60 visible poses over 0.35 s (686 mm/s), while the robot keeps a sensible
# simulation speed and does not race through its process path.
FEED_SECONDS = 0.35
MOTION_UPDATES_PER_SECOND = 172.0
SIMULATION_SPEED = 5.0
ROBOT_LINEAR_SPEED = 500.0
ROBOT_JOINT_SPEED = 90.0
ROBOT_LINEAR_ACCEL = 1200.0
ROBOT_JOINT_ACCEL = 250.0
CLAMP_SECONDS = 0.75
REAR_PUSHER_OPEN_Y = 215.0
REAR_PUSHER_CLOSED_Y = 155.0
REAR_PUSHER_Z = -261.0
DEFAULT_LOOP_COUNT = 3
MAX_LOOP_COUNT = 12
ROBOT_HOME = [0, -90, 90, 0, 0, 0]

MARKER_COUNT = 8
MARKER_LENGTH = 100.0
MARKER_SPAN = 3300.0 - MARKER_LENGTH
MARKER_MIN_Y = -3300.0 / 2 + MARKER_LENGTH / 2
MARKER_PITCH = MARKER_SPAN / MARKER_COUNT
INFEED_MARKER_PHASE = "GlazingCellInfeedMarkerPhase"
OUTFEED_MARKER_PHASE = "GlazingCellOutfeedMarkerPhase"


def item(rdk, name, item_type):
    value = rdk.Item(name, item_type)
    if not value.Valid():
        raise RuntimeError("Missing RoboDK item: " + name)
    return value


def stored_poses(rdk):
    text = rdk.getParam(POSE_PARAM)
    return json.loads(text) if text else {}


def pose_matrix(rows):
    return Mat([list(row) for row in rows])


def marker_items(rdk, prefix):
    return [
        item(rdk, f"{prefix}BeltFlightMarker_{index:02d}", robolink.ITEM_TYPE_OBJECT)
        for index in range(MARKER_COUNT)
    ]


def get_phase(rdk, phase_key):
    try:
        return float(rdk.getParam(phase_key) or 0.0)
    except (TypeError, ValueError):
        return 0.0


def set_marker_phase(rdk, markers, phase_key, phase):
    phase %= MARKER_SPAN
    for index, marker in enumerate(markers):
        y = MARKER_MIN_Y + ((index * MARKER_PITCH + phase) % MARKER_SPAN)
        marker.setPose(transl(0, y, 0))
    rdk.setParam(phase_key, str(phase))


def feed_carrier(rdk, carrier, distance, seconds, markers, phase_key):
    """Advance products and visual belt markers without moving strip geometry."""
    start = carrier.Pose()
    start_phase = get_phase(rdk, phase_key)
    steps = max(1, int(seconds * MOTION_UPDATES_PER_SECOND))
    for index in range(1, steps + 1):
        fraction = index / steps
        carrier.setPose(transl(0, distance * fraction, 0) * start)
        set_marker_phase(rdk, markers, phase_key, start_phase + distance * fraction)
        if seconds:
            time.sleep(seconds / steps)


def set_rear_pusher_y(slide, y):
    """Translate the rear crosshead horizontally along the cup axis."""
    slide.setPose(transl(0, y, REAR_PUSHER_Z))


def animate_rear_pusher(slide, start_y, end_y, seconds):
    steps = max(1, int(seconds * MOTION_UPDATES_PER_SECOND))
    for index in range(1, steps + 1):
        fraction = index / steps
        set_rear_pusher_y(slide, start_y + (end_y - start_y) * fraction)
        if seconds:
            time.sleep(seconds / steps)


def move_home(robot):
    # A joint target does not need a Cartesian reference frame. Keeping the
    # currently selected frame untouched prevents RoboDK from resetting an
    # infeed reference after a station rebuild.
    robot.MoveJ(ROBOT_HOME)


def reset(
    rdk,
    cups,
    infeed_carrier,
    outfeed_carrier,
    infeed_markers,
    outfeed_markers,
    rear_pusher_slide,
):
    infeed_carrier.setPose(eye(4))
    outfeed_carrier.setPose(eye(4))
    set_rear_pusher_y(rear_pusher_slide, REAR_PUSHER_OPEN_Y)
    set_marker_phase(rdk, infeed_markers, INFEED_MARKER_PHASE, 0.0)
    set_marker_phase(rdk, outfeed_markers, OUTFEED_MARKER_PHASE, 0.0)
    poses = stored_poses(rdk)
    for cup in cups:
        cup.setParentStatic(infeed_carrier)
        pose = poses.get(cup.Name())
        if pose:
            cup.setPose(pose_matrix(pose))


def attach(cups, gripper_frame):
    for cup in cups:
        cup.setParentStatic(gripper_frame)


def place_on_outfeed(cups, outfeed_carrier):
    """Release the already inverted batch without overwriting its final pose."""
    for cup in cups:
        cup.setParentStatic(outfeed_carrier)


def movej(robot, frame, target):
    robot.setPoseFrame(frame)
    robot.MoveJ(target.Pose())


def movel(robot, frame, target, blocking=True):
    robot.setPoseFrame(frame)
    robot.MoveL(target.Pose(), blocking=blocking)


def cycle(
    rdk,
    cups,
    infeed_carrier,
    outfeed_carrier,
    infeed_markers,
    outfeed_markers,
    rear_pusher_slide,
):
    robot = item(rdk, "", robolink.ITEM_TYPE_ROBOT)
    # These are simulation-only values and do not alter a real robot controller.
    rdk.setSimulationSpeed(SIMULATION_SPEED)
    robot.setSpeed(
        ROBOT_LINEAR_SPEED,
        ROBOT_JOINT_SPEED,
        ROBOT_LINEAR_ACCEL,
        ROBOT_JOINT_ACCEL,
    )
    # Use a rounding radius so the short drain waypoints are blended.
    robot.setRounding(18.0)
    tool = item(rdk, TOOL, robolink.ITEM_TYPE_TOOL)
    gripper_frame = item(rdk, GRIPPER_FRAME, robolink.ITEM_TYPE_FRAME)
    infeed_approach = item(rdk, INFEED_APPROACH, robolink.ITEM_TYPE_TARGET)
    infeed_pick = item(rdk, INFEED_PICK, robolink.ITEM_TYPE_TARGET)
    bath_approach = item(rdk, BATH_APPROACH, robolink.ITEM_TYPE_TARGET)
    bath_dip = item(rdk, BATH_DIP, robolink.ITEM_TYPE_TARGET)
    drain_tilt_15 = item(rdk, DRAIN_TILT_15, robolink.ITEM_TYPE_TARGET)
    drain_tilt_30 = item(rdk, DRAIN_TILT_30, robolink.ITEM_TYPE_TARGET)
    drain_tilt_45 = item(rdk, DRAIN_TILT_45, robolink.ITEM_TYPE_TARGET)
    drain_tilt_60 = item(rdk, DRAIN_TILT_60, robolink.ITEM_TYPE_TARGET)
    drain_tilt_75 = item(rdk, DRAIN_TILT_75, robolink.ITEM_TYPE_TARGET)
    drain_bottom_up = item(rdk, DRAIN_BOTTOM_UP, robolink.ITEM_TYPE_TARGET)
    outfeed_place = item(rdk, OUTFEED_PLACE, robolink.ITEM_TYPE_TARGET)
    outfeed_retreat = item(rdk, OUTFEED_RETREAT, robolink.ITEM_TYPE_TARGET)
    infeed_frame = item(rdk, INFEED_FRAME, robolink.ITEM_TYPE_FRAME)
    work_frame = item(rdk, WORK_FRAME, robolink.ITEM_TYPE_FRAME)
    outfeed_frame = item(rdk, OUTFEED_FRAME, robolink.ITEM_TYPE_FRAME)

    reset(
        rdk,
        cups,
        infeed_carrier,
        outfeed_carrier,
        infeed_markers,
        outfeed_markers,
        rear_pusher_slide,
    )
    feed_carrier(
        rdk,
        infeed_carrier,
        INPUT_FEED_DISTANCE,
        FEED_SECONDS,
        infeed_markers,
        INFEED_MARKER_PHASE,
    )

    robot.setPoseTool(tool)
    movej(robot, infeed_frame, infeed_approach)
    movel(robot, infeed_frame, infeed_pick)
    animate_rear_pusher(
        rear_pusher_slide,
        REAR_PUSHER_OPEN_Y,
        REAR_PUSHER_CLOSED_Y,
        CLAMP_SECONDS,
    )
    attach(cups, gripper_frame)
    # The carrier is empty once picked, so it may return immediately without
    # pulling any green strip mesh beyond the conveyor.
    infeed_carrier.setPose(eye(4))
    movel(robot, infeed_frame, infeed_approach)

    movej(robot, work_frame, bath_approach)
    movel(robot, work_frame, bath_dip)
    time.sleep(0.75)
    movel(robot, work_frame, bath_approach)
    # Six rounded, rising moves scoop the bath and roll the closed cup bottoms
    # upward. The open mouths point down while the excess glaze drains.
    movel(robot, work_frame, drain_tilt_15, blocking=False)
    movel(robot, work_frame, drain_tilt_30, blocking=False)
    movel(robot, work_frame, drain_tilt_45, blocking=False)
    movel(robot, work_frame, drain_tilt_60, blocking=False)
    movel(robot, work_frame, drain_tilt_75, blocking=False)
    movel(robot, work_frame, drain_bottom_up, blocking=False)
    robot.WaitMove()
    time.sleep(1.5)

    # The same horizontal-clearance target is used for both entry and exit.
    # There is intentionally no GlazingOutfeedApproach target requirement.
    movej(robot, outfeed_frame, outfeed_retreat)
    movel(robot, outfeed_frame, outfeed_place)
    place_on_outfeed(cups, outfeed_carrier)
    animate_rear_pusher(
        rear_pusher_slide,
        REAR_PUSHER_CLOSED_Y,
        REAR_PUSHER_OPEN_Y,
        CLAMP_SECONDS,
    )
    movel(robot, outfeed_frame, outfeed_retreat)
    # Once the forks have cleared the cup rims horizontally, return the robot
    # home immediately. The outfeed may continue carrying the released cups.
    move_home(robot)
    feed_carrier(
        rdk,
        outfeed_carrier,
        OUTPUT_FEED_DISTANCE,
        FEED_SECONDS,
        outfeed_markers,
        OUTFEED_MARKER_PHASE,
    )


def loop(
    rdk,
    cups,
    infeed_carrier,
    outfeed_carrier,
    infeed_markers,
    outfeed_markers,
    rear_pusher_slide,
    count,
):
    if not 1 <= count <= MAX_LOOP_COUNT:
        raise ValueError(f"Loop count must be between 1 and {MAX_LOOP_COUNT}.")
    for index in range(count):
        cycle(
            rdk,
            cups,
            infeed_carrier,
            outfeed_carrier,
            infeed_markers,
            outfeed_markers,
            rear_pusher_slide,
        )
        if index + 1 < count:
            time.sleep(0.25)


RDK = robolink.Robolink()
action = sys.argv[1].strip().lower() if len(sys.argv) > 1 else "loop"
cups = [item(RDK, name, robolink.ITEM_TYPE_OBJECT) for name in CUPS]
infeed_carrier = item(RDK, INFEED_CARRIER, robolink.ITEM_TYPE_FRAME)
outfeed_carrier = item(RDK, OUTFEED_CARRIER, robolink.ITEM_TYPE_FRAME)
infeed_markers = marker_items(RDK, "Infeed")
outfeed_markers = marker_items(RDK, "Outfeed")
rear_pusher_slide = item(RDK, REAR_PUSHER_SLIDE, robolink.ITEM_TYPE_FRAME)

if action == "loop":
    count = int(sys.argv[2]) if len(sys.argv) > 2 else DEFAULT_LOOP_COUNT
    loop(
        RDK,
        cups,
        infeed_carrier,
        outfeed_carrier,
        infeed_markers,
        outfeed_markers,
        rear_pusher_slide,
        count,
    )
elif action == "cycle":
    cycle(
        RDK,
        cups,
        infeed_carrier,
        outfeed_carrier,
        infeed_markers,
        outfeed_markers,
        rear_pusher_slide,
    )
elif action == "reset":
    reset(
        RDK,
        cups,
        infeed_carrier,
        outfeed_carrier,
        infeed_markers,
        outfeed_markers,
        rear_pusher_slide,
    )
    move_home(item(RDK, "", robolink.ITEM_TYPE_ROBOT))
elif action == "feed":
    if len(sys.argv) < 3:
        raise SystemExit("Use GlazingCell(feed, distance_mm, seconds).")
    distance = float(sys.argv[2])
    seconds = float(sys.argv[3]) if len(sys.argv) > 3 else 0.0
    feed_carrier(RDK, infeed_carrier, distance, seconds, infeed_markers, INFEED_MARKER_PHASE)
elif action == "outfeed":
    if len(sys.argv) < 3:
        raise SystemExit("Use GlazingCell(outfeed, distance_mm, seconds).")
    distance = float(sys.argv[2])
    seconds = float(sys.argv[3]) if len(sys.argv) > 3 else 0.0
    feed_carrier(RDK, outfeed_carrier, distance, seconds, outfeed_markers, OUTFEED_MARKER_PHASE)
elif action == "attach":
    attach(cups, item(RDK, GRIPPER_FRAME, robolink.ITEM_TYPE_FRAME))
elif action == "place":
    place_on_outfeed(cups, outfeed_carrier)
else:
    raise SystemExit("Use GlazingCell(), cycle, loop, reset, feed, outfeed, attach, or place; unknown action: " + action)
