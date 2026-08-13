"""Build FreeCAD assets for a two-conveyor ceramic glazing cell.

The supplied Conveyor.STEP remains untouched. This script produces a derived
FreeCAD/STEP layout with an infeed conveyor, an outfeed conveyor, and an
open-top glazing tank between them. Individual meshes are also exported for
the RoboDK simulation, including a three-point external mug gripper.
"""

from pathlib import Path
import math

import FreeCAD as App
import Import
import Mesh
import Part


ROOT = Path(__file__).resolve().parent
OUT = ROOT / "assets"
OUT.mkdir(exist_ok=True)
CONVEYOR_STEP = ROOT / "reference" / "Conveyor.STEP"

# Measurements taken directly from Conveyor.STEP, in millimetres.
# The conveyor's raw carrying face is centred at this point. Its bottom is
# Z=807.778, so both station placements use -807.778 to sit on the robot floor.
CONVEYOR_ORIGIN = App.Vector(1493.481, 1215.442, 1622.664)
INFEED_SHIFT = App.Vector(-400.0, -3477.442, -807.778)
OUTFEED_SHIFT = App.Vector(-400.0, 1034.558, -807.778)

BELT_LENGTH = 3300.0
# These are raised square-ish drive lanes. They deliberately sit above the
# STEP belt top (local Z=0) rather than occupying the same vertical space.
BELT_WIDTH = 30.0
BELT_HEIGHT = 24.0
BELT_BOTTOM_Z = 5.0
BELT_TOP_Z = BELT_BOTTOM_Z + BELT_HEIGHT
BELT_X = (-210.0, -150.0, -30.0, 30.0, 150.0, 210.0)
MARKER_LENGTH = 100.0
MARKER_WIDTH = 10.0
MARKER_HEIGHT = 2.0
MARKER_COUNT = 8
CUP_CENTERS_X = (-180.0, 0.0, 180.0)
# This is in the infeed conveyor's local frame. A 240 mm feed ends the batch
# at the robot pickup location next to the glazing tank.
CUP_START_Y = 1350.0

CUP_RADIUS = 48.0
CUP_LENGTH = 110.0
CUP_WALL = 3.0
CUP_BOTTOM = 4.0
SUPPORT_OFFSET = 30.0
SUPPORT_INNER_X = SUPPORT_OFFSET - BELT_WIDTH / 2
CUP_CENTER_Z = BELT_TOP_Z + math.sqrt(CUP_RADIUS**2 - SUPPORT_INNER_X**2)

# The RoboDK gripper frame is aligned with the world at the infeed pick. The
# cup centres are 261 mm below that frame. Two fixed forks stop the open rim;
# one linear rear pusher presses the closed bottom from the opposite side.
GRIPPER_CUP_Z = -261.0
RIM_PIN_X_OFFSET = 51.0
RIM_PIN_RADIUS = 5.5
BOTTOM_SUPPORT_RADIUS = 7.0

# The tank occupies the 1050 mm gap between the two conveyors. Its rim stays
# below the 814.886 mm conveyor top surface, so cups can be placed on either
# conveyor without intersecting it.
TANK_MIN_X = 703.0
TANK_MIN_Y = -425.0
TANK_WIDTH = 900.0
TANK_LENGTH = 850.0
TANK_HEIGHT = 780.0
TANK_WALL = 30.0
TANK_BOTTOM = 100.0
# Keep the glaze surface at Z=540 but model a real 240 mm deep bath below it,
# allowing the cup body to sink without visually passing through a thin slab.
BATH_Z = 300.0
BATH_DEPTH = 240.0


def feature(doc, name, shape, color):
    obj = doc.addObject("PartDesign::Feature", name)
    obj.Label = name
    obj.Shape = shape
    if obj.ViewObject:
        obj.ViewObject.ShapeColor = color
    return obj


def box(x, y, z, dx, dy, dz):
    return Part.makeBox(dx, dy, dz, App.Vector(x, y, z))


def cylinder(radius, length, base, direction):
    return Part.makeCylinder(radius, length, base, direction)


def rod(start, end, radius):
    """Create a cylindrical rod between two absolute local coordinates."""
    direction = App.Vector(end.x - start.x, end.y - start.y, end.z - start.z)
    return cylinder(radius, direction.Length, start, direction)


def make_sideways_mug():
    """A centred hollow handled mug, closed bottom toward local +Y."""
    x = 0.0
    y = 0.0
    center_z = 0.0
    y_open = -CUP_LENGTH / 2
    y_bottom = CUP_LENGTH / 2
    axis = App.Vector(0, -1, 0)
    outer = cylinder(CUP_RADIUS, CUP_LENGTH, App.Vector(x, y_bottom, center_z), axis)
    inner = cylinder(
        CUP_RADIUS - CUP_WALL,
        CUP_LENGTH - CUP_BOTTOM,
        App.Vector(x, y_bottom - CUP_BOTTOM, center_z),
        axis,
    )
    mug = outer.cut(inner)

    rim_base = App.Vector(x, y_open, center_z)
    rim_axis = App.Vector(0, 1, 0)
    rim = cylinder(CUP_RADIUS + 1.0, 3.0, rim_base, rim_axis).cut(
        cylinder(CUP_RADIUS - CUP_WALL, 3.0, rim_base, rim_axis)
    )

    # Keep the characteristic raised U-handle while the external fingers grip
    # the cup body rather than the handle.
    handle_radius = 4.0
    handle_span = 48.0
    handle_height = 37.0
    attach_z = center_z + CUP_RADIUS - 4.0
    front_post = cylinder(
        handle_radius,
        handle_height,
        App.Vector(x, y - handle_span / 2, attach_z),
        App.Vector(0, 0, 1),
    )
    rear_post = cylinder(
        handle_radius,
        handle_height,
        App.Vector(x, y + handle_span / 2, attach_z),
        App.Vector(0, 0, 1),
    )
    top_bar = cylinder(
        handle_radius,
        handle_span,
        App.Vector(x, y - handle_span / 2, attach_z + handle_height),
        # The mug body now runs along -Y, but the handle still spans from the
        # front post at -Y to the rear post at +Y.
        App.Vector(0, 1, 0),
    )
    return mug.fuse(rim).fuse(front_post).fuse(rear_post).fuse(top_bar)


def make_external_gripper_fixed():
    """Fixed frame, open-rim forks, and a rigid triangular rear slider frame."""
    parts = [
        cylinder(62.5, 16.0, App.Vector(0, 0, -16), App.Vector(0, 0, 1)),
        # Keep the lowest horizontal member above the tank rim during dipping.
        box(-270, -90, -35, 540, 180, 20),
        # Rear beam and triangular cantilever frame. This has no hinge or
        # pivot: it guides a horizontal Y-axis pusher straight into each cup.
        box(-270, 220, -276, 540, 24, 30),
        box(-270, 175, -276, 540, 45, 30),
        rod(App.Vector(-250, 220, -261), App.Vector(-250, 45, -35), 8.0),
        rod(App.Vector(250, 220, -261), App.Vector(250, 45, -35), 8.0),
        # Central pneumatic cylinder with its fixed rear body and guide rails.
        cylinder(22.0, 105.0, App.Vector(0, 320, -261), App.Vector(0, -1, 0)),
        cylinder(12.0, 80.0, App.Vector(0, 215, -261), App.Vector(0, -1, 0)),
        rod(App.Vector(-235, 220, -225), App.Vector(-235, 95, -225), 7.0),
        rod(App.Vector(235, 220, -225), App.Vector(235, 95, -225), 7.0),
    ]
    for cup_x in CUP_CENTERS_X:
        # Exactly two straight fork fingers per cup. They meet the exterior of
        # the open rim at left/right, while the rear L-support closes against
        # the closed bottom. There are deliberately no horizontal rim bars or
        # ball-shaped tips.
        for side in (-1.0, 1.0):
            pin_x = cup_x + side * RIM_PIN_X_OFFSET
            parts.append(
                rod(
                    App.Vector(pin_x, -58, -25),
                    App.Vector(pin_x, -58, GRIPPER_CUP_Z - CUP_RADIUS + 8.0),
                    RIM_PIN_RADIUS,
                )
            )
    return Part.makeCompound(parts)


def make_rear_pusher():
    """Three horizontal bottom pads on one sliding crosshead, local at Y=0."""
    parts = [box(-245, -15, -20, 490, 30, 40)]
    for cup_x in CUP_CENTERS_X:
        # Each rod slides horizontally along -Y. Its flat pad presses the
        # closed cup bottom; there are no balls, elbows, or pivoting arms.
        parts.extend(
            [
                cylinder(
                    BOTTOM_SUPPORT_RADIUS,
                    95.0,
                    App.Vector(cup_x, 0, 0),
                    App.Vector(0, -1, 0),
                ),
                cylinder(
                    14.0,
                    8.0,
                    App.Vector(cup_x, -95, 0),
                    App.Vector(0, -1, 0),
                ),
            ]
        )
    return Part.makeCompound(parts)


def make_glazing_tank():
    """A floor-standing, open-top bath used by the central glazing operation."""
    x = TANK_MIN_X
    y = TANK_MIN_Y
    inner_width = TANK_WIDTH - 2 * TANK_WALL
    inner_length = TANK_LENGTH - 2 * TANK_WALL
    wall_height = TANK_HEIGHT - TANK_BOTTOM
    pieces = [
        box(x, y, 0, TANK_WIDTH, TANK_LENGTH, TANK_BOTTOM),
        box(x, y, TANK_BOTTOM, TANK_WALL, TANK_LENGTH, wall_height),
        box(x + TANK_WIDTH - TANK_WALL, y, TANK_BOTTOM, TANK_WALL, TANK_LENGTH, wall_height),
        box(x + TANK_WALL, y, TANK_BOTTOM, inner_width, TANK_WALL, wall_height),
        box(x + TANK_WALL, y + TANK_LENGTH - TANK_WALL, TANK_BOTTOM, inner_width, TANK_WALL, wall_height),
    ]
    return Part.makeCompound(pieces)


def make_glazing_bath():
    return box(
        TANK_MIN_X + TANK_WALL,
        TANK_MIN_Y + TANK_WALL,
        BATH_Z,
        TANK_WIDTH - 2 * TANK_WALL,
        TANK_LENGTH - 2 * TANK_WALL,
        BATH_DEPTH,
    )


def translated(shape, *translations):
    copy = shape.copy()
    for translation in translations:
        copy.translate(translation)
    return copy


def import_conveyor(doc, name, shift):
    """Import one STEP instance and return its largest imported root shape."""
    before = {obj.Name for obj in doc.Objects}
    Import.insert(str(CONVEYOR_STEP), doc.Name)
    candidates = []
    for obj in doc.Objects:
        if obj.Name in before or not hasattr(obj, "Shape") or obj.Shape.isNull():
            continue
        candidates.append(obj)
    if not candidates:
        raise RuntimeError("Could not import " + CONVEYOR_STEP.name)
    root = max(
        candidates,
        key=lambda obj: obj.Shape.BoundBox.XLength * obj.Shape.BoundBox.YLength * obj.Shape.BoundBox.ZLength,
    )
    root.Label = name
    root.Placement = App.Placement(shift, App.Rotation())
    return root


# Local parts used by RoboDK. Their coordinates are relative to the carrying
# face frame, whose origin is set separately for each imported conveyor.
local_doc = App.newDocument("GlazingCellAssets")
local_group = local_doc.addObject("App::Part", "GlazingCellAssets")

belts = [
    box(
        x - BELT_WIDTH / 2,
        -BELT_LENGTH / 2,
        BELT_BOTTOM_Z,
        BELT_WIDTH,
        BELT_LENGTH,
        BELT_HEIGHT,
    )
    for x in BELT_X
]
belt_obj = feature(local_doc, "SixDrivenBeltStrips", Part.makeCompound(belts), (0.08, 0.36, 0.24))
local_group.addObject(belt_obj)

# Thin dark markers travel along the otherwise fixed top runs in RoboDK. They
# make the belt direction visible without translating a 3.3 m mesh past the
# conveyor ends.
markers = [
    box(
        x - MARKER_WIDTH / 2,
        -MARKER_LENGTH / 2,
        BELT_TOP_Z + 0.2,
        MARKER_WIDTH,
        MARKER_LENGTH,
        MARKER_HEIGHT,
    )
    for x in BELT_X
]
marker_obj = feature(local_doc, "BeltFlightMarker", Part.makeCompound(markers), (0.03, 0.18, 0.11))
local_group.addObject(marker_obj)

cup_objects = []
for index in range(1, len(CUP_CENTERS_X) + 1):
    # Keep every STL centred. RoboDK then owns each cup's X/Y/Z pose, which is
    # essential when the batch is reparented to the moving gripper.
    cup = feature(local_doc, f"GlazingCup_{index}", make_sideways_mug(), (0.91, 0.87, 0.76))
    local_group.addObject(cup)
    cup_objects.append(cup)

gripper_fixed_obj = feature(
    local_doc,
    "TripleCupExternalGripperFixed",
    make_external_gripper_fixed(),
    (0.68, 0.70, 0.73),
)
gripper_pusher_obj = feature(
    local_doc,
    "TripleCupRearPusher",
    make_rear_pusher(),
    (0.35, 0.39, 0.43),
)
tank_obj = feature(local_doc, "GlazingTank", make_glazing_tank(), (0.25, 0.29, 0.31))
bath_obj = feature(local_doc, "GlazingBath", make_glazing_bath(), (0.08, 0.33, 0.47))
local_group.addObject(gripper_fixed_obj)
local_group.addObject(gripper_pusher_obj)
local_group.addObject(tank_obj)
local_group.addObject(bath_obj)
local_doc.recompute()
local_doc.saveAs(str(OUT / "glazing_cell_assets.FCStd"))

for obj in [
    belt_obj,
    marker_obj,
    *cup_objects,
    gripper_fixed_obj,
    gripper_pusher_obj,
    tank_obj,
    bath_obj,
]:
    Mesh.export([obj], str(OUT / f"{obj.Name}.stl"))

# A visual reference model for FreeCAD: original STEP geometry is duplicated
# as two floor-level conveyors, with the central tank and incoming product.
reference_doc = App.newDocument("TwoConveyorGlazingCell")
infeed_root = import_conveyor(reference_doc, "Infeed Conveyor", INFEED_SHIFT)
outfeed_root = import_conveyor(reference_doc, "Outfeed Conveyor", OUTFEED_SHIFT)
overlay = reference_doc.addObject("App::Part", "GlazingLayout")
overlay.Label = "Glazing tank and animated overlays"

infeed_belts = feature(
    reference_doc,
    "InfeedDrivenBeltStrips",
    translated(belt_obj.Shape, CONVEYOR_ORIGIN, INFEED_SHIFT),
    (0.08, 0.36, 0.24),
)
outfeed_belts = feature(
    reference_doc,
    "OutfeedDrivenBeltStrips",
    translated(belt_obj.Shape, CONVEYOR_ORIGIN, OUTFEED_SHIFT),
    (0.08, 0.36, 0.24),
)
reference_infeed_markers = []
reference_outfeed_markers = []
marker_span = BELT_LENGTH - MARKER_LENGTH
marker_min_y = -BELT_LENGTH / 2 + MARKER_LENGTH / 2
marker_pitch = marker_span / MARKER_COUNT
for index in range(MARKER_COUNT):
    local_y = marker_min_y + index * marker_pitch
    infeed_marker = feature(
        reference_doc,
        f"InfeedBeltFlightMarker_{index:02d}",
        translated(marker_obj.Shape, App.Vector(0, local_y, 0), CONVEYOR_ORIGIN, INFEED_SHIFT),
        (0.03, 0.18, 0.11),
    )
    outfeed_marker = feature(
        reference_doc,
        f"OutfeedBeltFlightMarker_{index:02d}",
        translated(marker_obj.Shape, App.Vector(0, local_y, 0), CONVEYOR_ORIGIN, OUTFEED_SHIFT),
        (0.03, 0.18, 0.11),
    )
    overlay.addObject(infeed_marker)
    overlay.addObject(outfeed_marker)
    reference_infeed_markers.append(infeed_marker)
    reference_outfeed_markers.append(outfeed_marker)
reference_tank = feature(reference_doc, "GlazingTank", tank_obj.Shape, (0.25, 0.29, 0.31))
reference_bath = feature(reference_doc, "GlazingBath", bath_obj.Shape, (0.08, 0.33, 0.47))
for value in (infeed_belts, outfeed_belts, reference_tank, reference_bath):
    overlay.addObject(value)

reference_cups = []
for cup, cup_x in zip(cup_objects, CUP_CENTERS_X):
    copy = feature(
        reference_doc,
        cup.Name,
        translated(
            cup.Shape,
            App.Vector(cup_x, CUP_START_Y, CUP_CENTER_Z),
            CONVEYOR_ORIGIN,
            INFEED_SHIFT,
        ),
        (0.91, 0.87, 0.76),
    )
    overlay.addObject(copy)
    reference_cups.append(copy)

reference_doc.recompute()
reference_doc.saveAs(str(OUT / "glazing_conveyor_cell.FCStd"))
Import.export(
    [
        infeed_root,
        outfeed_root,
        infeed_belts,
        outfeed_belts,
        *reference_infeed_markers,
        *reference_outfeed_markers,
        reference_tank,
        reference_bath,
        *reference_cups,
    ],
    str(OUT / "glazing_conveyor_cell.step"),
)

print("Created two-conveyor glazing-cell assets in: " + str(OUT))
