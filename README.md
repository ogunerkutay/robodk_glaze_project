# Ceramic Glazing Cell

This folder contains a FreeCAD/RoboDK simulation of a three-cup ceramic glazing cell: two conveyors, a central glaze tank, a two-fork external gripper, and a straight rear pneumatic pusher.

![RoboDK ceramic glazing cell scene](docs/images/glazing-cell-scene.png)

## Folder Layout

- `build_glazing_cell.py`: rebuilds the FreeCAD model and final STL assets.
- `import_glazing_cell.py`: imports/rebuilds the RoboDK scene. It needs a RoboDK license with API access.
- `GlazingCell.py`: RoboDK motion controller.
- `assets/`: final FreeCAD documents, STEP export, and STL files.
- `reference/`: supplied conveyor CAD and source video.
- `station/`: current RoboDK station file.
- `archive/`: prior prototypes and FreeCAD backup files. These are not used by the final design.

## Final RoboDK Assets

Use these files from `assets/` when updating the RoboDK scene manually:

- `TripleCupExternalGripperFixed.stl`: two fixed fork fingers at every cup opening, plus the fixed triangular rear frame and pneumatic cylinder.
- `TripleCupRearPusher.stl`: one sliding crosshead that moves horizontally against all three cup bottoms.
- `GlazingCup_1.stl` through `GlazingCup_3.stl`: final cups.
- `GlazingBath.stl`, `GlazingTank.stl`, `SixDrivenBeltStrips.stl`, and `BeltFlightMarker.stl`: final cell equipment.

## Manual RoboDK Setup

The Free RoboDK license can block API imports and station saves. When updating manually:

1. Place `TripleCupExternalGripperFixed.stl` under `TripleCupGripperFrame` at local pose `X=0, Y=0, Z=0, Rx=0, Ry=0, Rz=0`.
2. Create `TripleCupRearPusherSlide` under `TripleCupGripperFrame` at local pose `X=0, Y=215, Z=-261, Rx=0, Ry=0, Rz=0`.
3. Place `TripleCupRearPusher.stl` under `TripleCupRearPusherSlide` at local pose zero.
4. The pusher is open at `Y=215` and closed at `Y=155`.
5. Create `GlazingOutfeedRetreat` under `GlazingOutfeedFrame` at `X=0, Y=-1766, Z=86, Rx=-90, Ry=0, Rz=0`.
6. Paste the complete current `GlazingCell.py` into the `GlazingCell` program editor in RoboDK.

The controller requires these manually created items: `TripleCupRearPusherSlide` and `GlazingOutfeedRetreat`.

## Rebuild

Run with FreeCAD's command-line executable:

```powershell
& 'D:\Program Files\FreeCAD 1.1\bin\freecadcmd.exe' .\build_glazing_cell.py
```

This regenerates the contents of `assets/`. Do not edit exported STL files directly; edit `build_glazing_cell.py` and rebuild instead.
