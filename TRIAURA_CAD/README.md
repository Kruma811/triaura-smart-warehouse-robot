# TRIAURA mechanical design

**Status: preliminary. Nothing is released for printing yet.** The geometry passes its checks, but the motors, caster, battery and motor driver are not chosen, the LiDAR and camera models are not confirmed, and the printer is unknown. Nothing has been printed or tested.

## What is here

| Path | Contents |
|---|---|
| `exports/fusion/` | Pictures of the Fusion assembly, the build log and the parameter test results |
| `TRIAURA_Build/` | Fusion script that rebuilds the assembly from parameters |
| `TRIAURA_Build/triaura_spec.py` | The single source of every dimension |
| `TRIAURA_ParameterTest/` | Fusion script that changes parameters, checks every part follows, and restores them |
| `exports/stl_print/` | One STL per printed part, already in print orientation. `_x2` means print two |
| `exports/step/` | STEP from the independent CAD kernel |
| `drawings/TRIAURA_Drawings.pdf` | Top, side, front, exploded, isometric, and every printed part with hole table |
| `docs/BOM.csv` | Bill of materials with status per item |
| `docs/validation_report.json` | Raw results of the automatic checks |
| `../triaura_ws/src/triaura_description/` | ROS 2 package: Xacro and meshes generated from the same parameters |

## Open or rebuild in Fusion 360

The native `.f3d` file is not in this repository. The script below creates the same editable design.

- Edit the design: **Modify > Change Parameters**. Each comment starts with its status:
  `DRAWING` (manufacturer drawing), `DESIGN` (free choice), `DERIVED` (do not edit), `MEASURE` (not verified), `PRINTER` (depends on the printer).
- Build it: **Shift+S**, **+ > Script or add-in from device**, pick `TRIAURA_Build`, press Run.

To make a change permanent everywhere (Fusion, STL, drawings, URDF), edit `triaura_spec.py`, rerun the script, then:

```
pip install cadquery matplotlib
python tools/validate.py
python tools/test_variants.py
python tools/export_all.py
```

Screw lengths are chosen for the default thicknesses. Check them again if you change a thickness.

## Layout

| | mm |
|---|---|
| Chassis | 280 long x 180 wide, in two sections of 160 and 120 |
| Overall width over wheels | 228 |
| Overall height with RPLIDAR A1 | 172 |
| Wheel diameter / track | 90 / 218 |
| Drive axle to caster | 166 |
| Ground clearance | 19.6 (gearbox and motor brackets) |
| LiDAR scan plane | 162.8 with A1, 148.0 with A2 |

The team sketches disagree: the top view shows 32 cm as the width and 28 cm as the length, while the side view shows 32 cm as the length and puts the caster at the front. This design uses 28 cm length and a **rear** caster, as in the written description. It is narrower than 32 cm because the motors fit back to back in 228 mm, which leaves more margin in a doorway.

Frame: origin on the floor midway between the drive wheels (`base_footprint`), X forward, Y left, Z up.

## Measure these before printing

| Needed | Affects |
|---|---|
| Motor model, or: gearbox diameter, face-hole circle and thread, shaft diameter, offset and length, total length | Motor brackets, axle height, track |
| Wheel diameter, width and hub; caster height and hole spacing | Caster mount, ride height |
| Battery length, width, height, weight (bay accepts up to 150 x 45 x 30) | Battery tray |
| LiDAR label (A1M8 or A2M8; another model needs a new hole pattern) | LiDAR plate, scan height |
| Camera version (2, 3 or 3 Wide) | Lens position in the URDF; the bracket fits all three |
| IMU board outline and hole spacing | IMU mount. **No drawing was found for the GY-521** |
| Printer model, build volume, nozzle, materials | Section sizes, every clearance |

## Printing

These are starting points, not tested settings. Assumed: FDM, 0.4 mm nozzle, 0.2 mm layers, 220 mm bed used as a working limit. The largest part is 160 x 180 mm.

| Part | Orientation | Settings |
|---|---|---|
| Chassis front, rear | Deck down, rim up | PETG, 4 walls, 30-40% infill |
| Joint plate | Flat, pegs up | PETG, 5 walls, 60% |
| Motor bracket x2 | Outer face down | PETG, 5 walls, 50% |
| Caster mount | Flange down | PETG, 4 walls, 40% |
| Battery tray | Standing on its closed end, 170 mm tall, with brim | PETG, 4 walls, 30% |
| LiDAR side frame x2 | On its side | PETG, 4 walls, 40% |
| LiDAR plate | Flat | PETG, 4 walls, 50% |
| Camera bracket | On its side | PETG, 4 walls, 40% |
| Pi and driver plates | Flat, bosses up | PLA or PETG, 3 walls, 30% |
| IMU mount | Flat, bosses up | PLA or PETG, 4 walls, 60% |

All parts are designed to print without supports. The STL files are already oriented this way.

Print the IMU mount first as a fit coupon: it has an M3 hole, an M2.5 hole and an M2.5 nut pocket. Then adjust `M3Clear`, `M3NutAF`, `M25Clear`, `M25NutAF` and `PegClear`.

## Assembly order

1. Press M3 nuts into the pockets under the deck.
2. Join the chassis sections with the joint plate (6 x M3x16).
3. Screw each motor to its bracket with **M3x8 plus a 0.5 mm washer, never longer**. The reference gearbox thread is only 3.0 mm deep, and a longer screw damages the gears.
4. Bolt on the brackets, then the hubs and wheels.
5. Fit the caster mount, caster and battery tray.
6. Fit the IMU, then the camera bracket, then the LiDAR frames, plate and LiDAR.
7. Fit the Pi and driver plates, with their nuts already captive underneath.

The Pi's 5 V converter, fuse, power switch and emergency stop are not modelled. There are two strap slots at the front of the deck for a converter.

## Validation checklist

Checked in CAD (see `docs/validation_report.json`):

- [x] No interference between any two of the 29 modelled parts, fasteners included
- [x] Wheels and caster touch the same floor plane; both wheels share one axis
- [x] Wheels clear the printed parts by 14 mm, hubs by 7.8 mm
- [x] LiDAR scan plane is above every other part, for A1 and A2
- [x] Camera view is clear for Module 2, 3 and 3 Wide
- [x] USB, Ethernet, USB-C, HDMI, GPIO and microSD are reachable
- [x] Battery slides out to the left
- [x] Every printed part fits a 220 mm bed with a 5 mm margin
- [x] Model still builds without clashes when wheel, gearbox, chassis thickness, tower, battery and fit parameters change
- [x] Fusion and the independent CAD kernel agree on the volume and position of all 29 parts, before and after changing 9 parameters
- [x] Fusion's own clash check reports only the 54 simplified screws inside their own nuts
- [x] Stable with a 150-450 g battery, **using estimated masses**

Still open:

- [ ] Real component dimensions measured (table above)
- [ ] Printer confirmed and fit coupon printed
- [ ] Real masses weighed, URDF inertias updated
- [ ] Strength and stiffness: no stress analysis has been done
- [ ] Trial assembly with the real fasteners

## ROS 2

`tools/export_all.py` creates a new `triaura_description` folder here. After a CAD change, copy it over `../triaura_ws/src/triaura_description`. Names: `base_footprint`, `base_link` (on the axle), `left_wheel_joint`, `right_wheel_joint`, `caster_link`, `lidar_link` (on the scan plane), `camera_link`, `camera_optical_frame`, `imu_link`. The model has been run in RViz and Gazebo; the sensor and drive plugins are in `triaura_ws/src/triaura_gazebo`. Set the LiDAR yaw to match the real unit.

## Dimension sources

[Pololu 37D gearmotor](https://www.pololu.com/file/0J1735/37d-metal-gearmotors-dimension-diagram.pdf), [6 mm hub 1999](https://www.pololu.com/file/0J667/1999-6mm-m3-hub-dimensions.pdf), [90x10 wheel](https://www.pololu.com/file/0J1708/pololu-wheel-dimensions.pdf), [ball caster 955](https://www.pololu.com/file/0J1640/pololu-ball-caster-with-0-750in-metal-ball.pdf), [RPLIDAR A1M8](https://www.waveshare.net/w/upload/7/7b/RPLIDAR_2D_A1M8.PDF), [RPLIDAR A2M8](https://www.generationrobots.com/media/ld208_slamtec_rplidar_datasheet_a2m8_en.pdf), [Raspberry Pi 4](https://datasheets.raspberrypi.com/rpi4/raspberry-pi-4-mechanical-drawing.pdf), [Camera Module 3](https://datasheets.raspberrypi.com/camera/camera-module-3-standard-mechanical-drawing.pdf), [Camera Module 2](https://datasheets.raspberrypi.com/camera/camera-module-2-mechanical-drawing.pdf), [Cytron MDD10A manual](https://docs.google.com/document/d/1ol8nICCTTw5dAHHE_hju08cCVH2GN5_Y3cGC6B4Gbas/export?format=pdf).
