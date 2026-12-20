# COMP0205 hexapod — run and change values

## Changes — 29 October 2026 (existing files patched)

The existing MATLAB scripts, their controls and the entire six-leg transmission
are retained. The **full drivetrain** still has the vertical hand crank,
bevel gears, three belt-linked shafts, rear feeder/PTO, clutch and contact
charts. Only its **leg graphics** now show blue R2/R3 members and toes.

Single-leg modes retain their existing thin/wooden 3D and projection views.
The small single-leg input/bevel schematic now uses a **vertical input shaft**.

The rigid blue member remains J1–J2–toe, with depth gains **23 mm then
54 mm**. A capsule face-triangulation correction removes the visual fold
across its depth transition. This is still a kinematic/drawing model,
not a certified collision-free or manufacturable solid.

**J2 connection:** the green coupler sits against the outboard face of blue
J2 in the idealised model (0 mm clear air, 5 mm centre distance).
Other moving joints still have 10 mm air / 15 mm plate-centre spacing.
Switch `c.greenBlueJointType='face'` to `'spacer'` in
`hexapod_leg_geometry.m` to restore a 10 mm J2 air gap, **without changing
the rigid blue part's depth, toe reach or walking trajectory**.
Physical clearances, friction and fasteners are not resolved in MATLAB.

Additional commands:

| Command | What you see |
|---|---|
| `hexapod_leg_motion` | Separate horizontal (forward Y) / vertical Z velocities: CW vs CCW, plus 3 mm near-floor highlight |
| `spinnerette_2d` | Separate crank-driven planar feeder (existing `spinneret_feeder` 3D remains) |
| `hexapod_export_gif` | Choose one of the five animations and a destination GIF filename |
| `run_hexapod_checks` | Existing source/geometry regression checks, both J2 modes |

For GIF export choose the animation in the pop-up; the file is created at
the chosen path. Set `c.gifCycles` in the geometry file to change the
length. GIF capture is done from the animation figure and may be slower
than normal playback. Tests/animations require local MATLAB confirmation.


Put the MATLAB files from this repository together in the same MATLAB folder. Update the existing files with matching names; the three added scripts are separate. Leave `final_linkage (OLD).m` alone.

## Run

In MATLAB, set **Current Folder** to that folder, then run:

| Command | What you see |
|---|---|
| `hexapod_leg_rods` | Single leg made of thin rods, including blue depth bends |
| `hexapod_leg_layered` | Same leg as 5 mm-thick, rounded wooden links |
| `hexapod_drivetrain` | All drivetrain hardware; only the blue part of each leg is drawn |
| `hexapod_leg_rods('test')` | Numerical check without opening figures |
| `hexapod_leg_layered('test')` | Matching numerical check without figures |
| `hexapod_drivetrain('test')` | Six-leg timing/contact figures in Command Window |

Press **D** to reverse, **Space** to pause and **R** to reset the 3D camera. The full-drivetrain model also uses **C** for the clutch.

## Change values

**Only edit `hexapod_leg_geometry.m`** for the shared mechanism. Change values near the top in `USER-EDITABLE MECHANICAL CONFIGURATION`, save, then rerun a script.

| Setting | Changes | Default |
|---|---|---|
| `c.blueR2OffsetX` | Blue J1 → J2 depth step | `.023` = 23 mm |
| `c.blueR3OffsetX` | Blue J2 → toe depth step | `.054` = 54 mm |
| `c.flatTabLength` | Flat length near bent-link ends | `.010` = 10 mm |
| `c.clearAirGap` | Gap between pinned plate faces | `.010` = 10 mm |
| `c.plateThickness` | Wood thickness | `.005` = 5 mm |
| `c.blueLayerShiftX` | Shift the whole stack away from the chassis | `.003` = 3 mm |
| `c.linkWidth` | Width of wood links in the movement plane | `.014` = 14 mm |
| `c.scale` | Size of the whole walking linkage | `.080` |
| `c.rpm` / `c.fps` | Crank speed / animation smoothness | `12` / `22` |
| `c.bevelInputTeeth` / `c.bevelOutputTeeth` | Gear ratio | `20` / `20` |

Current X positions (from chassis): **red R1 18 mm → blue J1 33 mm → blue J2 56 mm → green 61 mm → toe 110 mm**. R6 and R7 are planar at X = 46 mm. J2 face gap is zero in this idealised view; the other joints retain 10 mm air/15 mm centre spacing.

To change the **walking motion** itself, edit `p.A`, `p.B`, `p.C`, `p.J1` through `p.J5` further down in `hexapod_leg_geometry.m`.

`hexapod_drive_visual.m` is used only by the thickness model. `hexapod_capsule_mesh.m` is the thickness model's drawing helper. Keep them in the same folder.

**Note:** These are kinematic/visual models. The 3D link thickness, clearance and collisions have not been validated as manufacturable CAD.