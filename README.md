# Ariados — The Cave Explorer

**UCL COMP0205: Mechatronics and Making (Group 4)**  
MEng Robotics and Artificial Intelligence, Department of Computer Science, University College London  
**Team:** Ahmed Youssef, Shashank Jayaraj, Sofia Cao

---

## Project Description

**Ariados** is a mechanically driven hexapod cave-exploring robot prototype inspired by terrestrial hexapods and semi-aquatic spiders. The design converts continuous rotary input into an alternating-tripod walking gait using a six-bar linkage per leg, paired with a belt-and-bevel drivetrain, a rear tether/spool feeder (spinneret), and a passive float-activated clutch mechanism for water response.

> **GitHub Repository Description (suggested):**  
> `COMP0205 Mechatronics & Making (UCL Group 4) — Ariados: a mechanically driven hexapod cave-exploring robot with six-bar walking linkages, drivetrain, tether spool, and passive float clutch.`

---

## Repository Structure

```text
Ariados/
├── README.md
├── matlab/                                  # Kinematic & drivetrain MATLAB models
│   ├── README.md                            # Detailed MATLAB parameters and run instructions
│   ├── hexapod_leg_geometry.m               # Shared mechanism parameters & joint geometry
│   ├── hexapod_leg_rods.m                   # Single-leg thin-rod 3D & projection model
│   ├── hexapod_leg_layered.m                # Single-leg 5 mm layered wood-link model
│   ├── hexapod_leg_motion.m                 # Horizontal/vertical foot velocity & gait analysis
│   ├── hexapod_drivetrain.m                 # Full 6-leg drivetrain, bevel gears, clutch & PTO
│   ├── hexapod_drive_visual.m               # Drive visualisation helper for layered model
│   ├── hexapod_capsule_mesh.m               # Capsule mesh helper for layered link geometry
│   ├── hexapod_export_gif.m                 # Animation GIF exporter
│   ├── spinnerette_2d.m                     # 2D crank-driven planar tether/spool feeder model
│   └── figures/
│       └── legs_stick_pic.fig               # Saved MATLAB figure of leg stick linkage
└── docs/                                    # Technical drawings, schematics & design PDFs
    ├── design_report_template.pdf           # COMP0205 2026-27 Design Report Template
    ├── schematics/
    │   ├── Ariados_depth_stack_1x.pdf       # Leg depth-stacking schematic (1x)
    │   └── Ariados_leg_linkage_schematics_2x.pdf # Leg linkage schematics (2x)
    ├── layouts/
    │   ├── Clutch_engagement_DRAFT.pdf      # Clutch engagement draft layout
    │   ├── Full_setup_SIMPLE_no_leg_links_DRAFT.pdf
    │   ├── Full_setup_two_legs_GA_DRAFT.pdf # General arrangement (two legs) draft
    │   └── Mechanism_only_what_to_make_DRAFT.pdf
    └── mechanisms/
        ├── ARIADOS_mechanism_M3_shaft.pdf   # Mechanism assembly drawing (M3 shaft variant)
        ├── ARIADOS_mechanism_M5_rod.pdf     # Mechanism assembly drawing (M5 rod variant)
        ├── ARIADOS_spool_mechanism_M3_shaft.pdf # Spool mechanism drawing (M3 shaft)
        └── ARIADOS_spool_requirements.pdf   # Spool mechanism manufacturing requirements
```

---

## Running the MATLAB Models

1. Open MATLAB and set the **Current Folder** to `matlab/`.
2. Run any of the primary scripts:
   - `hexapod_leg_rods` — Single leg (thin rods with depth bends)
   - `hexapod_leg_layered` — Single leg (5 mm rounded wooden links)
   - `hexapod_drivetrain` — Full six-leg drivetrain, bevel gears, belt shafts, rear feeder, and clutch
   - `hexapod_leg_motion` — Foot velocity (CW vs CCW) and near-floor contact analysis
   - `spinnerette_2d` — 2D planar tether feeder model
3. Controls during animation: **D** to reverse, **Space** to pause, **R** to reset the 3D camera, and **C** to toggle the clutch (in `hexapod_drivetrain`).

See [`matlab/README.md`](matlab/README.md) for full parameter tables and regression check commands.
