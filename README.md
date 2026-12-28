# CS-113 workcell: ten tasks for the 5-DOF arm

The CS-113 arm on a table, with one bin, six objects, a stacking pad and a barrier, in Gazebo Harmonic and RViz2
(ROS 2 Jazzy). Ten tasks, one command each, and every task checks its own result. The same workcell is included as
SOLIDWORKS and STEP files.

![The workcell in Gazebo](pictures/gazebo.png)

**The arm itself is not my design.** It comes from
[roboticarm-cs113](https://github.com/shahataullah0314-web/roboticarm-cs113) by the CS-113 team. **Mohammed
Nabil** added the workcell around it, listed under [What was added](#what-was-added).

## What was added

| Part | Author | Where |
|---|---|---|
| Arm design, arm CAD, the arm's ROS 2 description | The CS-113 team | `ros2_ws/src/cs113_arm_description`, arm parts in `cad/solidworks` |
| Workcell in Gazebo and RViz2: table, two-part bin, barrier, stacking pad, six objects | Mohammed Nabil | `ros2_ws/src/cs113_workcell` |
| Ten tasks that check their own results, and the `cell` command | Mohammed Nabil | `ros2_ws/src/cs113_workcell/scripts`, `cell.sh`, `setup.sh` |
| Live torque, contact and friction readings | Mohammed Nabil | `ros2_ws/src/cs113_workcell/scripts/cell_dynamics.py` |
| SOLIDWORKS and STEP files of the workcell, and the scripts that build them | Mohammed Nabil | `cad/`: the `CS113_Cell_*` parts and `CS113_Workcell_Assembly` |
| Test run and its results | Mohammed Nabil | `results/` |

## Set up once (Ubuntu 24.04 or WSL, with ROS 2 Jazzy)

```bash
git clone https://github.com/mohammednabil-mech/cs113-workcell.git ~/cs113-workcell   # or download the ZIP and unpack it
bash ~/cs113-workcell/setup.sh
```

This installs missing ROS packages, builds the workspace inside the cloned folder and adds the command `cell`. If you
already have a `cell` command from an earlier copy, the new one replaces it in new terminals.

## Run everything

After the one-time setup above, in WSL or Ubuntu:

```bash
cell sim camera        # terminal 1: start the workcell with the camera, wait until the arm stands still
cell all               # terminal 2: the ten tasks, then a summary
cell reset             # objects back to the start
cell find camera       # find all six objects with the camera
cell sort camera       # sort them using only what the camera sees
```

Last run on 28 December 2026: all ten tasks passed, the camera found 6 of 6 objects (0.3 mm average error,
0.6 mm at most) and the camera sort passed.

## Run

```bash
cell sim        # terminal 1: Gazebo and RViz2
cell all        # terminal 2: all ten tasks, then a summary
```

| # | Command | What it shows | How it is checked |
|---|---|---|---|
| 1 | `cell home` | every joint and the gripper move | asked angle against measured angle, limit 1.2 deg |
| 2 | `cell pick [OBJECT]` | one object into the bin | finger gap, lift, and position in the bin |
| 3 | `cell clear` | all six objects into the one bin | all six are inside |
| 4 | `cell sort` | boxes on one side of the bin's divider, round parts on the other, largest first | every part on its own side |
| 5 | `cell stack` | tower of three cubes, 10.5 cm high | height, upright, at most 12 mm off centre |
| 6 | `cell point X Y [OBJECT]` | pick from the point you type | as task 2 |
| 7 | `cell find [OBJECT]` | find an object at its live position and angle | as task 2 |
| 8 | `cell line` | the tool follows a straight 30 cm line | distance from the line, limit 4 mm |
| 9 | `cell avoid [OBJECT]` | go over a barrier that blocks the direct way | planned gap, and Gazebo's contact sensor on the barrier |
| 10 | `cell report [OBJECT]` | torque, grip force and friction during a pick | table, CSV file and plot |

The numbers work too: `cell 5` is `cell stack`. A task that misses its check prints `FAILED` with the reason.
Results of tasks 10 and `all` are saved in `~/cs113_workcell_results`.

Also: `cell reset` (objects back to the start), `cell where` (live positions), `cell rest` (arm up),
`cell dynamics` (live torque and contact table), `cell rviz`, `cell help`.

Objects: `cube_red` 40 mm, `cube_orange` 35 mm, `cube_yellow` 30 mm, `cylinder_blue` 36 x 40 mm,
`cylinder_purple` 28 x 44 mm, `ball_green` 36 mm. Short names work: `cell pick ball`.

**Camera (optional):** start with `cell sim camera` instead of `cell sim`, then `cell find camera`,
`cell pick camera` or `cell sort camera`. See
[The camera](#the-camera).

**Points** are in metres from the arm's centre on the table: x forward, y left. The arm reaches 0.24 to 0.31 m with the
gripper pointing down. For task 7 you can drag an object in Gazebo first (Translate tool); if you don't, the task moves it.

## Results

All ten tasks passed in one `cell all` run on a Windows PC with WSL (about 27 minutes). The files are in `results/`.
That run was made before the free moves were made faster. In a test without a window, all ten also passed at the new speed,
and putting six objects into the bin took 88 s instead of 109 s of simulated time. All ten passed once more after the
simulation was made lighter (2 ms physics steps).

| # | Task | Result |
|---|---|---|
| 1 | home | 5 joints and the gripper answer, largest error 0.01 deg |
| 2 | pick | red cube in the bin |
| 3 | clear | 6 of 6 objects in the bin |
| 4 | sort | 3 boxes and 3 round parts on their own sides |
| 5 | stack | tower 10.5 cm high, at most 1.0 mm off centre |
| 6 | point | red cube from (0.2, -0.18) into the bin |
| 7 | find | red cube found at (0.241, -0.167) and put into the bin |
| 8 | line | 30 cm straight line, never more than 0.8 mm off |
| 9 | avoid | 21 mm above the barrier, no contact |
| 10 | report | highest motor load 46 % (shoulder), after filtering |

![Torque and grip during task 10](results/task10_dynamics.png)

The 46 % leaves out single-sample jumps when the gripper closes and opens (5-sample median). The raw data in
`results/task10_dynamics.csv` still has them, and there they come close to the limits of the shoulder, waist and wrist
roll motors. They are visible as spikes in the plot.

## How the arm does it

- The gripper always points straight down while it works. The joint angles come from an exact formula, so
  every pose of a path is checked against reach and joint limits before the arm moves.
- Free moves use at most 86 % of the motors' speed limits. Going down to grip or to release is slower. To change the pace,
  edit `MAX_SPEED`, `MAX_TOOL_SPEED` and `SLOW` in `cell_lib.py`.
- The physics runs in steps of 2 ms (`max_step_size` in `make_world.py`). Gazebo's physics and its window are separate
  programs, and the windows have a lower priority, so drawing slows the physics down less.
- Objects are held by finger friction only. Nothing is glued to the gripper.
- In the ten tasks, the positions of the objects come live from Gazebo. The optional camera is separate, see below.
- For the barrier, the program covers the arm with spheres, finds that the direct way collides, and raises the path until
  the gap is at least 15 mm.

## The camera

```bash
cell sim camera        # terminal 1: the same workcell, with a camera on a stand above the table
cell find camera       # terminal 2: find all six objects by looking, then compare with Gazebo
cell find camera 20    # the same for 20 random layouts
cell pick camera       # pick an object where the camera sees it (or: cell pick camera ball)
cell sort camera       # boxes on one side of the bin, round parts on the other, by the shape that the camera sees
```

![What the camera sees](pictures/camera.png)

- The simulated camera hangs 1 m above the table and gives a colour picture and a depth picture (960 x 800 pixels). Each
  depth value has a random error of 2 mm (standard deviation).
- The program tells the objects apart by colour, turns their pixels into points on the table with the depth, and measures
  centre, height, shape and angle. It knows the colours of the objects and where the camera, bin and barrier are. It gets
  no object positions from Gazebo: those are only used afterwards, to measure the error.
- A check fails above 3 mm or 3 degrees. The open gripper has 4 mm of room on each side of the largest cube.
- Result of 20 random layouts: 120 of 120 objects found, 0.2 mm error on average and 0.5 mm at most
  (`results/camera_accuracy.csv`). A real camera would do worse: here its position is known exactly, the lens has no
  distortion and the light never changes.
- In `pick camera` and `sort camera`, the arm goes to the positions from the picture. It stands up out of the view, looks,
  picks, and after every object it looks again. While it holds an object, it knows from the finger gap that the object is
  still there. It uses the sizes in `workcell.yaml` to grip.
- Tested without a window: 4 of 4 full sorts from random layouts, and each of the six objects picked once or more from a
  random place. With a camera position that is wrong on purpose by 3 cm, the arm misses the object, as it should.
- Gazebo's positions are used only to set the scene (the objects are moved to random places) and to check the end result.
- The pictures are saved in `~/cs113_workcell_results`: `camera_find.png`, `camera_pick.png`, `camera_sort_before.png` and
  `camera_sort_after.png`.

![The sorted bin, seen by the camera](pictures/camera_sort.png)

## CAD (folder `cad`)

![The workcell in SOLIDWORKS](pictures/solidworks_assembly.png)

- `solidworks/`: native SOLIDWORKS 2023 files. Open `CS113_Workcell_Assembly.SLDASM` for the whole workcell. The
  `CS113_Cell_*` parts were made for this workcell, the other parts are the arm. SOLIDWORKS may warn about a missing
  `MG996R_ECL.SLDPRT` inside the servo part: that is harmless.
- `step/`: STEP files of the table, bin, barrier and objects, and `CS113_Workcell_Assembly.step` with the arm.
- `Build SolidWorks files.bat`: builds the workcell parts and the assembly again. Double-click it in Windows. It needs
  SOLIDWORKS, nothing else.
- `CS113_Workcell_Camera_Assembly` (in both folders): the same workcell with the overhead camera and its stand, as a
  separate file. `Build SolidWorks camera files.bat` builds it again. It uses the other parts as they are and does not
  change the workcell assembly.

![The workcell with the camera in SOLIDWORKS](pictures/solidworks_camera.png)

All sizes come from `ros2_ws/src/cs113_workcell/config/workcell.yaml`, so CAD and simulation match. After a change, run
`python3 ros2_ws/src/cs113_workcell/scripts/make_world.py`, and `python3 cad/make_cad.py FOLDER_OF_ARM_STEP_FILES` for new
CAD files (needs `pip install cadquery`; the arm's STEP files are in the original project).

## Limits

- This is a simulation. The arm has not been built, and object masses and friction (1.2) are assumed values.
- "In Gazebo" torque in task 10 leaves out most of the acceleration part, so the calculated value is shown beside it.

## If something goes wrong

- *Slow, or the real-time factor in Gazebo is low*: close one of the two windows, or start without RViz2:
  `cell sim rviz:=false`. In WSL, `glxinfo -B` (package `mesa-utils`) shows if the pictures are drawn by the processor
  (`llvmpipe`). You can try the graphics card with `GALLIUM_DRIVER=d3d12 cell sim`. If the Gazebo window stays black or
  closes, start it without that setting again. This setting has not been tested with this project.
- *"No picture from the camera"*: start the workcell with `cell sim camera`, not `cell sim`.
- *"The workcell is not running"*: wait until the arm stands in Gazebo, and check that the play button is on.
- Leftover processes after a crash: close both terminals, run `wsl --shutdown` in Windows, and start again.

## Credits

- **Arm design, arm CAD and the arm's ROS 2 description** (`ros2_ws/src/cs113_arm_description`): "CS-113 Robotic Arm by
  Ataullah Shah" and the CS-113 team (UET Peshawar), from
  [roboticarm-cs113](https://github.com/shahataullah0314-web/roboticarm-cs113). Code is under BSD 3-Clause (`LICENSE`), CAD
  and documents under [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/) (`LICENSE-CC-BY-4.0.md`).
- **Workcell, ten tasks and added CAD:** © 2026 Mohammed Nabil, under the same licences: code BSD 3-Clause, CAD and
  documents CC BY 4.0.
- **Changes to the original:** one line was added to the arm's ros2_control file so that Gazebo reports torque. The arm
  was also placed in a new assembly with the workcell.
- **MG996R servo model, label images and brand names** belong to others and are not covered by those licences. See
  `THIRD_PARTY_NOTICES.md` before you share this repository.

