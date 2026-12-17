# Workspace bounds

Where the UFACTORY Lite 6 arm may and may not move, because of physical objects around it
(table, walls, monitors, camera rigs, people's space, cables).

Record them in [`bounds.yaml`](bounds.yaml). Photos, sketches and tape-measure
notes can go in this folder too.

## Conventions

- **Frame:** Lite 6 base frame (the frame the xArm SDK and controller report
  TCP poses in). Origin at the centre of the base mounting face, +z up. The sim
  puts the paddle face at (0, 0.40, 0.25) m in this frame. Write down which way +x and +y point in the room the first time you
  measure.
- **Units:** metres and degrees.
- **Shapes:** axis-aligned boxes (`min`/`max` corners) for most things, planes
  for walls and the table top. Add a margin to each measurement rather than
  shrinking the robot.
- **Keep-in vs keep-out:** `keep_in` is the box the TCP must stay inside.
  `keep_out` is everything the arm, gripper and paddle must never touch.

## From the CAD

`bounds.yaml` was filled in from the cell CAD (`*.STEP`, in this folder) with
`step_boxes.py`, which prints every placed part as a box in the base frame.
Run it again when the layout changes. The CAD draws a UR3e model on the riser;
the cell's arm is the Lite 6 on that mount, so the drawn arm is not an obstacle.
To see the Lite 6 in the cell: `.venv/bin/python -m bouncer sim --view --set physics.cell=true`.

`python -m bouncer cell-meshes` tessellates the same CAD part by part into `meshes/cell/` (generated, not in git;
needs the `cad` extra) and `python -m bouncer cell-view` shows it, to compare the CAD with the real cell. The two
Pelican files (`2975-base_internal_tub.stp`, `2975-lid_internal_tub.stp`) are the case's shells, which
the case dimensions in `bouncer/pickplace/scene.py` were measured from.

**Nothing in this folder is verified against the real cell yet**, including which way the arm's base frame faces
(see `docs/measurements-to-verify.md`).
