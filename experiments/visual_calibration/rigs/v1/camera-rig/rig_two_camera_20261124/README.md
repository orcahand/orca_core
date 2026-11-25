# Two-camera rig, 2026-11-24 (a second build of calibration_rig_330)

This rig's own results, kept here so they are not lost and do not overwrite another rig's tracked files
(`rig_machine/` is the first rig's). To use them on the rig they came from, copy them one level up.

- `calibration.yaml`: step 1 with both cameras at 4K, photos with the turntable torque off:
  1a 0.89 px; 1b 0.95 px (median per photo 0.82 px; cam B alone 1.05 px), tower tilt 0.26°,
  offset 0.61 mm, cameras within 1.6 mm (A) / 2.6 mm (B) of their mounts. History holds the
  torque-on run (1b 1.05 px).
- `local.yaml`: camera serials, tuned focus/exposure, the mount holes as measured
  (A 270/260/6.4°, B 225/465/45°), the setup step's records. Right hand on the plate.
- `turntable_calibration.yaml`: this rig's turntable motor (XC330, id 1, 57600 baud) on its own board.
- `camera_reference.yaml`, `camera_reference_b.yaml`: each camera's reference frame at the 90° stop.
