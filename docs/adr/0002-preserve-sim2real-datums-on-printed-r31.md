# Preserve sim2real Datums on Printed r31 Hardware

Because the `r31` PETG parts are already printed, we do not revise or reprint large parts for print-margin or cosmetic improvements alone. Any CAD revision in SolidCraft or `build123d` must preserve `sim2real`-critical datums (wheel/axle kinematics, `GY-9250` IMU pose, `Pi Cam V2` pose, `RPLIDAR A1M8-R5` scan plane `Z = 189.5 mm`, and mass/inertia) so the physical robot and `urdf/amr_base.urdf.xacro` stay matched; small parts (e.g., `camera_v2_mount`) may be reprinted if a `sim2real` or fit fix requires it.
