# 1S Single Shooter — Robot Configuration

How to set up the Driver Station robot configuration for the **1S Single Shooter** robot (code in
`TeamCode/src/main/java/org/firstinspires/ftc/teamcode/singleshooter/`), with a Control Hub and an Expansion Hub.

The code finds every device **by name only**. Names must match exactly, including upper/lower case. The port numbers
below are a suggestion: if the robot is already wired differently, keep the wiring and just give each port the right
type and name.

---

## Control Hub

| Port | Device type to pick | Name |
|---|---|---|
| Motor 0 | your drive motor model (e.g. goBILDA 5203) | `frontLeft` |
| Motor 1 | your drive motor model | `backLeft` |
| Motor 2 | your drive motor model | `frontRight` |
| Motor 3 | your drive motor model | `backRight` |
| I2C bus 0 | leave the built-in IMU as it is | — |
| I2C bus 1 | goBILDA Pinpoint Odometry Computer | `pinpoint` |
| I2C bus 2 | *(optional)* REV 2m Distance Sensor or REV Color Sensor V3 | `entrySensor` |
| I2C bus 3 | *(optional)* REV 2m Distance Sensor or REV Color Sensor V3 | `exitSensor` |
| USB (shows as an Ethernet device) | Limelight 3A | `limelight` |

## Expansion Hub ("Expansion Hub 2")

| Port | Device type to pick | Name |
|---|---|---|
| Motor 0 | your intake motor model | `intake` |
| Motor 1 | your ramp motor model | `ramp` |
| Motor 2 | your flywheel motor model — **plug its encoder cable into this port too** | `outtake` |
| Servo 0 | Continuous Rotation Servo | `leftServo` |
| Servo 1 | Continuous Rotation Servo | `rightServo` |
| Servo 2 | Servo | `stopper` |

### Why this layout

- **Drive motors and Pinpoint on the Control Hub:** Pedro reads them every loop, and they respond fastest there.
- **Intake and shooting on the Expansion Hub:** keeps that whole mechanism on one hub.
- **Flywheel encoder on the `outtake` port:** the stopper opens only when the flywheel reaches speed. Without the
  encoder the code never sees that speed, so it never shoots.

---

## Setting it up in the Driver Station app

1. Power on the robot with every motor, servo, sensor, the Limelight and the Expansion Hub connected.
2. **⋮** menu → **Configure Robot** → **New** → **Scan**. You should see the Control Hub, "Expansion Hub 2" and the
   Limelight (as an Ethernet device).
3. Open each hub and fill in every port from the tables above (device type + name). Rename the Limelight to `limelight`.
4. **Save** as `1S-robot`, then **Activate** it. Restart the robot if it asks.

---

## Things to know

- **Sensors: both or neither.** The ball counter turns on only if **both** `entrySensor` and `exitSensor` are
  configured (`singleshooter/subsystems/Intake.java:91`). With only one, counting stays off.
- **Two sensors of the same model need separate I2C buses**, because they share one I2C address. That's why they're on
  buses 2 and 3.
- **Odometry pods plug into the Pinpoint**, not into a hub.
- **Don't set the servo PWM range in the configuration.** The code sets 500–2500 µs on the CR servos itself
  (`Intake.java:41`).
- **Motor directions live in code**, not in the configuration: drive motors in `pedro/Constants.java`, the flywheel
  in `singleshooter/RobotConfig.java`.

---

## Checking it, in order

1. **1S Drive Motor Test:** each name moves the correct wheel.
2. **1S Scorer Test:** flywheel, ramp and stopper all move. The flywheel's measured speed should rise when it spins;
   if it stays at 0, the encoder isn't plugged into the `outtake` port.
3. **1S Stopper Test:** find `HOLD_POSITION` and `FIRE_POSITION` and put them in `Stopper.java`.
4. **1S Limelight Test:** the camera is found and sees AprilTags.

## If INIT fails

*"Unable to find a hardware device with name X"* means `X` is missing from the **active** configuration, or spelled
differently. Check the spelling and that the right configuration is activated.
