# Tank Drive (Command-Based, SPARK MAX + Brushed CIMs)

## Setup
This folder is a complete WPILib 2026 project (GradleRIO 2026.2.1, REVLib 2026.0.5), ready to open in WPILib VS Code.
1. Set your team number: **WPILib: Set Team Number**, or edit `teamNumber` in `.wpilib/wpilib_preferences.json`.
2. Set the CAN IDs in `Constants.java` to match your SPARK MAXes. Check them in the REV Hardware Client.
3. **WPILib: Deploy Robot Code**.

## File map
| File | What it does |
|---|---|
| `Constants.java` | Every tunable number: CAN IDs, speeds, controller choice |
| `subsystems/DriveSubsystem.java` | Sets up the 4 motor controllers and turns speed/turn into motor output |
| `RobotContainer.java` | Reads the controller and connects it to the drivetrain |
| `commands/Autos.java` | Timed autonomous routine |
| `Robot.java` | Runs the command scheduler (you rarely touch this) |

## First power-on checklist (robot ON BLOCKS, wheels off the ground)
1. Deploy. The first boot wipes and re-saves every SPARK MAX's settings, which clears any leftover limit switch, soft limit or follower settings.
2. Push the stick slightly forward. **Both** sides should spin forward.
   - Both spin backward: swap `LEFT_INVERTED` and `RIGHT_INVERTED`.
   - Robot would spin in place: flip just one of them.
3. Push the stick right. Left wheels go forward and right wheels go backward (the robot turns right).
4. Open Elastic or SmartDashboard and look under `Drive/`. Each controller shows its output, current, firmware, limit switch states and faults.
   - **Firmware blank:** no controller answers at that CAN ID.
   - **Leader and follower outputs with opposite signs:** that side's motors are fighting.
   - **A "Limit Pressed" that reads true:** that input is blocking one direction.
   If a number changes but that side's wheels don't move, the problem is hardware or a CAN ID, not code.
5. Lower `MAX_SPEED` in `Constants.java` for brand-new drivers.

## Switching controllers
In `Constants.OIConstants`, set `USE_XBOX`:
- `true` = Xbox: left stick drives forward and back, right stick turns.
- `false` = flight stick: tilt forward and back to drive, tilt left and right to turn (or set `FLIGHT_STICK_USE_TWIST = true` to turn by twisting).

## Motor test mode (run one motor at a time)
Use this to find a dead motor, a motor wired backwards, or two motors fighting.
1. **Robot on blocks.** In the Driver Station, choose **Test** mode and enable.
   All motors switch to coast and stop following each other. Nothing moves until you hold a button.
2. **Hold a button to pick ONE motor.** Then push the stick forward or back to set its power (maximum 30%).

   | Motor | Flight stick | Xbox |
   |---|---|---|
   | CAN ID 1 (right leader) | button 7 | A |
   | CAN ID 2 (right follower) | button 8 | B |
   | CAN ID 3 (left leader) | button 9 | X |
   | CAN ID 4 (left follower) | button 10 | Y |

3. In Elastic, `Drive/Test/Running` shows which motor is running. Each motor's Output and Amps are under `Drive/`.
4. For each motor, write down which way the wheels spin and the amps, both pushing the stick forward and pulling it back.
   - **Two motors on the same side spin the wheels opposite ways:** one motor's wires are reversed.
   - **Output shows a number but 0 A and nothing spins:** that motor isn't connected or is dead.
   - **High amps but the wheels barely move:** something is binding mechanically.
5. Disable or switch modes when done. The normal driving settings come back automatically.

## Fixing directions from the dashboard (no redeploy needed)
Every direction setting is a switch you can flip in Elastic while the robot is on. Changes apply right away and are saved on the roboRIO.
In Elastic: **Add Widget → Preferences**, then drag in these five and show each one as a **Toggle Switch**:

| Setting | What flipping it does |
|---|---|
| `Drive Left Side Inverted` | Reverses one side (both of its motors) |
| `Drive Right Side Inverted` | Reverses the other side |
| `Drive Left Follower Opposite` | Fixes the two motors on one side fighting each other |
| `Drive Right Follower Opposite` | Same, for the other side |
| `Drive Reverse Turning` | Reverses turning only |

Also add `Drive/LEFT MOTORS FIGHTING` and `Drive/RIGHT MOTORS FIGHTING` (under SmartDashboard).

**Do these in order, robot ON BLOCKS, Teleop enabled, small stick movements:**
1. **Fighting check:** push the stick gently forward for 1–2 seconds.
   - If a **FIGHTING** alarm turns on (or both motors on one side show 30+ amps), let go and flip that side's **Follower Opposite**. Repeat until neither alarm turns on and each motor draws about 5–15 A.
2. **Forward check:** push the stick forward. Both sides should spin the robot **forward**.
   - If a side spins backward, flip one of the **Side Inverted** switches. If the wrong side changed, flip it back and flip the other one.
3. **Turning check:** twist the stick right. The left wheels should go forward and the right wheels backward, so the robot turns right.
   - If it's the other way around, flip **Drive Reverse Turning**.

Write down the final five values. If the roboRIO is ever replaced or reimaged, put them into `Constants.java`, because the values in `Constants.java` are only used the first time.
