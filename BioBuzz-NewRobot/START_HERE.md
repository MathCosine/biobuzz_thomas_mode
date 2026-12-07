# BioBuzz Robot Code: START HERE

## 1. Open it

1. Unzip. In Android Studio: **File → Open** → pick the `BioBuzz-NewRobot` folder (the one with `settings.gradle`). Wait for Gradle sync to finish.
2. Connect to the Control Hub (USB or Wi-Fi), press the green **Run** button.
3. On the Driver Station the programs are in 3 groups: **Competition**, **Tuning**, **Pedro Pathing**.

Hardware names in the robot configuration must stay the same as before:
`fl fr rl rr shootMotor intakeMotorR intakeMotorG kicker pollenGate lastPollen odo limelight-camera`

## 2. Set-up order (do once, about an hour)

| # | Run this | What you do | Put results in |
|---|---|---|---|
| 1 | **Tune: Hardware Check** | Wheel directions, odometry directions, camera distance vs tape measure | `RobotConfig` (the flips) |
| 2 | (tape measure) | Camera position + height, goal tag height | `RobotConfig` CAMERA section |
| 3 | **Tune: Servo Positions** | Find kicker / gate / lastPollen numbers | `RobotConfig` FEEDER SERVOS |
| 4 | (watch the robot) | Check the firing recipe matches how your robot feeds (see section 7) | `RobotConfig` FIRING RECIPE |
| 5 | **Tune: Flywheel Calibrate** | Takes 20 s, shows 2 numbers | `SHOOTER_kV`, `SHOOTER_kS` |
| 6 | **Tune: Shooter** | Shoot from every ~12 in, press **A** to save each good RPM | Saved on the robot automatically |
| 7 | (slow-mo video) | Ball flight time at 3-4 distances (only needed for moving shots) | `ShotTable.FLIGHT_TIME_TABLE` |
| 8 | **TeleOp BLUE / RED** | Drive and shoot | |
| 9 | **Tuning** (Pedro group) | Pedro Pathing tuning, then measure auto positions | `pedroPathing/Constants`, `RobotConfig` AUTONOMOUS |

## 3. Driver controls (TeleOp)

**Gamepad 1 (driver)**

| Button | Does |
|---|---|
| Left stick / right stick | Drive / turn |
| Right bumper (hold) | Slow mode |
| **Left trigger (hold)** | AIM: robot turns to the goal, flywheel spins up |
| **Right trigger (hold)** | FIRE WHEN READY: aims, fires each ball only when it's safe |
| Y | Force fire 1 ball now (skips all checks) |
| A | Intake on/off (turning it on resets the ball count) |
| B (hold) | Spit balls out |
| X | Flywheel on/off (keep it spinning between shots) |
| D-pad up/down | RPM trim ±25 (balls short/long all match) |
| D-pad left/right | Aim trim ±0.5° |
| BACK | Field-centric: "robot's current direction = away from me" |

Pushing the turn stick hard always overrides auto-aim.

**Gamepad 2 (operator, manual backup):** X kicker · Y gate · Left bumper lastPollen · A reset ball count · B force fire · D-pad up/down RPM trim

**Controller light** (PS4/PS5 controllers only):

| Color | Meaning |
|---|---|
| 🟢 Green | LOCKED: standing still in the sweet spot, all 4 should go in |
| 🟡 Yellow | READY: OK to shoot (can be while moving) |
| 🔴 Red | Not ready (screen says why) |
| 🟣 Purple | No goal: camera hasn't seen the goal recently |

Short rumble = just became ready.

## 4. Where to put data

| Data | Where |
|---|---|
| Distance → RPM | **Tune: Shooter** (press A). Saved on the robot, used automatically. Or type into `ShotTable.java` |
| Ball flight time, "sweet spot" range | `config/ShotTable.java` |
| Everything else | `config/RobotConfig.java` |
| Live changes while testing | Robot Wi-Fi → `http://192.168.43.1:8001` → Configurables → RobotConfig (forgotten on restart: copy good values back into the file) |

The TeleOp init screen says which shot table it's using (robot file or ShotTable.java).
**Tune: Shooter** → BACK twice erases the robot file.

## 5. How the code works

**The loop.** Every program does setup, waits for START, then repeats ~100×/second:
read sensors → decide → set motors → update the screen. Nothing ever pauses the loop
(no `sleep`), so driving, aiming and the flywheel all keep working while a ball is being fired.

**Flywheel (`Shooter.java`): why the 4th ball was weak.** Each ball takes speed out of the wheel.
The old code fed balls on a timer, so each one left slower than the last. It also used the hub's
built-in control with no battery adjustment. New code:
- Works out the power the wheel needs from the battery voltage (`kV`, `kS`) and adds a bit more if the wheel is slow (`kP`)
- More than 120 RPM too slow → full power until it catches up
- Fire-when-ready waits until the wheel is back within 50 RPM before releasing the next ball

Tested in a simulation with guessed numbers for your flywheel (2800 RPM target):

| | Ball 1 | Ball 2 | Ball 3 | Ball 4 |
|---|---|---|---|---|
| Old setup | 2655 | 2470 | 2366 | **2307** |
| New code | 2755 | 2755 | 2755 | **2755** |

Same problem you saw, and the fix. With a slow-to-spin-up flywheel the boost also cut the 4-ball volley time about in half (1.8 s instead of 3.5 s). Real numbers will differ; the Tune: Shooter log shows yours.

**The brain (`ShotSolver.java`).**
- *Goal memory:* when the camera sees the goal tag, the goal gets pinned on the odometry map. If the camera loses it (turning, robot in the way), odometry still knows where it is.
- *Shooting on the move:* the ball keeps the robot's speed. Driving left → ball drifts left. So it aims at a "virtual goal" = real goal − (robot speed × ball flight time), and uses the RPM for that distance.
- *Ready check:* goal seen recently · distance inside your table · aimed (looser when close, tighter when far) · not spinning · not too fast · flywheel at speed. The screen lists whatever's failing.

**Speed-ups** (loop time shows on screen, aim for under 15 ms):
- Bulk reads: one message per hub per loop instead of one per sensor
- Motor/servo commands are only sent when the value changes
- Battery is read every 10th loop
- Removed the second camera (webcam) and the web server

## 6. File map (`TeamCode/src/main/java/org/firstinspires/ftc/teamcode/`)

| File | What it is |
|---|---|
| `config/RobotConfig.java` | Every setting |
| `config/ShotTable.java` | Shooting data |
| `opmodes/MainTeleOp.java` | The competition TeleOp (BLUE/RED files just pick a side) |
| `opmodes/AutoBase.java` | Auto: drive to shooting spot, shoot all, park (BLUE/RED files pick a side) |
| `shooting/ShotSolver.java` | The brain: goal memory, moving shots, ready check, aim |
| `shooting/DriverLights.java` | Controller light + rumble |
| `subsystems/Drivetrain.java` | Mecanum wheels |
| `subsystems/Odometry.java` | Pinpoint position + speed |
| `subsystems/LimelightVision.java` | Camera → where the goal is |
| `subsystems/Shooter.java` | Flywheel speed control |
| `subsystems/Feeder.java` | Kicker / gate / lastPollen firing steps |
| `subsystems/Intake.java` | Intake motors |
| `tuning/*.java` | The 4 "Tune:" programs |
| `util/*.java` | Lookup table, file saving, logging, alliance |
| `pedroPathing/` | Pedro Pathing settings + its tuning menu |

## 7. Guesses: check these first

1. **Firing recipe.** Balls 1-3: kicker pushes. Ball 4: lastPollen pushes. Gate stays open (like your old code). If your robot feeds differently, change `FIRING RECIPE` in RobotConfig (or the steps in `Feeder.java`).
2. **AprilTag IDs** 20 (blue goal) and 24 (red goal), copied from the old code. Check this season's manual.
3. **Camera and tag heights / position:** placeholders.
4. **Directions:** shooter reversed, left wheels reversed, intakeMotorR reversed (all copied from the old code).
5. **Auto positions** are placeholders. Pedro needs tuning plus the robot's mass in `pedroPathing/Constants.java`.
6. **Shot table** in ShotTable.java is placeholder numbers until you run Tune: Shooter.

## 8. If something's wrong

| Problem | Fix |
|---|---|
| Crash on INIT: "unable to find hardware device" | Name in the robot configuration doesn't match section 1 |
| Always purple / "no goal" | Hardware Check: is the camera connected and seeing tags? Pipeline 4? 3D turned on in the Limelight pipeline? Tag IDs right? |
| Distance doesn't match the tape measure | Fix `CAMERA_HEIGHT_IN` / `GOAL_TAG_HEIGHT_IN` |
| Auto-aim turns the wrong way | Hardware Check: turning left must make heading go UP |
| Robot drifts in auto-aim / overshoots | Lower `AIM_kP`, raise `AIM_kD` |
| Flywheel speed wobbles | Lower `SHOOTER_kP` |
| Flywheel overshoots after a shot | Raise `SHOOTER_BOOST_RPM` |
| Shots always miss to one side | `AIM_TRIM_DEG` (+ = aims more left) |
| All shots short or all long | D-pad RPM trim during the match, then re-run Tune: Shooter |
| Want to see the RPM during a volley | Tune: Shooter logs it to `FIRST/BioBuzz/shooter_<date>.csv` on the Control Hub. Open in Google Sheets → line chart |

## 9. Fixed from the old code

- TeleOp can now drive (old ShooterTest never powered the wheels)
- Odometry is updated every loop (it never was)
- Pedro odometry offsets were millimeters labeled as inches (67 in instead of 2.6 in)
- Battery compensation finished (it was started but unused)
- The left/right trigger servo commands were overwritten every loop
- Build fix: Pedro/Panels libraries moved into `TeamCode/build.gradle`. In the shared file they broke the full app build (compiled against an Android version that's too old).

The old code isn't in this zip; it's still in the GitHub repo.
