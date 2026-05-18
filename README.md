# The-Final-Repo-Ever — Robot Code Documentation

> **FOR NEXT YEAR'S TEAM**: Read this carefully. This code won competitions. It works. But it needs caretakers. Here's everything you need to know.

---

## 🏗️ Architecture Overview

This robot uses a **two-layer software stack**:

| Layer | Technology | Purpose |
|---|---|---|
| **Navigation** | Pedro Pathing | Path following, pose estimation, autonomous movement |
| **Control** | NextFTC | Command-based framework for subsystems, bindings, opmodes |

**Key concept**: Pedro Pathing handles *where* the robot goes. NextFTC handles *what the robot does* (shooter, intake, etc.) while it gets there.

### Key Docs
- **NextFTC Framework**: `nextftc.dev` — command-based architecture, subsystems, components
- **Pedro Pathing**: Built-in `Tuning` opmode (read the Java source in `pedroPathing/Tuning.java`) — contains full documentation for all tuning modes
- **FTC SDK Docs**: `ftc-docs.firstinspires.org`

---

## 📁 Directory Structure

```
TeamCode/src/main/java/org/firstinspires/ftc/teamcode/
├── pedroPathing/          # Pedro Pathing navigation
│   ├── Constants.java     # GLOBAL tuning values (ZPA, PID, velocities)
│   ├── Tuning.java        # Interactive tuning opmode + ALL documentation
│   └── Auton/             # Autonomous programs
│       ├── CloseBlue.kt   # 8-ring blue auto (starts close to goal)
│       ├── CloseRed.kt    # 12-ring red auto
│       ├── FarBlue12.kt   # 12-ring blue auto (starts far from goal)
│       └── FarRed12.kt    # 12-ring red auto
└── Next/                  # NextFTC command framework
    ├── Constants.kt       # Robot-specific constants (field, shooter, hood, etc.)
    ├── Lower/             # Low-level subsystems
    │   ├── Drive.kt       # Pose tracking, distance/angle math, SOTM
    │   ├── Intake.kt      # Roller intake motor
    │   └── Gate.kt        # Shooting gate servo
    ├── Shooter/           # Shooting mechanisms
    │   ├── Flywheel.kt    # Dual flywheel with PID/FF velocity control
    │   ├── Hood.kt        # Angle-adjustment servo (close/mid/far presets)
    │   └── Turret.kt      # Rotating turret with auto-aim + Limelight
    ├── AutoAim/           # Auto-aim system
    │   ├── AutoAim.kt     # Unified aim + flywheel + hood coordinator
    │   └── Commands.kt    # Pre-built command groups for shooting
    └── TeleOp/            # Driver control programs
        ├── TeleOpBlue.kt  # Blue alliance teleop
        └── TeleOpRed.kt   # Red alliance teleop
```

---

## ⚙️ Pedro Pathing — Navigation System

### What It Does
Pedro Pathing is a **path-following** system. You give it a path (list of waypoints with headings), and it drives the robot along that path while correcting for drift using odometry.

### Core Files

**`Constants.java`** — Global drivetrain tuning. This is the most important file on the robot.
- `followerConstants` — PID/FF coefficients, ZPA, mass
- `pathConstraints` — Max velocity, acceleration, jerk
- `driveConstants` — Motor names, directions, speed coefficients
- `localizerConstants` — GoBilda Pinpoint odometry pod placement

**`Tuning.java`** — The most important file to understand. It contains:
- **Every tuning opmode** with full documentation
- **Step-by-step instructions** for each tuner
- **How to interpret results** and where to put them

### Tuning Workflow (Do This Every Year)

**ALWAYS run these in order:**

1. **Localization Test** — Verify pose is accurate before tuning anything
2. **Forward/Lateral Tuner** — Ticks-to-inches for odometry pods
3. **Turn Tuner** — Heading ticks-to-radians
4. **Velocity Tuners** (Forward, Lateral) — Empirical X/Y max velocities
5. **ZPA Tuners** (Forward, Lateral) — Natural deceleration rates
6. **PIDF Tuners** (Translational, Heading, Drive) — Fine-tune following

Run velocity and ZPA tuners **multiple times on a full battery** and average results.

### Key Concepts

**PathChain vs Path**: A `PathChain` is multiple paths joined together. Each individual path uses either `BezierLine` (straight line) or `BezierCurve` (curved). Heading interpolation can be `setLinearHeadingInterpolation` (smooth rotation) or `setConstantHeadingInterpolation` (hold heading).

**Pose**: `{x, y, heading}` — heading is in radians. Pedro uses radians, not degrees.

**Follower**: The main object that follows paths. Call `follower.update()` every loop.

---

## 🔫 Shooter System

### Flywheel (`Flywheel.kt`)
Dual motors (`Fly1`, `Fly2`) in a `MotorGroup`.

**Control**: PID + Feedforward (KV/KA/KS). The code uses filtered velocity (exponential moving average) to reduce noise. Voltage compensation is applied automatically.

**Presets** (values are in ticks/second, not RPM — this was a source of bugs early on):
- `close` → 1200 t/s
- `mid` → 1500 t/s
- `far` → 1900 t/s

**Tuning**: Start with KV only (set KP, KI, KD to 0). Increase KV until it reaches target but oscillates. Then add small KP to reduce overshoot. Add KD to dampen.

### Hood (`Hood.kt`)
Single servo controlling launch angle.

**Presets**:
- `HOOD_CLOSE = 0.0`
- `HOOD_MID = 0.5`
- `HOOD_FAR = 0.7`

**Distance-based auto-adjust**: When in AUTO mode, hood automatically selects preset based on distance to goal. `DISTANCE_CLOSE_THRESHOLD = 0.862m`, `DISTANCE_MID_THRESHOLD = 2.587m`.

### Turret (`Turret.kt`)
Rotating turret with PID control. Limelight integrates for AprilTag tracking.

**States**: `IDLE`, `MANUAL`, `LOCKED`, `RESET`

**LOCKED mode**: Turret continuously tracks the goal using pose math (not Limelight by default). It accounts for robot heading and uses `angleOffsetRad` for calibration nudge.

**Nudge system**: D-pad left/right adjusts `angleOffsetRad` in 1° increments. Useful for compensating for systematic aiming errors.

**Alliance switching**: Set `Turret.alliance = Turret.Alliance.RED/BLUE` to switch goal X position.

### Gate (`Gate.kt`)
Simple servo. `GATE_OPEN = 0.0`, `GATE_CLOSED = 1.0`. 500ms delay between gate open and next shot (allows disk to fall into flywheel).

---

## 🚗 Drive / Localization (`Drive.kt`)

This is a **data source**, not a controller. It reads from Pedro and provides utility methods.

**Key outputs**:
- `currentX`, `currentY`, `currentHeading` — from Pedro follower
- `distanceToGoal()` / `distanceToGoalMeters()`
- `angleToGoal()` — field-frame angle to goal
- `angleToGoalRobotFrame()` — accounts for robot heading and turret offset
- `isInShootingZone()` — barycentric check against triangle zones defined in `Constants.kt`
- `velocityX`, `velocityY` — velocity in inches/second

### Shooting on the Move (SOTM)

When the robot is moving while shooting, the target moves relative to the robot. SOTM compensates by predicting where the goal will be:

```
virtualGoal = actualGoal + robotVelocity * TIME_OF_FLIGHT
TIME_OF_FLIGHT = 0.8s (for far shots)
```

AutoAim detects SOTM when `robotSpeed > sotmVelocityThreshold = 6.0 in/s` and switches to virtual goal targeting.

---

## 🎯 Auto-Aim (`AutoAim.kt`)

Unified aiming system. When enabled, it continuously:
1. Reads velocity from Drive
2. Chooses real or virtual goal
3. Calculates distance → flywheel velocity + hood position
4. Commands Flywheel and Hood

**`enabled` flag**: Must be set true to activate. Can toggle based on game phase.

---

## 📋 Autonomous Programs

### Naming Convention
`<rings>-<color>-<position>`

Example: `8-Blue-Close` = 8 rings, blue alliance, starts close to goal

### AutoBlueClose8 (8 rings)
- **Starting pose**: (21.714, 124.190, 144°)
- **Pattern**: Shoot → Intake → Score (repeat 3x) → Leave
- **Parallel race**: Intake runs while driving to next intake point (no gate, just intake motor)
- **Uses**: `midInit()` → 1400 t/s flywheel, hood mid, turret locked

### AutoRedClose (12 rings)
- **Starting pose**: (122.952, 122.857, 35°)
- **Pattern**: Shoot → Intake+Gate → Score (x3) → Final intake → Score
- **Gate intake**: Robot arrives, then gate opens for timed intake (more controlled)

### Far Blues/Reds (12 rings each)
- **Blue Far**: Starts at (56, 9, 180°) — drives toward low wall
- **Red Far**: Starts at (87, 9, 0°) — drives toward high wall
- **Pattern**: Shoot preloaded → 3x intake/score cycles → leave
- **Uses**: `farInit()` → 1900 t/s flywheel, hood far, turret locked

### Tuning for New Fields
All autonomous paths are hardcoded with specific coordinates. If the field layout changes (new starting positions, different goal locations), you'll need to:
1. Re-survey the field for correct coordinates
2. Update `FieldConstants` in `Constants.kt` (goal positions, shooting zone triangles)
3. Update all path waypoints in each autonomous file

---

## 🎮 TeleOp Control Mapping

### Gamepad 1 — Drivetrain + Intake
| Input | Action |
|---|---|
| Left stick | Field-relative mecanum drive |
| Right stick X | Rotation |
| Right trigger | Intake run |
| Left trigger | Intake reverse |
| Cross (A) | Gate open (while held) / close (when released) |

### Gamepad 2 — Shooter
| Input | Action |
|---|---|
| D-pad Up | Flywheel mid (1500 t/s) + hood mid |
| D-pad Down | Flywheel far (1900 t/s) + hood far |
| D-pad Left | Turret nudge left (1°) |
| D-pad Right | Turret nudge right (1°) |
| Square | Reset pose to predefined location |
| Triangle | Reset turret to center |

### Pedro Driver Controlled
The `PedroDriverControlled` class handles field-relative driving. It takes raw stick values and converts them to field-relative motion using the robot's current heading. The `false` parameter at the end disables heading hold during driver control.

**Blue vs Red**: Stick directions are negated in Red to account for the rotated starting heading.

---

## 🔧 Constants Reference

### `Constants.kt` (NextFTC)
| Constant | Value | Notes |
|---|---|---|
| `FIELD_SIZE` | 144.0 in | Full field side length |
| `GOAL_Y` | 144.0 in | Goal center Y |
| `FLYWHEEL_CLOSE_RPM` | 1000.0 | But code uses as ticks/s |
| `FLYWHEEL_MID_RPM` | 1500.0 | |
| `FLYWHEEL_FAR_RPM` | 1900.0 | |
| `DISTANCE_CLOSE_THRESHOLD` | 0.862 m | |
| `DISTANCE_MID_THRESHOLD` | 2.587 m | |
| `TIME_OF_FLIGHT` | 0.8 s | SOTM prediction time |

### `Constants.java` (Pedro Pathing)
| Constant | Value | Notes |
|---|---|---|
| `forwardZeroPowerAcceleration` | -36.46 | Empirical from tuner |
| `lateralZeroPowerAcceleration` | -52.58 | Empirical from tuner |
| `translationalPIDFCoefficients` | (0.3, 0, 0.04, 0) | |
| `headingPIDFCoefficients` | (0.2, 0, 0.1, 0.01) | |
| `drivePIDFCoefficients` | (0.025, 0, 0.00001, 0.6, 0.01) | FilteredPIDF |
| `xVelocity` | 59.4 | Empirical from tuner |
| `yVelocity` | 48.57 | Empirical from tuner |
| `mass` | 11 kg | Robot weight for FF |

---

## 🔍 Common Issues & Debugging

### Robot drifts during autonomous
→ Run Localization Test. If pose is wrong: check odometry pod placement in `localizerConstants`, re-run forward/lateral tuners.

### Flywheel oscillates / overshoots
→ Reduce KV slightly, add small KP. Check battery voltage — voltage compensation can cause issues if battery is low.

### Turret oscillates when locked
→ Lower `kP` in Turret (try 0.5 instead of 0.8). Check that `angleOffsetRad` isn't accumulating over time.

### Autonomous paths don't align with field
→ **All coordinates are hardcoded**. Field changes = update waypoints. Check `FieldConstants` too.

### SOTM not working
→ Verify `Drive.velocityX/Y` is being calculated (check `periodic()` in Drive.kt). Verify `sotmVelocityThreshold` is not too high.

### Robot doesn't shoot straight
→ Use turret nudge (D-pad left/right) to correct. If consistently off in one direction, check `angleOffsetRad` initialization or alliance switching.

---

## 🧪 Tuning Guide

### Step 1: Localization Verification
Run `Localization Test` from the Tuning menu. Drive the robot around the field and verify the drawn robot matches actual position. If it drifts, check:
- Odometry pod wheel condition (dirty/damaged wheels cause huge drift)
- Encoder resolution setting matches actual pods
- Pod placement matches `localizerConstants` (forwardPodY = 4.0 in, strafePodX = -5.25 in)

### Step 2: Velocity Measurement
Run `Forward Velocity Tuner` and `Lateral Velocity Tuner`. These measure actual robot top speeds. Results go into `MecanumConstants.xVelocity` and `yVelocity`.

**Tip**: Run 3-5 times on a full battery and average the results.

### Step 3: ZPA Measurement
Run `Forward Zero Power Acceleration Tuner` and `Lateral Zero Power Acceleration Tuner`. These measure how quickly the robot decelerates when you cut power. Results go into `FollowerConstants.forwardZeroPowerAcceleration` and `lateralZeroPowerAcceleration`.

**This is critical** for clean path endings — if ZPA is wrong, paths will overshoot or abort early.

### Step 4: PIDF Tuning
After velocities and ZPA are set, tune PIDFs:
1. `Translational Tuner` — tests sideways correction (KP only, no KD)
2. `Heading Tuner` — tests rotation correction
3. `Drive Tuner` — tests forward speed control
4. `Line Tuner` — tests all PIDFs together
5. `Centripetal Tuner` — tests turns and curves

### Step 5: Path Tuning
With good PID values, autonomous paths should follow accurately. If paths still don't match reality:
- Check path waypoints against surveyed field coordinates
- Verify heading interpolation is correct for each segment
- For tight turns, try adding more intermediate waypoints instead of one sharp curve

---

## 📚 External Resources

| Resource | URL |
|---|---|
| NextFTC Docs | `nextftc.dev` |
| NextFTC GitHub | `github.com/NextFTC/NextFTC` |
| Pedro Pathing GitHub | `github.com/Pedro-Pathing` |
| Pedro Pathing Docs | `v0.nextftc.dev/user-guide/pedropathing` |
| FTC SDK Docs | `ftc-docs.firstinspires.org` |
| FTC Game Manual | Check the official game documentation for field specs and goal dimensions |

---

## 🚨 Major Caveats

1. **Flywheel units**: The constants file defines `FLYWHEEL_CLOSE_RPM = 1000.0` etc., but the code treats these as **ticks/second**, not RPM. This inconsistency exists in the codebase — be aware when tuning.

2. **Coordinates are hardcoded**: Every autonomous has coordinates baked in. If the field changes, you must update each autonomous manually.

3. **Alliance switching**: Set `Turret.alliance` in `onInit()` of each opmode. If you forget, the turret will track the wrong goal X coordinate (blue vs red).

4. **Turret persistence**: `Turret.poseSave.hasAutonData` is set during `onStop()` of autonomous to preserve encoder position for TeleOp. If this doesn't get cleared properly between matches, the turret will be confused. It's cleared in `TeleOp.onStop()`.

5. **SOTM threshold**: `sotmVelocityThreshold = 6.0 in/s` — if your robot moves slower than this while shooting, SOTM will never activate. Tune this based on actual game performance.

---

## 🏆 Competition Checklist

Before every competition:
- [ ] Run all velocity tuners (3 runs each, average results)
- [ ] Run all ZPA tuners (3 runs each, average results)
- [ ] Verify localization is accurate
- [ ] Verify flywheel RPM vs actual ticks/s relationship
- [ ] Confirm turret nudge is working
- [ ] Test auto-aim range detection
- [ ] Verify gate timing (500ms delay is still valid?)
- [ ] Check battery voltage compensation
- [ ] Confirm all motor directions are correct after any hardware changes
- [ ] Test all 4 autonomous programs on actual field

---

*Maintained by: Evan Matute / Team 10158-inspired architecture*
*Last updated: May 2026*