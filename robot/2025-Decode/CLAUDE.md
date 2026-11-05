# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Project Overview

This is an FTC (FIRST Tech Challenge) robot codebase for the 2025-2026 DECODE season. The project is built using **Kotlin** as the primary language with some Java components, following a **Command-Based Programming** architecture using the **FTCLib** framework. The robot uses **pedroPathing** for autonomous navigation and includes a custom Rust-based logging system.

## Build System

### Prerequisites
- Android Studio Ladybug (2024.2) or later
- Android NDK (required for Rust JNI integration)
- Rust toolchain (`rustc` and `cargo` in `~/.cargo/bin/`)
- Gradle 8.14.3+

### Common Commands

**Build the project:**
```bash
./gradlew build
```

**Build Rust libraries before building:**
```bash
./gradlew setupRustLibs
```

**Build for Android deployment:**
```bash
./gradlew assembleDebug
./gradlew assembleRelease
```

**Run tests:**
```bash
./gradlew test
```

**Build just the Rust component:**
```bash
cd TeamCode/src/main/rust/rerun
cargo build --release
```

**Clean build:**
```bash
./gradlew clean
```

## Code Architecture

### High-Level Structure

```
TeamCode/src/main/java/org/firstinspires/ftc/teamcode/
├── autonomous/      # Autonomous OpModes (FarAuto, GoalAuto, etc.)
├── teleop/          # TeleOp OpModes
│   ├── drivers/     # Competition drivers (FCMecDrive)
│   └── testers/     # Hardware testing OpModes
├── common/          # Core robot logic
│   ├── Robot.kt              # Central robot coordinator
│   ├── Constants.kt          # Robot-wide constants (@Configurable)
│   ├── RerunLogging.kt       # Rust JNI logging interface
│   └── subsystems/           # All robot subsystems
├── io/              # Hardware abstraction layer
├── pedroPathing/    # Path following integration
└── utils/           # Utility classes
```

### Command-Based Architecture

This codebase uses **FTCLib's Command-Based framework**. Key concepts:

- **Subsystems** (`SubsystemBase`): Represent robot mechanisms (Drivetrain, Shooter, Intake, etc.)
- **Commands** (`CommandBase`): Encapsulate actions that operate on subsystems
- **CommandScheduler**: Manages command execution and subsystem requirements
- **Robot.kt**: Central coordinator that instantiates subsystems and schedules commands

**Command Composition:**
- `SequentialCommandGroup` - Run commands one after another
- `ParallelCommandGroup` - Run commands simultaneously
- `ParallelRaceGroup` - Run commands in parallel until one finishes
- `.raceWith()`, `.alongWith()`, `.andThen()` - Fluent composition methods

### Core Subsystems

Located in `common/subsystems/`:

1. **Drivetrain** - Mecanum drive with field-centric control, auto-aim using PID
2. **Odometry** - Robot pose tracking using GoBilda Pinpoint sensor
3. **Shooter** - Flywheel shooter with physics-based trajectory calculation
4. **SpiceRack** - Geneva mechanism for ball indexing with color detection (Green/Purple)
5. **Intake** - Ball collection with reversible operation
6. **Transfer** - Servo-based transfer mechanism
7. **Turntable** - Rotating turret with target locking
8. **Brake** - Dual-servo brake mechanism
9. **Limelight** - AprilTag vision and motif detection (GPP, PGP, PPG)

Each subsystem follows the pattern: `[Subsystem].kt` + associated command classes.

### Hardware Abstraction Layer

**Key Abstraction:** All hardware interactions go through the `RobotIO` interface.

- **`RobotIO.kt`** - Interface defining all hardware operations (motors, sensors, servos, vision)
- **`HardwareIO.kt`** - Physical hardware implementation with:
  - **Caching** - Only sends commands when values change (performance optimization)
  - **Bulk reads** - Uses LynxModule bulk caching for faster sensor reads
  - REV Control Hub integration
  - GoBilda Pinpoint odometry
  - Limelight 3A vision processing

- **`GamepadIO.kt`** - Input abstraction with `HardwareGamepad` (real) and `DummyGamepad` (testing)

**Why this matters:** The abstraction allows for simulation, testing, and hardware swapping without changing robot logic.

### pedroPathing Integration

**pedroPathing** is a professional path-following library that uses Bezier curves for smooth autonomous navigation.

**Key files:**
- `pedroPathing/Constants.java` - Configuration (robot mass, drive constants, localizer setup)
- `pedroPathing/Pathing.kt` - Subsystem wrapper for pedroPathing's `Follower`
- `pedroPathing/FollowPedroPath` - Command to follow a `PathChain`
- `pedroPathing/Tuning.java` - Auto-tuning OpMode

**Localization:** This robot uses two-wheel odometry (Pinpoint) + IMU for pose estimation.

**Autonomous Pattern:**
```kotlin
val path = follower.pathBuilder()
    .addPath(BezierLine(Point(0.0, 0.0), Point(24.0, 24.0)))
    .build()

FollowPedroPath(pathing, path).schedule()
```

### Robot Initialization Flow

**Robot.kt** is the central coordinator:

1. **`init(hardwareMap, telemetry, opModeType)`** - Called from OpModes
   - Instantiates `RobotIO` (HardwareIO)
   - Creates all subsystems
   - Initializes Limelight, odometry

2. **`initTeleop(gp1, gp2)`** - Binds gamepad buttons to commands
   - Uses FTCLib's button binding system
   - Example: `gp1.cross.whenPressed(ToggleBrake(brake))`

3. **`run()`** - Called in OpMode loop
   - Runs `CommandScheduler.getInstance().run()`
   - Updates all subsystems and active commands

4. **`stop()`** - Cleanup when OpMode ends

### Configuration System

Uses **@Configurable** annotation from byLazar library for runtime tuning:

**`Constants.kt`** contains all robot-wide constants:
- Shooter RPM targets, ticks per rotation
- Pinpoint odometry offsets (xPodOffset, yPodOffset)
- Intake speeds
- All PID coefficients

**Access via FTC Dashboard at runtime** - no need to redeploy code to tune values.

### Custom Rust Integration

**RerunLogging** - Custom logging/visualization system:
- Rust library in `TeamCode/src/main/rust/rerun/`
- JNI interface in `common/RerunLogging.kt`
- Must build Rust component before Android build
- Provides advanced telemetry beyond standard FTC Dashboard

**Building:**
```bash
cd TeamCode/src/main/rust/rerun
cargo build --release
# Library automatically copied to src/main/jniLibs/
```

## Key Patterns and Idioms

### 1. PID Control
Most subsystems use PID controllers (from FTCLib):
```kotlin
private val pid = FController(PIDCoefficients(kP, kI, kD))
val output = pid.calculate(setpoint, measurement)
```

All PID coefficients are `@Configurable` for live tuning.

### 2. Field-Centric Drivetrain
Drivetrain uses IMU for field-oriented control:
```kotlin
if(fieldCentric) {
    val heading = hardware.imuAngles().getYaw(AngleUnit.RADIANS)
    rotX = cos(-heading) * x - sin(-heading) * y
    rotY = sin(-heading) * x + cos(-heading) * y
}
```

Toggle via `subsystem.fieldCentric = true/false`

### 3. State Machines
SpiceRack subsystem uses state machine for ball color detection and shooting sequences.

### 4. Hardware Caching
HardwareIO avoids redundant writes:
```kotlin
private fun writeMotorOnChange(name: String, value: Double, motor: DcMotorEx) {
    if(cache[name] != value) {
        cache[name] = value
        motor.power = value
    }
}
```

### 5. Physics-Based Shooting
Shooter subsystem uses trajectory physics (`computeThetaBounds`) to calculate required angle and velocity for target distance.

### 6. Vision Integration
Limelight provides:
- AprilTag detection and robot localization
- Motif detection (GPP, PGP, PPG patterns for game elements)
- Team color selection (Red/Blue alliance)

## Testing

**Unit tests** can be run with:
```bash
./gradlew test
```

Tests automatically depend on `setupRustLibs` task.

**Hardware testing OpModes** in `teleop/testers/`:
- `ColorTester` - Test color sensor
- `LimelightTest` - Test vision processing
- `OdometryTester` - Test odometry sensor
- `IntakeTester`, `ShooterTester`, etc.

## Important Files Reference

**Core:**
- `common/Robot.kt` - Central robot coordinator
- `common/Constants.kt` - All robot constants
- `io/RobotIO.kt` - Hardware interface
- `io/HardwareIO.kt` - Hardware implementation

**Main OpModes:**
- `autonomous/FarAuto.kt` - Primary competition autonomous
- `teleop/drivers/FCMecDrive.kt` - Primary TeleOp driver

**Configuration:**
- `pedroPathing/Constants.java` - Path following configuration
- `TeamCode/build.gradle` - Build configuration including Rust integration

## Git Branch Strategy

**Main branch:** `main`

Always create feature branches for development work. See git status for current branch.

## FTC SDK Version

This project uses **FTC SDK 11.0** (20250827-105138) for the DECODE (2025-2026) season.

**Key SDK features used:**
- DECODE AprilTag library
- GoBilda Pinpoint odometry support
- Color processing for ARTIFACT_GREEN and ARTIFACT_PURPLE
- Limelight 3A integration

## Third-Party Dependencies

**Core frameworks:**
- `org.ftclib.ftclib:core:2.1.1` - Command-based framework
- `com.pedropathing:ftc:2.0.3` - Path following
- `com.bylazar:telemetry:1.0.5` - Enhanced telemetry
- `com.bylazar:fullpanels:1.0.12` - Dashboard integration

**Utilities:**
- `org.apache.commons:commons-math3:3.6.1` - Math utilities
- `org.joml:joml:1.10.8` - Vector/matrix math

**Simulation (test only):**
- `lwjgl` - OpenGL bindings
- `ode4j` - Physics engine

## Custom Skills

This project includes custom Claude Code skills located in `.claude/skills/`:

### pedroPathing Skill (`.claude/skills/pedropathing/`)
- Expert guidance on creating autonomous paths with pedroPathing v2.0
- Complete API reference for PathBuilder, Follower, and path following
- Examples for all common autonomous patterns
- Integration with FTCLib command-based architecture
- Bezier curves, callbacks, speed control, and constraints

### Limelight 3A Skill (`.claude/skills/limelight3a/`)
- Comprehensive Limelight 3A vision camera integration
- AprilTag detection and robot localization (MegaTag/MegaTag2)
- FTC API reference for Limelight3A class and LLResult
- Coordinate transformation patterns
- Motif detection (GPP, PGP, PPG)
- Vision-odometry fusion strategies
- Pipeline configuration and troubleshooting

Claude will automatically use these skills when working with pedroPathing or Limelight 3A.

## Important Notes

- **Kotlin is primary language** - Most code is in Kotlin, use Kotlin idioms when contributing
- **Never bypass RobotIO** - All hardware access must go through the abstraction layer
- **Build Rust before testing** - Run `setupRustLibs` if Rust code changes
- **Use @Configurable** - Make constants configurable for easy tuning
- **Follow command pattern** - All robot actions should be commands, not raw subsystem calls
- **Test with hardware testers** - Use OpModes in `teleop/testers/` for isolated component testing
