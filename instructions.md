# Manitoulin Metal FRC 6865

This is the 2026 FRC robot code for Manitoulin Metal Team 6865.

Language: Java
Framework: WPILib
Architecture: AdvantageKit / LoggedRobot
Drive: Swerve
Drive motors: Kraken X60 / TalonFX
Vision: Limelight
Path planning: PathPlanner
Simulation: AdvantageScope
Logging: AdvantageKit

## Important Rules

Do not introduce a new architecture unless explicitly requested.

Prefer modifying the existing subsystem/IO/command structure.

Do not duplicate existing constants.

Use the existing Constants classes.

Do not hardcode tuning values inside commands or subsystems
when an existing Constants value can be used.

Preserve AdvantageKit logging conventions.

Do not remove logging merely to make code compile.

Do not change CAN IDs, device buses, camera names,
or physical offsets unless explicitly instructed.

## Vision

The robot has separate front and rear Limelight cameras.

FRONT CAMERA:
- Used for field pose estimation
- Used for shooting
- Used for AprilTag field localization

REAR CAMERA:
- Used for docking/climbing
- Should not replace front-camera field pose estimation

Docking uses target-space information from the rear camera.

Do not merge front and rear vision responsibilities
without explicitly explaining the consequences.


## DockToClimb

DockToClimb is driver-triggered.

The docking target is derived differently in simulation
and on the real robot.

Real robot:
- rear Limelight
- fiducial ID
- BotPose_TargetSpace

Simulation:
- AprilTag field pose
- robot pose
- calculated target transform

Preserve this distinction.

## Do Not Change Without Asking

Do not change:

- CAN IDs
- CAN buses
- motor inversion
- encoder offsets
- robot dimensions
- camera transforms
- AprilTag field
- drivetrain gearing
- wheel radius
- robot mass
- MOI
- PathPlanner configuration
- controller mappings
- alliance-specific AprilTag logic
- simulation behaviour

unless the user explicitly asks for that change.

## Build and Deployment

After Java changes, prefer validating with the project's
Gradle build.

Do not deploy to the physical robot unless explicitly requested.

Do not assume that successful compilation means the robot
behaviour is correct.

For robot deployment, use the WPILib deployment workflow.

Simulation should be used when appropriate before physical testing.

## Physical Robot

Drive:
- MK4i L3
- Kraken X60 drive motors
- Kraken X60 rotation motors
- Drive CAN bus: DriveCanivore

Vision:
- Limelight 3G
- Front camera
- Rear camera

Robot mass:
74.088 kg

MOI:
6.883

Coefficient of friction:
1.2

## Controllers

Driver:
port 0

Operator:
port 1

Driver Y:
DockToClimb

Driver X:
setXLock

Driver B:
reset Gyro

Do not:
deploy
git push
git reset
git clean
file deletion
robot interaction
