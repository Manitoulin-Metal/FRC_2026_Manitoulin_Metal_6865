package frc.robot.commands;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.Constants;
import frc.robot.Constants.Intake;
import frc.robot.Constants.IntakeDeploy;
import frc.robot.subsystems.ClawSubsystem;
import frc.robot.subsystems.IntakeDeploySubsystem;
import frc.robot.subsystems.KickerSubsystem;
import frc.robot.subsystems.LEDSubsystem;
import frc.robot.subsystems.ShooterSubsystem;
import frc.robot.subsystems.WhipSubsystem;
import java.util.function.Supplier;

public final class ShooterCommands {

  private ShooterCommands() {}

  /**
   * Timed shoot sequence: run shooter and kicker in parallel, then stop both. * /** shoot + whip
   */

  // temporary command for testing shooter velocity and kicker logic without the whip or intake
  // deploy shake
  public static Command toggleTestShootAtSpeed(
      ShooterSubsystem shooter, KickerSubsystem kicker, double shooterRps) {

    return Commands.startEnd(
            // START
            () -> {
              shooter.runShooter(shooterRps);
            },

            // END
            () -> {
              shooter.stopShooter();
              kicker.stop();
            },
            shooter,
            kicker)
        .andThen(
            Commands.run(
                () -> {
                  boolean atSpeed = shooter.atTarget();

                  System.out.println(
                      "Velocity="
                          + shooter.getVelocityRps()
                          + " Target="
                          + shooterRps
                          + " AtTarget="
                          + atSpeed);

                  if (atSpeed) {
                    kicker.setKicker(0.5);
                  } else {
                    kicker.stop();
                  }
                },
                kicker));
  }

  public static Command shootWithWhipAndShake(
      ShooterSubsystem shooter,
      WhipSubsystem whip,
      KickerSubsystem kicker,
      IntakeDeploySubsystem,Intake
      LEDSubsystem led,
      double shooterRps) {

    return Commands.runOnce(
            () -> {
              Intake.shake();

              // shooter spin-up state
              led.requestState(LEDSubsystem.LEDState.SHOOTER_READY);
            },
            claw)
        .andThen(
            Commands.parallel(

                // SHOOTER
                Commands.run(() -> shooter.runShooter(shooterRps), shooter),

                // WHIP
                whip.runWhipCommand(),

                // KICKER + LED LOGIC
                Commands.runEnd(
                    () -> {
                      // kicker run continuously
                      if (shooter.atTarget()) {

                        kicker.setKicker(0.5);

                        // actively firing
                        led.requestState(LEDSubsystem.LEDState.SHOOTING);

                      } else {

                        kicker.setKicker(0.0);

                        // still spinning up
                        led.requestState(LEDSubsystem.LEDState.SHOOTER_READY);
                      }
                    },
                    kicker::stop)))
        .finallyDo(
            interrupted -> {
              shooter.stopShooter();
              kicker.stop();
              IntakeDeploy.deploy();
              whip.stop();

              // clear shooting states
              led.requestState(LEDSubsystem.LEDState.SHOOTING);
              led.requestState(LEDSubsystem.LEDState.SHOOTER_READY);
            });
  }

  public static Command smartShoot(
      ShooterSubsystem shooter,
      KickerSubsystem kicker,
      WhipSubsystem whip,
      IntakeDeploySubsystem intake,
      Supplier<Double> distanceMeters) {

    return Commands.runOnce(intake::shake, intake)
        .andThen(
            Commands.parallel(

                // WHIP ALWAYS RUNS
                whip.runWhipCommand(),

                // FULL CONTROL LOOP
                Commands.run(
                    () -> {
                      double distance = distanceMeters.get();

                      var profile = Constants.getShotProfile(distance);

                      // SHOOTER follows field model
                      shooter.runShooter(profile.shooterRps);

                      // KICKER reacts to shooter velocity vs profile threshold
                      double currentRps = shooter.getVelocityRps();

                      if (currentRps >= profile.kickerRpsThreshold) {
                        kicker.setKicker(0.5);
                      } else {
                        kicker.setKicker(0.0);
                      }
                    },
                    shooter,
                    kicker)))
        .finallyDo(
            interrupted -> {
              shooter.stopShooter();
              kicker.stop();
              intake.deploy();
            });
  }

public static Command shootWithWhipAndShake(ShooterSubsystem shooter, WhipSubsystem whip, KickerSubsystem kicker,
        ClawSubsystem claw, LEDSubsystem led, double shooterRps) {
    // TODO Auto-generated method stub
    throw new UnsupportedOperationException("Unimplemented method 'shootWithWhipAndShake'");
}
}
