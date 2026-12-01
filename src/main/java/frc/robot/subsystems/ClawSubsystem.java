package frc.robot.subsystems;

import com.revrobotics.spark.SparkFlex;
// import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;

public class ClawSubsystem extends SubsystemBase {

  // Motor
  private final SparkFlex Claw = new SparkFlex(58, MotorType.kBrushless);

  // @SuppressWarnings("deprecation")
  // public WhipSubsystem(ShooterSubsystem shooterSubsystem) {
  // whip.setInverted(true);
  // }

  /** Direct control (used by shooter command) */
  public void set(double speed) {
    Claw.set(speed);
  }

  /** Stop whip */
  public void stop() {
    Claw.set(0.0);
  }

  /**
   * Command: run whip continuously at a fixed speed while scheduled (used inside shooter parallel
   * command)
   */
  public Command runWhipCommand() {
    return Commands.run(() -> Claw.set(Constants.WHIP_SLOW_SPEED), this);
  }

  /** Command: stop whip */
  public Command stopCommand() {
    return Commands.runOnce(this::stop, this);
  }

  @Override
  public void periodic() {}
}
