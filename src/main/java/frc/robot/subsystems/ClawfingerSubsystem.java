package frc.robot.subsystems;

import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;

public class ClawfingerSubsystem extends SubsystemBase {

  // Motor
  private final SparkMax ClawFinger = new SparkMax(59, MotorType.kBrushless);

 // @SuppressWarnings("deprecation")
  //public ClawfingerSubsystem(ShooterSubsystem shooterSubsystem) {
    //ClawFinger.setInverted(true);
 // }

  /** Direct control (used by shooter command) */
  public void set(double speed) {
    ClawFinger.set(speed);
  }

  /** Stop whip */
  public void stop() {
    ClawFinger.set(0.0);
  }

  /**
   * Command: run whip continuously at a fixed speed while scheduled (used inside shooter parallel
   * command)
   */
  public Command runWhipCommand() {
    return Commands.run(() -> ClawFinger.set(Constants.WHIP_SLOW_SPEED), this);
  }

  /** Command: stop whip */
  public Command stopCommand() {
    return Commands.runOnce(this::stop, this);
  }

  @Override
  public void periodic() {}
}
