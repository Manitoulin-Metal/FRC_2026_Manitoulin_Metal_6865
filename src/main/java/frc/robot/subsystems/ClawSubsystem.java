package frc.robot.subsystems;

import com.revrobotics.RelativeEncoder;
import com.revrobotics.spark.SparkBase.PersistMode;
import com.revrobotics.spark.SparkBase.ResetMode;
import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.spark.SparkFlex;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkFlexConfig;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import org.littletonrobotics.junction.Logger;

public class ClawSubsystem extends SubsystemBase {
  // Initialize the motor (Flex/MAX are setup the same way)
  private final SparkFlex motor3 = new SparkFlex(58, MotorType.kBrushless);
  private final RelativeEncoder clawEncoder = motor3.getEncoder();

  // Initialize the closed loop controller
  private final SparkClosedLoopController controller3 = motor3.getClosedLoopController();

  /** Creates a new Subsystem. */
  @SuppressWarnings("removal")
  public ClawSubsystem() {

    SparkFlexConfig config3 = new SparkFlexConfig();
    config3.inverted(true).idleMode(IdleMode.kBrake);
    motor3.configure(config3, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
  }

  public double getClawEncoderPosition() {
    return clawEncoder.getPosition();
  }

  /**
   * Sets motor controllers to run-to-pos based off distance
   *
   * @return a command
   */
  public Command ClawCommand(double speed) {
    // Inline construction of command goes here.
    // Subsystem::RunOnce implicitly requires `this` subsystem.
    return run(
        () -> {
          runClaw(speed);
        });
  }

  public void runClaw(double speed) {
    motor3.set(speed);
  }

  public void stopClaw() {
    motor3.set(0.0);
  }

  /**
   * An example method querying a boolean state of the subsystem (for example, a digital sensor).
   *
   * @return value of some boolean subsystem state, such as a digital sensor.
   */
  public boolean ClawCondition() {
    // Query some boolean state, such as a digital sensor.
    return false;
  }

  @Override
  public void periodic() {
    Logger.recordOutput("Claw/EncoderPosition", clawEncoder.getPosition());
    // This method will be called once per scheduler run
  }

  @Override
  public void simulationPeriodic() {
    // This method will be called once per scheduler run during simulation
  }
}
