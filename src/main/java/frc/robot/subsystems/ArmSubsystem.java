package frc.robot.subsystems;

import com.revrobotics.RelativeEncoder;
import com.revrobotics.spark.ClosedLoopSlot;
import com.revrobotics.spark.SparkBase.ControlType;
import com.revrobotics.spark.SparkBase.PersistMode;
import com.revrobotics.spark.SparkBase.ResetMode;
import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkMaxConfig;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import org.littletonrobotics.junction.Logger;

public class ArmSubsystem extends SubsystemBase {
  // Initialize the motor (Flex/MAX are setup the same way)
  private final SparkMax motor2 = new SparkMax(59, MotorType.kBrushless);
  private final RelativeEncoder armEncoder = motor2.getEncoder();

  // Initialize the closed loop controller
  private final SparkClosedLoopController controller2 = motor2.getClosedLoopController();

  /** Creates a new Subsystem. */
  @SuppressWarnings("removal")
  public ArmSubsystem() {

    SparkMaxConfig config2 = new SparkMaxConfig();
    config2
        .closedLoop
        // Set PID gains for position control in slot 0.
        // We don't have to pass a slot number since the default is slot 0.
        .p(0.05)
        .i(0)
        .d(0)
        .outputRange(-0.1, 0.1);
    config2.inverted(true).idleMode(IdleMode.kBrake);

    // Apply configs -reset old parameters, and persist through power-cycles.
    motor2.configure(config2, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
  }

  /**
   * Sets motor controllers to run-to-pos based off distance
   *
   * @return a command
   */
  public Command ArmCommand(double position) {
    // Inline construction of command goes here.
    // Subsystem::RunOnce implicitly requires `this` subsystem.
    return run(
        () -> {
          toPos(position);
        });
  }

  @SuppressWarnings("removal")
  public void toPos(double rotations) {
    controller2.setReference(rotations, ControlType.kPosition, ClosedLoopSlot.kSlot0, 0.1);
  }

  public void armPickup() {
    toPos(1);
  }

  public void runArm(double speed) {
    motor2.set(speed);
  }

  public void stopArm() {
    motor2.set(0.0);
  }

  public double getArmEncoderPosition() {
    return armEncoder.getPosition();
  }

  /**
   * An example method querying a boolean state of the subsystem (for example, a digital sensor).
   *
   * @return value of some boolean subsystem state, such as a digital sensor.
   */
  public boolean armCondition() {
    // Query some boolean state, such as a digital sensor.
    return false;
  }

  @Override
  public void periodic() {
    Logger.recordOutput("Arm/EncoderPosition", armEncoder.getPosition());
    // This method will be called once per scheduler run
  }

  @Override
  public void simulationPeriodic() {
    // This method will be called once per scheduler run during simulation
  }
}
