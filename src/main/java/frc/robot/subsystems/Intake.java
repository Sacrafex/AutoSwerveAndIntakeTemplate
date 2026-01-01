package frc.robot.subsystems;

import com.ctre.phoenix6.hardware.TalonFX;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.UnpaidIntern;

public class Intake extends SubsystemBase {
    // Motor ID (Find in Phoenix Tuner)
    private final TalonFX motor = new TalonFX(18);

    // Deadband threshold handled in command
    private static final double DEADBAND = 0;

    public Intake() {
        // zero encoder (not needed for simple intake, but included)
        UnpaidIntern.zeroEncoder(motor);
    }

    // Sets motor speed with deadband
    public void set(double speed) {
        UnpaidIntern.setPercentWithDeadband(motor, speed, DEADBAND);
    }

    // Stops the motor immediately
    public void stop() {
        UnpaidIntern.stop(motor);
    }

    // Kill motor
    public void kill() {
        UnpaidIntern.killMotor(motor);
    }

    // Getter for the motor (needed for TeleopIntake)
    public TalonFX getMotor() {
        return motor;
    }
}