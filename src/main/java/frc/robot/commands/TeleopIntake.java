package frc.robot.commands;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.Intake;
import frc.robot.UnpaidIntern;
import com.ctre.phoenix6.hardware.TalonFX;
import java.util.function.DoubleSupplier;

public class TeleopIntake extends Command {
    private final Intake intake;
    private final TalonFX motor;
    private final DoubleSupplier speedSupplier;
    private static final double DEADBAND = 0.05;

    // Constructor accepts a DoubleSupplier (e.g. joystick axis)
    public TeleopIntake(Intake intake, DoubleSupplier speedSupplier) {
        this.intake = intake;
        this.motor = intake.getMotor();
        this.speedSupplier = speedSupplier;
        addRequirements(intake);
        System.out.println("[INFO] TeleopIntake initialized");
    }

    @Override
    public void execute() {
        double speed = speedSupplier.getAsDouble(); // Gets current Value
        UnpaidIntern.setPercentWithDeadband(motor, speed, DEADBAND);
    }

    @Override
    public void end(boolean interrupted) {
        UnpaidIntern.stop(motor);
    }

    @Override
    public boolean isFinished() {
        return false; // runs until canceled
    }
}