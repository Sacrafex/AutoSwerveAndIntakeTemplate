// Helper Script created by Killian Zabinsky (@Sacrafex) for Team 2839
// Please read INFORMATION.md for usage instructions and information.
// Uses REVLib 2025.0.3, CTRE Phoenix v6 25.4.0, CTRE Phoenix v5 5.35.1, WPILib-New-Commands 1.0.0

package frc.robot;

import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.controls.PositionVoltage;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.controls.DutyCycleOut;

import com.revrobotics.RelativeEncoder;
import com.revrobotics.spark.SparkMax;
// import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.spark.SparkBase.ControlType;

public final class UnpaidIntern {

    private UnpaidIntern() {}

    private static final int MAX_MOTORS = 32;
    private static final double[] talonFXZeroOffset = new double[MAX_MOTORS];
    private static final double[] sparkZeroOffset = new double[MAX_MOTORS];
    private static final double[] minLimits = new double[MAX_MOTORS];
    private static final double[] maxLimits = new double[MAX_MOTORS];
    private static final boolean[] hasLimits = new boolean[MAX_MOTORS];
    private static final boolean[] motorKilled = new boolean[MAX_MOTORS];

    private static int id(TalonFX motor) {
        return motor.getDeviceID();
    }
    private static int id(SparkMax motor) {
        return motor.getDeviceId();
    }

    /* ================= DEADBAND ================= */
    public static double deadband(double value, double band) {
        // Examples:
        // double out = UnpaidIntern.deadband(0.1, 0.05); // 0.1, input above band
        // double out = UnpaidIntern.deadband(0.03, 0.05); // 0.0, input inside deadband
        // double out = UnpaidIntern.deadband(-0.04, 0.05); // 0.0, negative inside band
        // double out = UnpaidIntern.deadband(-0.1, 0.05); // -0.1, negative outside band
        return Math.abs(value) < band ? 0.0 : value;
    }

    public static void setPercentWithDeadband(TalonFX motor, double input, double band) {
        // Examples:
        // UnpaidIntern.setPercentWithDeadband(talon1, 0.5, 0.05); // 50% output
        // UnpaidIntern.setPercentWithDeadband(talon2, -0.2, 0.05); // -20% output
        // UnpaidIntern.setPercentWithDeadband(talon3, 0.03, 0.05); // 0% output, inside band
        // UnpaidIntern.setPercentWithDeadband(talon4, -0.07, 0.05); // -7% output
        if (motorKilled[id(motor)]) return;
        motor.setControl(new DutyCycleOut(deadband(input, band)));
    }

    public static void setPercentWithDeadband(SparkMax motor, double input, double band) {
        // Examples:
        // UnpaidIntern.setPercentWithDeadband(spark1, 0.5, 0.05); // 6V output
        // UnpaidIntern.setPercentWithDeadband(spark2, -0.2, 0.05); // -2.4V output
        // UnpaidIntern.setPercentWithDeadband(spark3, 0.03, 0.05); // 0V, inside band
        // UnpaidIntern.setPercentWithDeadband(spark4, -0.07, 0.05); // -0.84V output
        if (motorKilled[id(motor)]) return;
        motor.setVoltage(deadband(input, band) * 12.0);
    }

    /* ================= ZEROING ================= */
    public static void zeroEncoder(TalonFX motor) {
        // Examples:
        // UnpaidIntern.zeroEncoder(talon1); // store current position as zero
        // UnpaidIntern.zeroEncoder(talon2);
        // UnpaidIntern.zeroEncoder(talon3);
        // UnpaidIntern.zeroEncoder(talon4);
        talonFXZeroOffset[id(motor)] = motor.getPosition().getValueAsDouble();
    }
    
    public static double getZeroedPosition(TalonFX motor) {
        // Examples:
        // double pos = UnpaidIntern.getZeroedPosition(talon1); // relative to zero
        // double pos = UnpaidIntern.getZeroedPosition(talon2);
        // double pos = UnpaidIntern.getZeroedPosition(talon3);
        // double pos = UnpaidIntern.getZeroedPosition(talon4);
        return motor.getPosition().getValueAsDouble() - talonFXZeroOffset[id(motor)];
    }
    
    public static double getActualPosition(TalonFX motor) {
        // Examples:
        // double pos = UnpaidIntern.getActualPosition(talon1); // raw encoder
        // double pos = UnpaidIntern.getActualPosition(talon2);
        // double pos = UnpaidIntern.getActualPosition(talon3);
        // double pos = UnpaidIntern.getActualPosition(talon4);
        return motor.getPosition().getValueAsDouble();
    }

    public static void zeroEncoder(SparkMax motor) {
        // Examples:
        // UnpaidIntern.zeroEncoder(spark1); // store current position as zero
        // UnpaidIntern.zeroEncoder(spark2);
        // UnpaidIntern.zeroEncoder(spark3);
        // UnpaidIntern.zeroEncoder(spark4);
        RelativeEncoder enc = motor.getEncoder();
        sparkZeroOffset[id(motor)] = enc.getPosition();
    }
    
    public static double getZeroedPosition(SparkMax motor) {
        // Examples:
        // double pos = UnpaidIntern.getZeroedPosition(spark1); // relative to zero
        // double pos = UnpaidIntern.getZeroedPosition(spark2);
        // double pos = UnpaidIntern.getZeroedPosition(spark3);
        // double pos = UnpaidIntern.getZeroedPosition(spark4);
        RelativeEncoder enc = motor.getEncoder();
        return enc.getPosition() - sparkZeroOffset[id(motor)];
    }
    
    public static double getActualPosition(SparkMax motor) {
        // Examples:
        // double pos = UnpaidIntern.getActualPosition(spark1); // raw encoder
        // double pos = UnpaidIntern.getActualPosition(spark2);
        // double pos = UnpaidIntern.getActualPosition(spark3);
        // double pos = UnpaidIntern.getActualPosition(spark4);
        return motor.getEncoder().getPosition();
    }

    /* ================= LIMITS ================= */
    public static void setLimits(TalonFX motor, double min, double max) {
        // Examples:
        // UnpaidIntern.setLimits(talon1, 0, 100); // clamp between 0-100
        // UnpaidIntern.setLimits(talon2, -50, 50); // clamp -50 to 50
        // UnpaidIntern.setLimits(talon3, 0, 360); // clamp 0 to 360
        // UnpaidIntern.setLimits(talon4, -180, 180); // clamp -180 to 180
        int i = id(motor);
        minLimits[i] = min;
        maxLimits[i] = max;
        hasLimits[i] = true;
    }
    
    public static void setLimits(SparkMax motor, double min, double max) {
        // Examples:
        // UnpaidIntern.setLimits(spark1, 0, 100); // clamp between 0-100
        // UnpaidIntern.setLimits(spark2, -50, 50);
        // UnpaidIntern.setLimits(spark3, 0, 360);
        // UnpaidIntern.setLimits(spark4, -180, 180);
        int i = id(motor);
        minLimits[i] = min;
        maxLimits[i] = max;
        hasLimits[i] = true;
    }

    public static void clearLimits(TalonFX motor) {
        // Examples:
        // UnpaidIntern.clearLimits(talon1); // removes limits
        // UnpaidIntern.clearLimits(talon2);
        // UnpaidIntern.clearLimits(talon3);
        // UnpaidIntern.clearLimits(talon4);
        hasLimits[id(motor)] = false;
    }
    
    public static void clearLimits(SparkMax motor) {
        // Examples:
        // UnpaidIntern.clearLimits(spark1);
        // UnpaidIntern.clearLimits(spark2);
        // UnpaidIntern.clearLimits(spark3);
        // UnpaidIntern.clearLimits(spark4);
        hasLimits[id(motor)] = false;
    }

    private static double clamp(TalonFX motor, double val) {
        int i = id(motor);
        return (!hasLimits[i]) ? val : Math.max(minLimits[i], Math.min(maxLimits[i], val));
    }
    
    private static double clamp(SparkMax motor, double val) {
        int i = id(motor);
        return (!hasLimits[i]) ? val : Math.max(minLimits[i], Math.min(maxLimits[i], val));
    }

    /* ================= POSITION CONTROL ================= */
    public static void toPosition(TalonFX motor, double position) {
        // Examples:
        // UnpaidIntern.toPosition(talon1, 100); // move to position 100
        // UnpaidIntern.toPosition(talon2, 0);   // move to zero
        // UnpaidIntern.toPosition(talon3, -50); // move to -50
        // UnpaidIntern.toPosition(talon4, 360); // move to 360
        if (motorKilled[id(motor)]) return;
        double target = clamp(motor, position);
        motor.setControl(new PositionVoltage(target));
    }

    public static boolean atPosition(TalonFX motor, double target, double tol) {
        // Examples:
        // boolean a = UnpaidIntern.atPosition(talon1, 100, 0.5); // true if within 0.5 of 100
        // boolean a = UnpaidIntern.atPosition(talon2, 0, 1.0);   // true if within 1 of 0
        // boolean a = UnpaidIntern.atPosition(talon3, -50, 0.2); // true if within 0.2 of -50
        // boolean a = UnpaidIntern.atPosition(talon4, 360, 0.1);// true if within 0.1 of 360
        return Math.abs(getZeroedPosition(motor) - target) <= tol;
    }

    public static void toPosition(SparkMax motor, double position) {
        // Examples:
        // UnpaidIntern.toPosition(spark1, 100); // move to position 100
        // UnpaidIntern.toPosition(spark2, 0);   // move to zero
        // UnpaidIntern.toPosition(spark3, -50); // move to -50
        // UnpaidIntern.toPosition(spark4, 360); // move to 360
        if (motorKilled[id(motor)]) return;
        SparkClosedLoopController ctrl = motor.getClosedLoopController();
        ctrl.setReference(clamp(motor, position), ControlType.kPosition);
    }

    public static boolean atPosition(SparkMax motor, double target, double tol) {
        // Examples:
        // boolean a = UnpaidIntern.atPosition(spark1, 100, 0.5); // true if within 0.5 of 100
        // boolean a = UnpaidIntern.atPosition(spark2, 0, 1.0);
        // boolean a = UnpaidIntern.atPosition(spark3, -50, 0.2);
        // boolean a = UnpaidIntern.atPosition(spark4, 360, 0.1);
        return Math.abs(getZeroedPosition(motor) - target) <= tol;
    }

    /* ================= VELOCITY ================= */
    public static void toVelocity(TalonFX motor, double velocity) {
        // Examples:
        // UnpaidIntern.toVelocity(talon1, 5.0);  // move at 5 units/sec
        // UnpaidIntern.toVelocity(talon2, -3.0); // move at -3 units/sec
        // UnpaidIntern.toVelocity(talon3, 0.0);  // stop
        // UnpaidIntern.toVelocity(talon4, 10.0); // move at 10 units/sec
        if (motorKilled[id(motor)]) return;
        motor.setControl(new VelocityVoltage(velocity));
    }

    public static void toVelocity(SparkMax motor, double velocity) {
        // Examples:
        // UnpaidIntern.toVelocity(spark1, 5.0);  // move at 5 units/sec
        // UnpaidIntern.toVelocity(spark2, -3.0);
        // UnpaidIntern.toVelocity(spark3, 0.0);  // stop
        // UnpaidIntern.toVelocity(spark4, 10.0);
        if (motorKilled[id(motor)]) return;
        SparkClosedLoopController ctrl = motor.getClosedLoopController();
        ctrl.setReference(clamp(motor, velocity), ControlType.kVelocity);
    }

    /* ================= KILL SWITCH ================= */
    public static void killMotor(TalonFX motor) {
        // Examples:
        // UnpaidIntern.killMotor(talon1); // immediately stop
        // UnpaidIntern.killMotor(talon2);
        // UnpaidIntern.killMotor(talon3);
        // UnpaidIntern.killMotor(talon4);
        motorKilled[id(motor)] = true;
        motor.stopMotor();
    }
    
    public static void killMotor(SparkMax motor) {
        // Examples:
        // UnpaidIntern.killMotor(spark1);
        // UnpaidIntern.killMotor(spark2);
        // UnpaidIntern.killMotor(spark3);
        // UnpaidIntern.killMotor(spark4);
        motorKilled[id(motor)] = true;
        motor.stopMotor();
    }

    public static void reviveMotor(TalonFX motor) {
        // Examples:
        // UnpaidIntern.reviveMotor(talon1); // allow motor to run again
        // UnpaidIntern.reviveMotor(talon2);
        // UnpaidIntern.reviveMotor(talon3);
        // UnpaidIntern.reviveMotor(talon4);
        motorKilled[id(motor)] = false;
    }
    
    public static void reviveMotor(SparkMax motor) {
        // Examples:
        // UnpaidIntern.reviveMotor(spark1);
        // UnpaidIntern.reviveMotor(spark2);
        // UnpaidIntern.reviveMotor(spark3);
        // UnpaidIntern.reviveMotor(spark4);
        motorKilled[id(motor)] = false;
    }

    public static boolean isMotorKilled(TalonFX motor) {
        // Examples:
        // boolean killed = UnpaidIntern.isMotorKilled(talon1); // true if motor killed
        // boolean killed = UnpaidIntern.isMotorKilled(talon2);
        // boolean killed = UnpaidIntern.isMotorKilled(talon3);
        // boolean killed = UnpaidIntern.isMotorKilled(talon4);
        return motorKilled[id(motor)];
    }
    
    public static boolean isMotorKilled(SparkMax motor) {
        // Examples:
        // boolean killed = UnpaidIntern.isMotorKilled(spark1);
        // boolean killed = UnpaidIntern.isMotorKilled(spark2);
        // boolean killed = UnpaidIntern.isMotorKilled(spark3);
        // boolean killed = UnpaidIntern.isMotorKilled(spark4);
        return motorKilled[id(motor)];
    }

    /* ================= STOP ================= */
    public static void stop(TalonFX motor) {
        // Examples:
        // UnpaidIntern.stop(talon1); // stop motor immediately
        // UnpaidIntern.stop(talon2);
        // UnpaidIntern.stop(talon3);
        // UnpaidIntern.stop(talon4);
        motor.stopMotor();
    }
    
    public static void stop(SparkMax motor) {
        // Examples:
        // UnpaidIntern.stop(spark1); // stop motor immediately
        // UnpaidIntern.stop(spark2);
        // UnpaidIntern.stop(spark3);
        // UnpaidIntern.stop(spark4);
        motor.stopMotor();
    }
}