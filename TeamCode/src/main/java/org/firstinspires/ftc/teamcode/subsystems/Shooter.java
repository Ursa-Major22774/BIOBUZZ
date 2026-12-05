package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import java.util.function.LongSupplier;

public class Shooter {
    // goBILDA Yellow Jacket 6000 RPM / 1:1 motor. These are MOTOR shaft units.
    public static final double MOTOR_TICKS_PER_REVOLUTION = 28.0;
    public static final double NOMINAL_MAX_TICKS_PER_SECOND = 6000.0 * MOTOR_TICKS_PER_REVOLUTION / 60.0;
    public static double TARGET_VELOCITY = 2000; // About 4286 motor RPM; wheel RPM depends on belt ratio.
    public static double IDLE_VELOCITY = 0;
    // REV Hub velocity PIDF units, NOT power-per-tick gains for a Java setPower controller.
    // F estimate = 32767 / nominal maximum ticks/s. Provisional gains; tune on the robot.
    public static double VELOCITY_P = 1.17;
    public static double VELOCITY_I = 0.0;
    public static double VELOCITY_D = 0.0;
    public static double VELOCITY_F = 13.0;
    public static double READY_TOLERANCE_TICKS_PER_SECOND = 50;
    private static final long READY_DWELL_NANOS = 200000000L;
    private final DcMotorEx flywheelMotor;
    private final LongSupplier clock;
    private double targetVelocity;
    private double measuredVelocity;
    private long readySince = -1;

    public Shooter(HardwareMap hardwareMap) {
        this(hardwareMap, System::nanoTime);
    }

    public Shooter(HardwareMap hardwareMap, LongSupplier clock) {
        this.clock = clock;
        // Preserve the exact hardware-map spelling from the saved robot code.
        flywheelMotor = hardwareMap.get(DcMotorEx.class, "flyWheelMotor");
        flywheelMotor.setPower(0);
        flywheelMotor.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.FLOAT);
        flywheelMotor.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);
        flywheelMotor.setVelocityPIDFCoefficients(VELOCITY_P, VELOCITY_I, VELOCITY_D, VELOCITY_F);
        stop(); // Configuring the controller never starts the flywheel during INIT.
    }

    public void idle() {
        commandVelocity(IDLE_VELOCITY);
    }

    public void shoot() {
        commandVelocity(TARGET_VELOCITY);
    }

    public void stop() {
        targetVelocity = 0;
        readySince = -1;
        setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);
        flywheelMotor.setPower(0);
        measuredVelocity = flywheelMotor.getVelocity();
    }

    public double getMotorPower() {
        return flywheelMotor.getPower();
    }

    public double getVelocity() {
        return measuredVelocity;
    }

    public double getTargetVelocity() { return targetVelocity; }
    public double getMotorRpm() { return measuredVelocity * 60.0 / MOTOR_TICKS_PER_REVOLUTION; }
    public boolean isAtSpeed() {
        return targetVelocity > 0 && readySince >= 0 && clock.getAsLong() - readySince >= READY_DWELL_NANOS;
    }

    private void commandVelocity(double requested) {
        if (!Double.isFinite(requested) || requested <= 0 || requested > NOMINAL_MAX_TICKS_PER_SECOND) {
            stop();
            return;
        }
        if (requested != targetVelocity) readySince = -1;
        targetVelocity = requested;
        setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);
        flywheelMotor.setVelocity(targetVelocity);
        measuredVelocity = flywheelMotor.getVelocity();
        if (Double.isFinite(measuredVelocity)
                && Math.abs(targetVelocity - measuredVelocity) <= READY_TOLERANCE_TICKS_PER_SECOND) {
            if (readySince < 0) readySince = clock.getAsLong();
        } else readySince = -1;
    }

    private void setMode(DcMotorEx.RunMode mode) {
        if (flywheelMotor.getMode() != mode) {
            flywheelMotor.setMode(mode);
        }
    }
}
