package org.firstinspires.ftc.teamcode.subSystems;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

@Config
public class Turretsss {

    private DcMotorEx turretMotor;

    // --- TUNING & HARDWARE PARAMETERS ---
    // Adjust these PID coefficients via FTC Dashboard
    public static double kP = 0.02;
    public static double kI = 0.0;
    public static double kD = 0.001;

    // Encoder ticks per degree of turret rotation (Ticks Per Rev / 360 * Gear Ratio)
    public static double TICKS_PER_DEGREE = 5.0;

    // Rotation Safety Limits (in degrees)
    public static double MIN_ANGLE_DEG = -135.0;
    public static double MAX_ANGLE_DEG = 135.0;

    // Target and State variables
    private double targetAngleDeg = 0.0;
    private double currentAngleDeg = 0.0;
    private double errorSum = 0.0;
    private double lastError = 0.0;

    public void init(HardwareMap hardwareMap) {
        turretMotor = hardwareMap.get(DcMotorEx.class, "turret");

        // Reset encoders on startup so 0 degrees is straight ahead
        turretMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        turretMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        turretMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        // Un-comment if the motor turns the opposite direction of target angle
        // turretMotor.setDirection(DcMotorSimple.Direction.REVERSE);
    }

    /**
     * Sets the target angle for the turret (in degrees).
     * Clamps the target within defined soft limits to prevent cable wrap/hardware damage.
     */
    public void setTargetAngle(double angleDeg) {
        if (angleDeg > MAX_ANGLE_DEG) {
            this.targetAngleDeg = MAX_ANGLE_DEG;
        } else if (angleDeg < MIN_ANGLE_DEG) {
            this.targetAngleDeg = MIN_ANGLE_DEG;
        } else {
            this.targetAngleDeg = angleDeg;
        }
    }

    /**
     * CRITICAL METHOD: Call this in every iteration of your OpMode loop().
     * Calculates current position, processes the PID loop, and updates motor power.
     */
    public void update() {
        // 1. Calculate current angle from motor ticks
        currentAngleDeg = turretMotor.getCurrentPosition() / TICKS_PER_DEGREE;

        // 2. Compute error
        double error = targetAngleDeg - currentAngleDeg;

        // 3. Calculate Integral & Derivative terms
        errorSum += error;
        double derivative = error - lastError;
        lastError = error;

        // 4. Calculate PID Output Power
        double power = (kP * error) + (kI * errorSum) + (kD * derivative);

        // 5. Clamp motor power between -1.0 and 1.0
        power = Math.max(-1.0, Math.min(1.0, power));

        // 6. Apply power to motor
        turretMotor.setPower(power);
    }

    // --- GETTERS & HELPER METHODS ---
    public double getCurrentAngle() {
        return currentAngleDeg;
    }

    public double getTargetAngle() {
        return targetAngleDeg;
    }

    public double getError() {
        return targetAngleDeg - currentAngleDeg;
    }
}