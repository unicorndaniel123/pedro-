package org.firstinspires.ftc.teamcode.subSystems;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

public class Turretss {

    // Hardware
    private Servo turretServo1;
    private Servo turretServo2;

    // Constants
    private static final double SERVO_CENTER_POS = 0.5; // Turret 0 degrees
    private static final double TOTAL_GEAR_RATIO = (96.0 / 20.0) * (32.0 / 120.0); // 1.28 ratio

    // Change this to 180.0 if you haven't programmed your servos for 300° extended mode
    private static final double SERVO_RANGE_DEGREES = 300.0;

    // Software State
    private double targetDegrees = 0.0;

    /**
     * Initializes the turret hardware.
     */
    public void init(HardwareMap hwMap) {
        turretServo1 = hwMap.get(Servo.class, "turret1");
        turretServo2 = hwMap.get(Servo.class, "turret2");

        // Reverse one servo if physically mirrored relative to the other
        // turretServo2.setDirection(Servo.Direction.REVERSE);

        setTargetAngle(0.0);
    }

    /**
     * Sets the target angle for the turret in degrees.
     */
    public void setTargetAngle(double degrees) {
        this.targetDegrees = degrees;
        double targetPos = degreesToServoPos(degrees);

        turretServo1.setPosition(targetPos);
        turretServo2.setPosition(targetPos);
    }

    public double getTargetAngle() {
        return targetDegrees;
    }

    public double getTargetServoPosition() {
        return degreesToServoPos(targetDegrees);
    }

    /**
     * Converts turret degrees to servo position [0.0 - 1.0].
     */
    public double degreesToServoPos(double turretDegrees) {
        // DIVIDE by total gear ratio so servo turns the correct amount
        double servoDegrees = turretDegrees / TOTAL_GEAR_RATIO;
        double servoPos = SERVO_CENTER_POS + (servoDegrees / SERVO_RANGE_DEGREES);

        return Math.max(0.0, Math.min(1.0, servoPos));
    }

    /**
     * Converts servo position [0.0 - 1.0] back to turret degrees.
     */
    public double servoPosToDegrees(double servoPos) {
        double posDelta = servoPos - SERVO_CENTER_POS;
        double servoDegrees = posDelta * SERVO_RANGE_DEGREES;

        // MULTIPLY back by gear ratio to find actual turret degrees
        return servoDegrees * TOTAL_GEAR_RATIO;
    }

    public void update() {

    }
}