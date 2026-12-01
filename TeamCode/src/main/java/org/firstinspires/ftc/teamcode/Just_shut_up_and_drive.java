package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.Servo;

@TeleOp(name="Just_shut_up_and_drive", group="Linear Opmode")
public class Just_shut_up_and_drive extends LinearOpMode {

    // --- EASY TO CHANGE SERVO POSITIONS ---
    private final double UP_POSITION = 0.5;
    private final double DOWN_POSITION = 0.07;

    // --- TURRET HOLDING POSITIONS ---
    private final double LTUR_HOLD_POSITION = 0.5;
    private final double RTUR_HOLD_POSITION = 0.5;

    // --- INTAKE & PASSING SPEED ---
    private final double SYSTEM_POWER = 1.0;

    // --- SHOOTER VARIABLES ---
    private double shooterPower = 0.5; // Starting power (50%)
    private final double POWER_STEP = 0.05; // How much power changes per D-Pad press (5%)
    private boolean dpadUpWasPressed = false;
    private boolean dpadDownWasPressed = false;

    @Override
    public void runOpMode() {
        // Define and initialize drive motors
        DcMotor lf = hardwareMap.get(DcMotor.class, "LF"); // Left Front
        DcMotor lr = hardwareMap.get(DcMotor.class, "LR"); // Left Rear
        DcMotor rf = hardwareMap.get(DcMotor.class, "RF"); // Right Front
        DcMotor rr = hardwareMap.get(DcMotor.class, "RR"); // Right Rear

        // Define and initialize Intake and Passing motors
        DcMotor intake = hardwareMap.get(DcMotor.class, "Intake");
        DcMotor passing = hardwareMap.get(DcMotor.class, "Passing");

        // Define and initialize Shooter motors (sl = left, sr = right)
        DcMotor sl = hardwareMap.get(DcMotor.class, "sl");
        DcMotor sr = hardwareMap.get(DcMotor.class, "sr");

        // Define and initialize the Ramp servo and Turret servos
        Servo ramp = hardwareMap.get(Servo.class, "Ramp");
        Servo lTur = hardwareMap.get(Servo.class, "LTur");
        Servo rTur = hardwareMap.get(Servo.class, "RTur");

        // Set initial servo positions
        ramp.setPosition(UP_POSITION);
        lTur.setPosition(LTUR_HOLD_POSITION);
        rTur.setPosition(RTUR_HOLD_POSITION);

        boolean targetIsUp = true;
        boolean bButtonWasPressed = false;

        // Drive motor directions
        lf.setDirection(DcMotor.Direction.REVERSE);
        lr.setDirection(DcMotor.Direction.REVERSE);
        rf.setDirection(DcMotor.Direction.FORWARD);
        rr.setDirection(DcMotor.Direction.FORWARD);

        // Intake and Passing directions
        intake.setDirection(DcMotor.Direction.REVERSE);
        passing.setDirection(DcMotor.Direction.FORWARD);

        // Shooter directions (Both set to FORWARD)
        sl.setDirection(DcMotor.Direction.FORWARD);
        sr.setDirection(DcMotor.Direction.FORWARD);

        // Set zero power behavior to BRAKE for drive motors
        lf.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        lr.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rf.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rr.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        // Set shooter behavior to FLOAT
        sl.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        sr.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        telemetry.addData("Status", "Initialized");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {
            // Keep turrets locked at their holding position every loop
            lTur.setPosition(LTUR_HOLD_POSITION);
            rTur.setPosition(RTUR_HOLD_POSITION);

            // --- SERVO TOGGLE LOGIC (B Button) ---
            if (gamepad1.b) {
                if (!bButtonWasPressed) {
                    targetIsUp = !targetIsUp;

                    if (targetIsUp) {
                        ramp.setPosition(UP_POSITION);
                    } else {
                        ramp.setPosition(DOWN_POSITION);
                    }
                }
                bButtonWasPressed = true;
            } else {
                bButtonWasPressed = false;
            }

            // --- SHOOTER POWER ADJUSTMENT (D-Pad Up / Down) ---
            if (gamepad1.dpad_up) {
                if (!dpadUpWasPressed) {
                    shooterPower += POWER_STEP;
                    if (shooterPower > 1.0) shooterPower = 1.0; // Cap at 100%
                }
                dpadUpWasPressed = true;
            } else {
                dpadUpWasPressed = false;
            }

            if (gamepad1.dpad_down) {
                if (!dpadDownWasPressed) {
                    shooterPower -= POWER_STEP;
                    if (shooterPower < 0.0) shooterPower = 0.0; // Floor at 0%
                }
                dpadDownWasPressed = true;
            } else {
                dpadDownWasPressed = false;
            }

            // --- SHOOTER CONTROL (X Button to Fire/Spin Up) ---
            if (gamepad1.x) {
                sl.setPower(shooterPower);
                sr.setPower(shooterPower);
            } else {
                sl.setPower(0.0);
                sr.setPower(0.0);
            }

            // --- INTAKE & PASSING LOGIC (RB and LB) ---
            if (gamepad1.right_bumper) {
                intake.setPower(SYSTEM_POWER);
                passing.setPower(SYSTEM_POWER);
            } else if (gamepad1.left_bumper) {
                intake.setPower(-SYSTEM_POWER);
                passing.setPower(-SYSTEM_POWER);
            } else {
                intake.setPower(0.0);
                passing.setPower(0.0);
            }

            // --- DRIVE CODE ---
            double drive = -gamepad1.left_stick_y;
            double strafe = -gamepad1.left_stick_x;
            double turn = gamepad1.right_stick_x;

            double frontLeftPower  = drive + strafe + turn;
            double backLeftPower   = drive - strafe + turn;
            double frontRightPower = drive - strafe - turn;
            double backRightPower  = drive + strafe - turn;

            double max = Math.max(1.0, Math.max(
                    Math.max(Math.abs(frontLeftPower), Math.abs(backLeftPower)),
                    Math.max(Math.abs(frontRightPower), Math.abs(backRightPower))
            ));

            frontLeftPower  /= max;
            backLeftPower   /= max;
            frontRightPower /= max;
            backRightPower  /= max;

            lf.setPower(frontLeftPower);
            lr.setPower(backLeftPower);
            rf.setPower(frontRightPower);
            rr.setPower(backRightPower);

            // --- TELEMETRY ---
            telemetry.addData("Ramp State", targetIsUp ? "UP" : "DOWN");
            telemetry.addData("Shooter Power Setting", "%.0f%% (%.2f)", shooterPower * 100, shooterPower);
            telemetry.addData("Shooter Status", gamepad1.x ? "FIRING" : "OFF");
            telemetry.addData("Intake/Passing", "Intake (%.2f), Passing (%.2f)",
                    intake.getPower(), passing.getPower());
            telemetry.addData("Motors", "LF (%.2f), LR (%.2f), RF (%.2f), RR (%.2f)",
                    frontLeftPower, backLeftPower, frontRightPower, backRightPower);
            telemetry.update();
        }
    }
}