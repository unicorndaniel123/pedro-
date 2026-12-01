package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.Servo;

@TeleOp(name="Just_shut_up_and_drive", group="Linear Opmode")
public class Just_shut_up_and_drive extends LinearOpMode {

    // --- EASY TO CHANGE SERVO POSITIONS ---
    // Change these numbers between 0.0 and 1.0 to adjust your ramp's physical range
    private final double UP_POSITION = 0.5;
    private final double DOWN_POSITION = 0.07;

    // --- INTAKE & PASSING SPEED ---
    // Change this between 0.0 and 1.0 if full speed is too fast
    private final double SYSTEM_POWER = 1.0;

    @Override
    public void runOpMode() {
        // Define and initialize drive motors matching your uppercase hardware configuration
        DcMotor lf = hardwareMap.get(DcMotor.class, "LF"); // Left Front
        DcMotor lr = hardwareMap.get(DcMotor.class, "LR"); // Left Rear
        DcMotor rf = hardwareMap.get(DcMotor.class, "RF"); // Right Front
        DcMotor rr = hardwareMap.get(DcMotor.class, "RR"); // Right Rear

        // Define and initialize Intake and Passing motors
        DcMotor intake = hardwareMap.get(DcMotor.class, "Intake");
        DcMotor passing = hardwareMap.get(DcMotor.class, "Passing");

        // Define and initialize the Ramp servo (plugged into Servo Hub 3, pin 2 / named "Ramp")
        Servo ramp = hardwareMap.get(Servo.class, "Ramp");

        // Set initial servo position to UP when code initializes
        ramp.setPosition(UP_POSITION);
        boolean targetIsUp = true;
        boolean bButtonWasPressed = false; // Used to prevent rapid toggling while holding B

        // Drive motor directions
        lf.setDirection(DcMotor.Direction.REVERSE);
        lr.setDirection(DcMotor.Direction.REVERSE);
        rf.setDirection(DcMotor.Direction.FORWARD);
        rr.setDirection(DcMotor.Direction.FORWARD);

        // Intake is inverted (REVERSE) to match the Passing direction
        intake.setDirection(DcMotor.Direction.REVERSE);
        passing.setDirection(DcMotor.Direction.FORWARD);

        // Set zero power behavior to BRAKE for better control
        lf.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        lr.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rf.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rr.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        telemetry.addData("Status", "Initialized");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {
            // --- SERVO TOGGLE LOGIC (B Button) ---
            if (gamepad1.b) {
                if (!bButtonWasPressed) {
                    targetIsUp = !targetIsUp; // Flip the state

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

            // --- INTAKE & PASSING LOGIC (RB and LB swapped) ---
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
            double strafe = -gamepad1.left_stick_x; // Reversed side-to-side
            double turn = gamepad1.right_stick_x;

            // Calculate mecanum wheel powers
            double frontLeftPower  = drive + strafe + turn;
            double backLeftPower   = drive - strafe + turn;
            double frontRightPower = drive - strafe - turn;
            double backRightPower  = drive + strafe - turn;

            // Normalize values so no power exceeds 1.0 while maintaining proportions
            double max = Math.max(1.0, Math.max(
                    Math.max(Math.abs(frontLeftPower), Math.abs(backLeftPower)),
                    Math.max(Math.abs(frontRightPower), Math.abs(backRightPower))
            ));

            frontLeftPower  /= max;
            backLeftPower   /= max;
            frontRightPower /= max;
            backRightPower  /= max;

            // Send calculated power to wheels
            lf.setPower(frontLeftPower);
            lr.setPower(backLeftPower);
            rf.setPower(frontRightPower);
            rr.setPower(backRightPower);

            // Send telemetry data to Driver Station
            telemetry.addData("Ramp State", targetIsUp ? "UP" : "DOWN");
            telemetry.addData("Intake/Passing", "Intake (%.2f), Passing (%.2f)",
                    intake.getPower(), passing.getPower());
            telemetry.addData("Motors", "LF (%.2f), LR (%.2f), RF (%.2f), RR (%.2f)",
                    frontLeftPower, backLeftPower, frontRightPower, backRightPower);
            telemetry.update();
        }
    }
}