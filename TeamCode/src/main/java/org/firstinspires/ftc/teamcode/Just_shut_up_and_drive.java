package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;

@TeleOp(name="Just_shut_up_and_drive", group="Linear Opmode")
public class Just_shut_up_and_drive extends LinearOpMode {

    @Override
    public void runOpMode() {
        // Define and initialize motors matching your uppercase hardware configuration
        DcMotor lf = hardwareMap.get(DcMotor.class, "LF"); // Left Front
        DcMotor lr = hardwareMap.get(DcMotor.class, "LR"); // Left Rear
        DcMotor rf = hardwareMap.get(DcMotor.class, "RF"); // Right Front
        DcMotor rr = hardwareMap.get(DcMotor.class, "RR"); // Right Rear

        // Depending on your robot build, you may need to reverse the left or right motors
        // so forward power moves the robot forward.
        lf.setDirection(DcMotor.Direction.REVERSE);
        lr.setDirection(DcMotor.Direction.REVERSE);
        rf.setDirection(DcMotor.Direction.FORWARD);
        rr.setDirection(DcMotor.Direction.FORWARD);

        // Set zero power behavior to BRAKE for better control
        lf.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        lr.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rf.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rr.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        telemetry.addData("Status", "Initialized");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {
            // Read joystick values
            // Note: Negate Y because up on the joystick is negative (-1)
            double drive = -gamepad1.left_stick_y;
            double strafe = gamepad1.left_stick_x;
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
            telemetry.addData("Motors", "LF (%.2f), LR (%.2f), RF (%.2f), RB (%.2f)",
                    frontLeftPower, backLeftPower, frontRightPower, backRightPower);
            telemetry.update();
        }
    }
}