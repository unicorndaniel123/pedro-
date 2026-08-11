package org.firstinspires.ftc.teamcode.TestCode;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.subSystems.Turretss;

@Config
@Configurable // 1. Tells FTC Dashboard to pull static variables onto the dashboard panel
@TeleOp(name = "Turret Test OpMode", group = "Test")
public class TurretTest extends LinearOpMode {

    private final Turretss turret = new Turretss();

    // 2. MUST BE 'public static' to show up on the FTC Dashboard variable list!
    public static double targetDegrees = 0.0;

    @Override
    public void runOpMode() {
        // Sends telemetry to BOTH the Driver Station AND FTC Dashboard panel
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        // Initialize subsystem hardware
        turret.init(hardwareMap);

        telemetry.addData("Status", "Initialized. Edit 'targetDegrees' on Dashboard!");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {

            // --- UPDATE SUBSYSTEM ---
            // As you edit 'targetDegrees' on dashboard, this continuously updates the servos
            turret.setTargetAngle(targetDegrees);

            // --- TELEMETRY ---
            telemetry.addData("Target Angle (Deg)", "%.2f°", turret.getTargetAngle());
            telemetry.addData("Calculated Servo Pos", "%.4f", turret.getTargetServoPosition());
            telemetry.update();
        }
    }
}