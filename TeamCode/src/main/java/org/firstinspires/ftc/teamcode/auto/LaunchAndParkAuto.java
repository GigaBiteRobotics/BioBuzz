package org.firstinspires.ftc.teamcode.auto;

import com.pedropathing.controllers.Controller;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.contants.MDOConstants;
import org.firstinspires.ftc.teamcode.drive.MainDriveOpmode;
import org.firstinspires.ftc.teamcode.hardware.CustomMotorController;
import org.firstinspires.ftc.teamcode.hardware.HubInitializer;

/**
 * Timed auto with no odometry: spins the launcher up to MDOConstants.LauncherRPM, then runs the
 * intake and blocker IN until LAUNCH_SECONDS after start, then drives forward for DRIVE_SECONDS.
 */
@Autonomous(name = "Launch And Park Auto", group = "!simple")
public class LaunchAndParkAuto extends LinearOpMode {

    private static final double LAUNCH_SECONDS = 15.0;
    private static final double DRIVE_SECONDS = 0.25;
    // Intake and blocker wait until the launcher has been within SPINUP_TOLERANCE_RPM of the
    // target for SPINUP_SETTLE_SECONDS, or until SPINUP_TIMEOUT_SECONDS after start
    private static final double SPINUP_TOLERANCE_RPM = 100;
    private static final double SPINUP_SETTLE_SECONDS = 0.25;
    private static final double SPINUP_TIMEOUT_SECONDS = 5.0;
    private static final double DRIVE_POWER = -1.0;

    private CustomMotorController intakeMotor, launcherMotor, blockerMotor;

    @Override
    public void runOpMode() {
        HubInitializer.initBulkCaching(hardwareMap);

        // Names and directions match Constants.drivetrainConfig
        DcMotor[] driveMotors = {
                initDriveMotor("lf", DcMotorSimple.Direction.FORWARD),
                initDriveMotor("lr", DcMotorSimple.Direction.REVERSE),
                initDriveMotor("rf", DcMotorSimple.Direction.FORWARD),
                initDriveMotor("rr", DcMotorSimple.Direction.FORWARD),
        };

        // Same setup as MainDriveOpmode
        intakeMotor = new CustomMotorController(hardwareMap, new String[]{"intake"},
                new boolean[]{true}, false, 28.0, Controller.pid(0, 0, 0));
        launcherMotor = new CustomMotorController(hardwareMap, new String[]{"launcher"},
                new boolean[]{false}, true, 28.0, MainDriveOpmode.launcherController());
        blockerMotor = new CustomMotorController(hardwareMap, new String[]{"blocker"},
                new boolean[]{true}, false, 28.0, Controller.pid(0, 0, 0));

        telemetry.addLine("Initialized");
        telemetry.update();

        waitForStart();

        // LAUNCH_SECONDS counts from start, so the spin-up wait comes out of it
        ElapsedTime timer = new ElapsedTime();

        // Spin-up phase: launcher only, until it has held the target RPM for SPINUP_SETTLE_SECONDS
        launcherMotor.setRPMTolerance(SPINUP_TOLERANCE_RPM);
        launcherMotor.setRPM(MDOConstants.LauncherRPM);
        ElapsedTime atSpeedTimer = new ElapsedTime();
        while (opModeIsActive() && timer.seconds() < LAUNCH_SECONDS) {
            updateMechanisms("Spinning up", LAUNCH_SECONDS - timer.seconds());
            if (!launcherMotor.atTargetRPM()) {
                atSpeedTimer.reset();
            } else if (atSpeedTimer.seconds() >= SPINUP_SETTLE_SECONDS) {
                break;
            }
            // Feed anyway if it never gets there (low battery, etc.) rather than scoring nothing
            if (timer.seconds() >= SPINUP_TIMEOUT_SECONDS) break;
        }

        // Launch phase: launcher at the preset RPM, intake and blocker IN
        intakeMotor.setPower(MDOConstants.IntakeSpeedIN);
        blockerMotor.setPower(1); // IN, same as MainDriveOpmode
        while (opModeIsActive() && timer.seconds() < LAUNCH_SECONDS) {
            updateMechanisms("Launching", LAUNCH_SECONDS - timer.seconds());
        }

        // Drive phase: forward for DRIVE_SECONDS; the launcher PID keeps running so it doesn't coast unregulated
        timer.reset();
        for (DcMotor motor : driveMotors) motor.setPower(DRIVE_POWER);
        while (opModeIsActive() && timer.seconds() < DRIVE_SECONDS) {
            updateMechanisms("Driving", DRIVE_SECONDS - timer.seconds());
        }

        // FLOAT zero power behavior means the wheels coast instead of braking
        for (DcMotor motor : driveMotors) motor.setPower(0);
        intakeMotor.setPower(0);
        launcherMotor.setPower(0);
        blockerMotor.setPower(0);
    }

    private void updateMechanisms(String phase, double secondsLeft) {
        HubInitializer.clearBulkCache();
        launcherMotor.updateRPMPID();

        telemetry.addData("Phase", phase);
        telemetry.addData("Time left", "%.1f s", secondsLeft);
        telemetry.addData("Launcher RPM", "%.0f / %d", launcherMotor.getRPM(), launcherMotor.getTargetRPM());
        telemetry.addData("Launcher Ready", launcherMotor.atTargetRPM());
        telemetry.update();
    }

    private DcMotor initDriveMotor(String name, DcMotorSimple.Direction direction) {
        DcMotor motor = hardwareMap.get(DcMotor.class, name);
        motor.setDirection(direction);
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        return motor;
    }
}
