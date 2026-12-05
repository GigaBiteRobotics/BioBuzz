package org.firstinspires.ftc.teamcode.drive;

import com.acmerobotics.dashboard.FtcDashboard;
import com.pedropathing.controllers.Controller;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.MainDriveThreads.DriveThread;
import org.firstinspires.ftc.teamcode.contants.MDOConstants;
import org.firstinspires.ftc.teamcode.hardware.CustomMotorController;
import org.firstinspires.ftc.teamcode.hardware.CustomServoController;
import org.firstinspires.ftc.teamcode.hardware.HubInitializer;
import org.firstinspires.ftc.teamcode.input.GamepadEventHandler;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.telemetry.CustomTelemetry;



@TeleOp(name = "Drive", group = "!advanced")
public class MainDriveOpmode extends OpMode {

    // gp1handler reads gamepad1 (driver), gp2handler reads gamepad2 (operator)
    private GamepadEventHandler gp1handler, gp2handler;
    private CustomTelemetry telemetryC;
    private Follower follower;
    // Runs follower.manual()/update() off the OpMode thread; don't touch the follower directly while it's running
    private DriveThread driveThread;

    enum IntakeStateList {
        IN,
        OUT,
        STOP
    }
    IntakeStateList intakeState = IntakeStateList.STOP;
    enum IntakeBlockerStateList {
        IN,
        OUT,
        STOP
    }
    enum PollenPickerStateList {
        UP,
        DOWN,
        BLOCK
    }
    PollenPickerStateList pollenPickerState = PollenPickerStateList.UP;
    IntakeBlockerStateList intakeBlockerState = IntakeBlockerStateList.STOP;
    CustomMotorController intakeMotor, launcherMotor, blockerMotor;
    // goBILDA RGB indicator light: driven like a servo, position picks the color (0 = off)
    Servo ledIndicator0;
    CustomServoController pollenPickerServo;
    boolean launcherState = false;


    @Override
    public void init() {
        telemetryC = new CustomTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        HubInitializer.initBulkCaching(hardwareMap);

        follower = Constants.create(hardwareMap);
        driveThread = new DriveThread(follower);

        gp1handler = new GamepadEventHandler();
        gp2handler = new GamepadEventHandler();

        // ===== Gamepad 2 (operator) =====
        // Bumpers toggle the intake; pressing the other bumper switches direction
        gp2handler.onPress("intakeIn", gp -> gp.right_bumper, () -> intakeState =
                intakeState == IntakeStateList.IN ? IntakeStateList.STOP : IntakeStateList.IN);
        gp2handler.onPress("intakeOut", gp -> gp.left_bumper, () -> intakeState =
                intakeState == IntakeStateList.OUT ? IntakeStateList.STOP : IntakeStateList.OUT);
        // Blocker: the first B press (from STOP) latches OUT. After that, holding B runs IN and
        // releasing it goes back to OUT. dpad_right stops it, so the next B press latches OUT again.
        gp2handler.onPress("blockerPress", gp -> gp.b, () -> intakeBlockerState =
                intakeBlockerState == IntakeBlockerStateList.STOP ? IntakeBlockerStateList.OUT : IntakeBlockerStateList.IN);
        gp2handler.onRelease("blockerRelease", gp -> gp.b, () -> {
            if (intakeBlockerState == IntakeBlockerStateList.IN) intakeBlockerState = IntakeBlockerStateList.OUT;
        });
        gp2handler.onPress("launcherToggle", gp -> gp.y, () -> launcherState = !launcherState);
        gp2handler.onPress("blockerStop", gp -> gp.dpad_right, () -> intakeBlockerState = IntakeBlockerStateList.STOP);
        gp2handler.onPress("pollenPickerUp", gp -> gp.dpad_up, () -> pollenPickerState = PollenPickerStateList.UP);
        gp2handler.onPress("pollenPickerDown", gp -> gp.dpad_down, () -> pollenPickerState = PollenPickerStateList.DOWN);
        gp2handler.onPress("pollenPickerBlock", gp -> gp.dpad_left, () -> pollenPickerState = PollenPickerStateList.BLOCK);

        intakeMotor = new CustomMotorController(
                hardwareMap,
                new String[]{"intake"},
                new boolean[]{true},
                false,
                28.0,
                Controller.pid(0,0,0)
        );
        launcherMotor = new CustomMotorController(
                hardwareMap,
                new String[]{"launcher"},
                new boolean[]{false},
                true,
                28.0,
                launcherController()
        );
        // Open-loop power only: no encoder, so the PID gains are unused
        blockerMotor = new CustomMotorController(
                hardwareMap,
                new String[]{"blocker"},
                new boolean[]{false},
                false,
                28.0,
                Controller.pid(0,0,0)
        );
        // tryGet so a missing/misnamed light doesn't stop the whole OpMode from initializing
        ledIndicator0 = hardwareMap.tryGet(Servo.class, "ledIndicator0");
        if (ledIndicator0 == null) {
            telemetryC.addLine("WARNING: no servo named \"ledIndicator0\" in the robot config");
        }
        pollenPickerServo = new CustomServoController(
                hardwareMap,
                new String[]{"pollenPicker"},
                new boolean[]{false},
                false,
                 new double[]{0.0,0.0,0.0,0.0},
                "none"

        );

        telemetryC.addLine("Initialized");
        telemetryC.update();
    }

    @Override
    public void start() {
        follower.setPose(Pose.zero());
        driveThread.start();
    }

    @Override
    public void loop() {
        HubInitializer.clearBulkCache();

        gp1handler.update(gamepad1);
        gp2handler.update(gamepad2);

        driveThread.checkHealth();
        // Robot-centric: Pedro uses +strafe = left and +turn = counter-clockwise, so the stick X axes are negated
        driveThread.setDriveInput(-gamepad1.left_stick_y, -gamepad1.left_stick_x, -gamepad1.right_stick_x);

        CheckLoop();
        Pose pose = driveThread.getPose();
        telemetryC.addLine("X: " + pose.x());
        telemetryC.addLine("Y: " + pose.y());
        telemetryC.addLine("Heading: " + Math.toDegrees(pose.heading()));
        telemetryC.addData("Launcher", launcherState ? "ON" : "OFF");
        telemetryC.addData("Launcher Target RPM", launcherMotor.getTargetRPM());
        telemetryC.addData("Launcher RPM", launcherMotor.getRPM());
        telemetryC.addData("Launcher Power", launcherMotor.getPIDOutput());
        telemetryC.addData("Launcher Ready", launcherMotor.atTargetRPM());
        telemetryC.addData("blocker", intakeBlockerState);
        telemetryC.addData("intake", intakeState);
        telemetryC.addData("pollenPicker", pollenPickerState);

        telemetryC.update();
    }

    @Override
    public void stop() {
        // Join the drive thread first so it can't overwrite the stop with another manual() call
        driveThread.stop();
        follower.stop();
        follower.drivetrain.stop();
        intakeMotor.setPower(0);
        launcherMotor.setPower(0);
        blockerMotor.setPower(0);
    }

    public void CheckLoop() {
        switch (intakeState) {
            case IN:
                intakeMotor.setPower(MDOConstants.IntakeSpeedIN);
                break;
            case OUT:
                intakeMotor.setPower(MDOConstants.IntakeSpeedOUT);
                break;
            case STOP:
                intakeMotor.setPower(0);
                break;
        }
        switch (intakeBlockerState) {
            // Raw motor power: +1 is full forward, -1 is full reverse
            case IN:
                blockerMotor.setPower(1);
                setLedIndicator0(MDOConstants.inLedIndicator0);
                break;
            case OUT:
                blockerMotor.setPower(-1);
                setLedIndicator0(MDOConstants.outLedIndicator0);
                break;
            case STOP:
                blockerMotor.setPower(0);
                setLedIndicator0(MDOConstants.stopLedIndicator0);
                break;
        }
        switch (pollenPickerState) {
            case UP:
                pollenPickerServo.setPosition(MDOConstants.pollenPickerUp);
                break;
            case DOWN:
                pollenPickerServo.setPosition(MDOConstants.pollenPickerDown);
                break;
            case BLOCK:
                pollenPickerServo.setPosition(MDOConstants.pollenPickerBlock);
                break;
        }
        if (launcherState) {
            launcherMotor.setRPM(MDOConstants.LauncherRPM);
            launcherMotor.updateRPMPID();
        } else {
            // setPower leaves RPM mode, so the PID stops driving the motor
            launcherMotor.setPower(0);
        }
    }

    private void setLedIndicator0(double color) {
        if (ledIndicator0 != null) {
            ledIndicator0.setPosition(color);
        }
    }

    /**
     * Flywheel velocity controller: feedforward on the target RPM does most of the work, P corrects
     * load changes, and a clamped I removes the last bit of steady-state error. No D, since it would
     * just amplify encoder velocity noise. Gains are suppliers, so dashboard edits apply live.
     */
    public static Controller launcherController() {
        return Controller.proportionalFeedforward(() -> MDOConstants.LauncherKF)
                .plus(Controller.proportional(() -> MDOConstants.LauncherKP))
                .plus(Controller.integral(
                        () -> MDOConstants.LauncherKI,
                        () -> MDOConstants.LauncherIZone,
                        () -> 1.0,
                        () -> MDOConstants.LauncherMaxI));
    }
}
