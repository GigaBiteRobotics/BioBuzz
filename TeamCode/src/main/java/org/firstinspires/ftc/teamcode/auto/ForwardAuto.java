package org.firstinspires.ftc.teamcode.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.ElapsedTime;

/**
 * Timed auto with no odometry: full power forward for DRIVE_SECONDS, then the drive motors float.
 */
@Autonomous(name = "Forward Auto", group = "!simple")
public class ForwardAuto extends LinearOpMode {

    private static final double DRIVE_SECONDS = 0.25;

    @Override
    public void runOpMode() {
        // Names and directions match Constants.drivetrainConfig
        DcMotor[] motors = {
                initMotor("lf", DcMotorSimple.Direction.FORWARD),
                initMotor("lr", DcMotorSimple.Direction.REVERSE),
                initMotor("rf", DcMotorSimple.Direction.FORWARD),
                initMotor("rr", DcMotorSimple.Direction.FORWARD),
        };

        telemetry.addLine("Initialized");
        telemetry.update();

        waitForStart();

        ElapsedTime timer = new ElapsedTime();
        for (DcMotor motor : motors) motor.setPower(1.0);
        while (opModeIsActive() && timer.seconds() < DRIVE_SECONDS) {
            idle();
        }

        // FLOAT zero power behavior means the wheels coast instead of braking
        for (DcMotor motor : motors) motor.setPower(0);
    }

    private DcMotor initMotor(String name, DcMotorSimple.Direction direction) {
        DcMotor motor = hardwareMap.get(DcMotor.class, name);
        motor.setDirection(direction);
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        return motor;
    }
}
