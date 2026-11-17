package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;

@TeleOp(name = "Step 4: Drive The Robot!", group = "Training")
public class Step4_DriveTheRobot extends LinearOpMode {

    @Override
    public void runOpMode() {
        // This robot has 4 drive motors, one at each corner:
        // lf = Left Front     rf = Right Front
        // lr = Left Rear      rr = Right Rear
        DcMotor lfMotor = hardwareMap.get(DcMotor.class, "lf");
        DcMotor lrMotor = hardwareMap.get(DcMotor.class, "lr");
        DcMotor rfMotor = hardwareMap.get(DcMotor.class, "rf");
        DcMotor rrMotor = hardwareMap.get(DcMotor.class, "rr");

        // The right side motors are mounted backwards, just like in Step 1-3!
        rfMotor.setDirection(DcMotor.Direction.REVERSE);
        rrMotor.setDirection(DcMotor.Direction.REVERSE);

        telemetry.addData("Status", "Ready! Press the Play button.");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {

            // Left stick UP/DOWN = drive forward/backward.
            // Remember: pushing forward on the stick gives a NEGATIVE number,
            // so we flip it with a minus sign.
            double drive = -gamepad1.left_stick_y;

            // Right stick LEFT/RIGHT = turn.
            double turn = gamepad1.right_stick_x;

            // TODO 1: Combine drive and turn for the LEFT side wheels (lf, lr).
            // Hint: drive + turn
            double leftPower = 0;

            // TODO 2: Combine drive and turn for the RIGHT side wheels (rf, rr).
            // Hint: drive - turn
            double rightPower = 0;

            // Both wheels on the same side always spin together.
            lfMotor.setPower(leftPower);
            lrMotor.setPower(leftPower);
            rfMotor.setPower(rightPower);
            rrMotor.setPower(rightPower);

            telemetry.addData("Drive (Forward/Back)", drive);
            telemetry.addData("Turn (Left/Right)", turn);
            telemetry.addData("Left Side Power", leftPower);
            telemetry.addData("Right Side Power", rightPower);
            telemetry.update();

            // BONUS CHALLENGE: Once you can drive forward/back and turn while
            // moving, try this: push ONLY the right stick, all the way to one
            // side, and do NOT touch the left stick at all (drive = 0).
            //
            // What does the robot do? Why do you think that happens, based on
            // the math you just wrote above for leftPower and rightPower?
        }
    }
}
