package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.tuning.autotune.Procedure;
import com.pedropathing.tuning.autotune.Tuner;

import org.firstinspires.ftc.teamcode.pedro.procedures.ForesightTuner;
import org.firstinspires.ftc.teamcode.pedro.procedures.MecanumTuner;
import org.firstinspires.ftc.teamcode.pedro.procedures.Tests;
import org.firstinspires.ftc.teamcode.pedro.procedures.TwoWheelTuner;

/**
 * Procedures shown in AutoTune at http://192.168.43.1:10158 (connect to the robot's Wi-Fi first).
 * Each static {@link Tuner} method is found automatically when the code loads.
 *
 * <p>Tune in this order, pasting each result from the Java tab into {@link Constants}
 * and redeploying before the next step:</p>
 * <ol>
 *     <li>Mecanum Tuner: motor names and directions → {@code drivetrainConfig}</li>
 *     <li>Two Wheel Tuner: pod resolution, directions and offsets → {@code localizerConfig}</li>
 *     <li>Tests → Localization: check x grows forward and y grows strafing left</li>
 *     <li>Foresight Tuner: run its sub-tuners in the listed order → {@code foresightConfig}</li>
 *     <li>Tests → Line / Curve / Hold: check the full Follower</li>
 * </ol>
 */
public class Tuning {
    @Tuner
    public static Procedure mecanumTuner() {
        return new MecanumTuner();
    }
    @Tuner
    public static Procedure tests() {
        // All three are needed: the localizer for Localization/Odometry/Pose, Foresight for Line/Curve/Hold
        return new Tests(Constants::drivetrain, Constants::localizer, Constants::algorithm);
    }
    @Tuner
    public static Procedure twoWheelTuner() {
        return new TwoWheelTuner();
    }
    @Tuner
    public static Procedure foresightTuner() {
        return new ForesightTuner(Constants::localizer, Constants::drivetrain);
    }

}
