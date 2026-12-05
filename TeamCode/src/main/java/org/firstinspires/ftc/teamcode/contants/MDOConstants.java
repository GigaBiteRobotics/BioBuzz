package org.firstinspires.ftc.teamcode.contants;

import com.acmerobotics.dashboard.config.Config;

@Config
public class MDOConstants {
    public static double IntakeSpeedIN = 1.0;
    public static double IntakeSpeedOUT = -1.0;
    public static int LauncherRPM = 2400;
    // Launcher velocity control, error in RPM: power = KF * targetRPM + KP * error + KI * ∫error dt
    // Read live every loop, so dashboard edits apply immediately
    public static double LauncherKF = 0.0002; // ~1 / free speed of a bare 6000 RPM motor; tune this first
    public static double LauncherKP = 0.003;
    public static double LauncherKI = 0.001;
    public static double LauncherIZone = 100; // RPM; the integral only builds within this band, so no spin-up windup
    public static double LauncherMaxI = 100; // cap on ∫error (RPM·s), so KI can add at most KI * MaxI power
    // goBILDA RGB indicator positions: 0.0 off, 0.279 red, 0.333 orange, 0.388 yellow, 0.444 sage,
    // 0.5 green, 0.555 azure, 0.611 blue, 0.666 indigo, 0.722 violet, 1.0 white
    public static double inLedIndicator0 = 0.5;    // green
    public static double outLedIndicator0 = 0.611; // blue
    public static double stopLedIndicator0 = 0.279; // red
    public static double pollenPickerUp = 0.6;
    public static double pollenPickerDown = -1;
    public static double pollenPickerBlock = 0.6;
}
/*
type in here so it doesnt throw errors pls


 */