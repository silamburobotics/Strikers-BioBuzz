package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

/**
 * Flywheel speed control shared by the autos.
 *
 * USE_VELOCITY_CONTROL = true (default): same method as teleop. Shooter 1 runs in RUN_USING_ENCODER and is given a
 * speed with setVelocity, so the motor controller holds the RPM as the battery sags. Shooter 2 copies shooter 1's power.
 * With USE_TUNED_PIDF = true (default) shooter 1 uses the velocity PIDF tuned in teleop (P 1.0, I 0.2, D 0, F 19.7).
 *
 * USE_VELOCITY_CONTROL = false (fallback): the old power formula (target / 6000 + KP * error) plus an integral term (KI)
 * that removes the steady shortfall as the battery drops.
 */
@Config
public class AutoFlywheel {

    public static boolean USE_VELOCITY_CONTROL = true;

    // Velocity PIDF for shooter 1 (the values tuned in teleop). USE_TUNED_PIDF = false keeps the motor controller's defaults.
    public static boolean USE_TUNED_PIDF = true;
    public static double VEL_P = 1.0;
    public static double VEL_I = 0.2;
    public static double VEL_D = 0.0;
    public static double VEL_F = 19.7;

    public static double KP = 0.00018;          // fallback only: power per RPM of error
    public static double KI = 0.0003;           // fallback only: power per (RPM of error x second)
    public static double MAX_INTEGRAL = 0.2;    // fallback only: limit on the integral's power contribution

    private static double integral = 0.0;
    private static final ElapsedTime loopTimer = new ElapsedTime();

    /** Call once at init, in place of setting shooter 1's run mode. Also sets shooter 2. */
    public static void setup(DcMotorEx shooter1, DcMotorEx shooter2) {
        shooter1.setMode(USE_VELOCITY_CONTROL ? DcMotor.RunMode.RUN_USING_ENCODER : DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        shooter2.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        if (USE_VELOCITY_CONTROL && USE_TUNED_PIDF) {
            shooter1.setVelocityPIDFCoefficients(VEL_P, VEL_I, VEL_D, VEL_F); // same call and values as the tuned teleop
        }
        integral = 0.0;
        loopTimer.reset();
    }

    /**
     * Call every loop with the (already smoothed) target RPM. Returns shooter 1's measured RPM.
     */
    public static double update(DcMotorEx shooter1, DcMotorEx shooter2, double targetRPM) {
        double actualRPM1 = (shooter1.getVelocity() * 60.0) / StrikersConfig.TICKS_PER_REV;
        double dt = Math.min(loopTimer.seconds(), 0.1); // ignore long pauses
        loopTimer.reset();

        if (targetRPM <= 50.0) {
            integral = 0.0;
            shooter1.setPower(0.0);
            shooter2.setPower(0.0);
            return actualRPM1;
        }

        if (USE_VELOCITY_CONTROL) {
            double targetTPS = (targetRPM / 60.0) * StrikersConfig.TICKS_PER_REV;
            shooter1.setVelocity(targetTPS);
            shooter2.setPower(shooter1.getPower());
        } else {
            double errorRPM = targetRPM - actualRPM1;
            integral = Range.clip(integral + errorRPM * KI * dt, -MAX_INTEGRAL, MAX_INTEGRAL);
            double power = Range.clip(targetRPM / 6000.0 + errorRPM * KP + integral, 0.0, 1.0);
            shooter1.setPower(power);
            shooter2.setPower(power);
        }
        return actualRPM1;
    }
}
