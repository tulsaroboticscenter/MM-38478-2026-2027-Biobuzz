package org.firstinspires.ftc.teamcode.opModes.Auto;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

@Autonomous(name="Wait, Shoot + Park", group="Auto")
public class WaitShootAndPark extends LinearOpMode {

    // ---------------- Hardware ----------------
    private DcMotor frontLeftDrive, frontRightDrive, backLeftDrive, backRightDrive;
    private DcMotor[] driveMotors;
    private DcMotorEx barrel, barreltwo;
    private DcMotor intake, intaketwo;
    private IMU imu;
    private double headingOffset = 0;   // raw IMU yaw that counts as "0 degrees"

    // ---------------- IMU mounting ----------------
    static final RevHubOrientationOnRobot.LogoFacingDirection HUB_LOGO =
            RevHubOrientationOnRobot.LogoFacingDirection.UP;
    static final RevHubOrientationOnRobot.UsbFacingDirection HUB_USB =
            RevHubOrientationOnRobot.UsbFacingDirection.FORWARD;

    // ---------------- Start delay ----------------
    static final double START_DELAY_SEC = 10.0;

    // ---------------- Parking ----------------
    static final double PARK_BACK_IN    = 8;     // back 4 in
    // Heading to turn to: -90 = turn RIGHT (clockwise), +90 = turn LEFT (counter-clockwise)
    static final double PARK_TURN_DEG   = -90;
    static final double PARK_TO_WALL_IN = 30;    // then back 4 ft toward the wall

    // ---------------- Drive constants ----------------
    // goBILDA 5203 435 RPM (1:1) = 384.5 ticks/rev; goBILDA 96mm mecanum.
    static final double DRIVE_TICKS_PER_REV = 384.5;
    static final double WHEEL_DIAMETER_IN   = 96.0 / 25.4;
    static final double TICKS_PER_INCH      = DRIVE_TICKS_PER_REV / (Math.PI * WHEEL_DIAMETER_IN); // ~32.4
    static final double STRAFE_CORRECTION   = 1.1;   // raise if strafes come up short

    static final double DRIVE_POWER     = 0.4;   // short, precise moves
    static final double PARK_POWER      = 0.6;   // longer parking moves
    static final double MIN_DRIVE_POWER = 0.15;  // enough to keep moving at the end
    static final double ACCEL_TIME_SEC  = 0.4;   // ramp up to full power over this time
    static final double SLOWDOWN_IN     = 10.0;  // start slowing this far from target
    static final double POSITION_TOL_IN = 0.25;  // "arrived" when this close

    // ---------------- Braking ----------------
    static final double HOLD_POWER = 0.3;   // how hard the wheels hold position after a stop
    static final double HOLD_SEC   = 0.2;   // how long to hold

    // ---------------- Heading (IMU) correction while driving ----------------
    // Heading the robot holds while driving. 0 = how robot was aimed at START.
    // turnToHeading() changes it; every drive after that holds the new heading.
    private double targetHeading = 0.0;
    static final double DRIVE_HEADING_KP   = 0.04;   // per degree of error
    static final double DRIVE_HEADING_KI   = 0.002;  // builds up if a small error persists
    static final double HEADING_I_LIMIT    = 0.15;   // cap on the build-up term
    static final double MAX_DRIVE_CORRECT  = 0.3;

    // ---------------- Sideways drift correction while driving ----------------
    static final double CROSS_TRACK_KP     = 0.08;   // power per inch of sideways drift
    static final double MAX_CROSS_CORRECT  = 0.2;

    // ---------------- Turning / straightening in place ----------------
    static final double TURN_KP            = 0.02;
    static final double TURN_MIN_POWER     = 0.10;
    static final double TURN_MAX_POWER     = 0.40;
    static final double HEADING_TOL_DEG    = 1.0;
    static final double TURN_SETTLE_SEC    = 0.15;
    static final double TURN_TIMEOUT_SEC   = 1.5;   // small straighten after a drive
    static final double BIG_TURN_TIMEOUT_SEC = 3.0; // a full 90-degree turn

    // ---------------- Shooter / intake constants ----------------
    static final double BARREL_TICKS_PER_REV = 28.0;   // goBILDA 6000 RPM
    static final double SHOOT_RPM            = 2900;
    static final double RPM_TOLERANCE        = 100;

    @Override
    public void runOpMode() {

        // ---- Hardware map (same names as TeleOp) ----
        frontLeftDrive  = hardwareMap.get(DcMotor.class, "front_left_drive");
        backLeftDrive   = hardwareMap.get(DcMotor.class, "back_left_drive");
        frontRightDrive = hardwareMap.get(DcMotor.class, "front_right_drive");
        backRightDrive  = hardwareMap.get(DcMotor.class, "back_right_drive");
        driveMotors = new DcMotor[]{frontLeftDrive, frontRightDrive, backLeftDrive, backRightDrive};

        barrel    = hardwareMap.get(DcMotorEx.class, "barrel_motor");
        barreltwo = hardwareMap.get(DcMotorEx.class, "barreltwo_motor");
        intake    = hardwareMap.get(DcMotor.class, "intake_motor");
        intaketwo = hardwareMap.get(DcMotor.class, "intaketwo_motor");

        // ---- IMU ----
        imu = hardwareMap.get(IMU.class, "imu");
        imu.initialize(new IMU.Parameters(new RevHubOrientationOnRobot(HUB_LOGO, HUB_USB)));
        sleep(250);
        imu.resetYaw();
        zeroHeading();

        // ---- Drive setup ----
        frontLeftDrive.setDirection(DcMotor.Direction.REVERSE);
        backLeftDrive.setDirection(DcMotor.Direction.REVERSE);
        frontRightDrive.setDirection(DcMotor.Direction.FORWARD);
        backRightDrive.setDirection(DcMotor.Direction.FORWARD);

        for (DcMotor m : driveMotors) {
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            m.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            m.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        }

        // ---- Shooter setup (same as TeleOp) ----
        barrel.setDirection(DcMotor.Direction.REVERSE);
        barreltwo.setDirection(DcMotor.Direction.FORWARD);
        barrel.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        barreltwo.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        barrel.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        barreltwo.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        barrel.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        barreltwo.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        // ---- INIT: keep heading zeroed while the robot sits in position ----
        while (opModeInInit()) {
            zeroHeading();

            telemetry.addLine("Wait, Shoot + Park");
            telemetry.addData("Start delay", "%.0f s", START_DELAY_SEC);
            telemetry.addData("Park", "Back %.0f in, turn %s 90, back %.0f in to wall",
                    PARK_BACK_IN, PARK_TURN_DEG < 0 ? "RIGHT" : "LEFT", PARK_TO_WALL_IN);
            telemetry.addData("Heading (zeroed)", "%.1f deg", getHeading());
            telemetry.addData("Raw IMU yaw", "%.1f deg", getRawYaw());
            telemetry.update();
        }

        if (isStopRequested()) return;

        // Lock in the starting direction as 0 degrees at the moment START is pressed.
        zeroHeading();

        // ================= AUTONOMOUS SEQUENCE =================

        // 1. Wait 10 seconds
        waitSeconds(START_DELAY_SEC, "Start delay");

        // 2. Shooter on at 2900 RPM
        setBarrelRPM(SHOOT_RPM);

        // 3. Primary intake on (stays on until everything turns off)
        intake.setPower(1);

        // 4. Drive backward 4 inches
        driveInches(-4, 0, DRIVE_POWER);

        // 5. Reverse secondary intake for 0.25 s, then off
        intaketwo.setPower(-1);
        waitSeconds(0.25, "Intake 2 reverse");
        intaketwo.setPower(0);

        // 6. Drive forward 2 inches
        driveInches(2, 0, DRIVE_POWER);

        // Make sure the shooter is at speed before feeding (max 1.5 s)
        waitForBarrelRPM(SHOOT_RPM, 1.5);

        // 7. Secondary intake on for 7 seconds (feeding the shooter)
        intaketwo.setPower(1);
        waitSeconds(7.0, "Shooting");

        // 8. Everything off
        setBarrelRPM(0);
        intaketwo.setPower(0);
        intake.setPower(0);

        // 9. Park
        driveInches(-PARK_BACK_IN, 0, DRIVE_POWER);      // back 4 in
        turnToHeading(PARK_TURN_DEG);                     // turn 90 degrees
        driveInches(-PARK_TO_WALL_IN, 0, PARK_POWER);     // back 4 ft toward the wall
        driveInches(2, 0, PARK_POWER);     // back give space from the wall

        telemetry.addData("Auto", "Complete");
        telemetry.update();
        while (opModeIsActive()) idle();
    }

    // ===================== Drive helpers =====================

    /**
     * Drive a set distance using encoders while:
     *   - holding targetHeading with the IMU (P + small I term),
     *   - correcting sideways drift using the wheel encoders,
     *   - ramping up at the start and slowing down at the end.
     * Then brake, hold position, and straighten before returning.
     * forwardIn: + forward, - backward.   strafeIn: + right, - left.
     * (Directions are relative to the robot, not the field.)
     */
    private void driveInches(double forwardIn, double strafeIn, double maxPower) {
        if (!opModeIsActive()) return;

        double fwdTicks = forwardIn * TICKS_PER_INCH;
        double strTicks = strafeIn  * TICKS_PER_INCH * STRAFE_CORRECTION;
        double totalTicks = Math.hypot(fwdTicks, strTicks);
        if (totalTicks < 1) return;

        // Unit direction of travel, and the direction perpendicular to it
        double dirAxial    = fwdTicks / totalTicks;
        double dirLateral  = strTicks / totalTicks;
        double perpAxial   = -dirLateral;
        double perpLateral =  dirAxial;

        int flStart = frontLeftDrive.getCurrentPosition();
        int frStart = frontRightDrive.getCurrentPosition();
        int blStart = backLeftDrive.getCurrentPosition();
        int brStart = backRightDrive.getCurrentPosition();

        double slowdownTicks = SLOWDOWN_IN * TICKS_PER_INCH;
        double tolTicks      = POSITION_TOL_IN * TICKS_PER_INCH;

        double distIn  = Math.hypot(forwardIn, strafeIn);
        double timeout = (distIn / (86.0 * maxPower)) * 2.0 + 2.0;   // safety net

        double headingIntegral = 0;
        ElapsedTime driveTimer = new ElapsedTime();
        ElapsedTime loopTimer  = new ElapsedTime();

        while (opModeIsActive() && driveTimer.seconds() < timeout) {
            double dt = loopTimer.seconds();
            loopTimer.reset();

            int dFL = frontLeftDrive.getCurrentPosition()  - flStart;
            int dFR = frontRightDrive.getCurrentPosition() - frStart;
            int dBL = backLeftDrive.getCurrentPosition()   - blStart;
            int dBR = backRightDrive.getCurrentPosition()  - brStart;

            // How far we've gone forward / sideways (mecanum kinematics)
            double movedAxial   = (dFL + dFR + dBL + dBR) / 4.0;
            double movedLateral = (dFL - dFR - dBL + dBR) / 4.0;

            // Progress along our path, and drift off of it
            double progress   = movedAxial * dirAxial  + movedLateral * dirLateral;
            double crossTrack = movedAxial * perpAxial + movedLateral * perpLateral;
            double remaining  = totalTicks - progress;
            if (remaining <= tolTicks) break;

            // Speed: ramp up at the start, slow down near the end
            double rampUp   = MIN_DRIVE_POWER + (maxPower - MIN_DRIVE_POWER) * (driveTimer.seconds() / ACCEL_TIME_SEC);
            double rampDown = maxPower * (remaining / slowdownTicks);
            double speed = Math.min(maxPower, Math.min(rampUp, rampDown));
            speed = Math.max(speed, MIN_DRIVE_POWER);

            // Heading correction (IMU yaw + is CCW; drive "yaw" + is CW)
            double headingError = angleWrap(getHeading() - targetHeading);
            headingIntegral += headingError * dt;
            double iTerm = Range.clip(headingIntegral * DRIVE_HEADING_KI, -HEADING_I_LIMIT, HEADING_I_LIMIT);
            double turn  = Range.clip(headingError * DRIVE_HEADING_KP + iTerm,
                    -MAX_DRIVE_CORRECT, MAX_DRIVE_CORRECT);

            // Sideways drift correction: push back toward the line
            double crossIn  = crossTrack / TICKS_PER_INCH;
            double crossCmd = Range.clip(-crossIn * CROSS_TRACK_KP, -MAX_CROSS_CORRECT, MAX_CROSS_CORRECT);

            double axialCmd   = dirAxial   * speed + perpAxial   * crossCmd;
            double lateralCmd = dirLateral * speed + perpLateral * crossCmd;

            setDrivePowers(axialCmd, lateralCmd, turn);

            telemetry.addData("Driving", "fwd %.0f in, strafe %.0f in", forwardIn, strafeIn);
            telemetry.addData("Remaining", "%.1f in", remaining / TICKS_PER_INCH);
            telemetry.addData("Heading", "%.1f deg (target %.0f, turn %.2f)", getHeading(), targetHeading, turn);
            telemetry.addData("Side drift", "%.2f in (corr %.2f)", crossIn, crossCmd);
            showShooterTelemetry();
            telemetry.update();
        }

        stopDrive();
        holdPosition();
        straighten(TURN_TIMEOUT_SEC);
        holdPosition();
    }

    /** Turn in place to a new heading (degrees, + = counter-clockwise) and keep it for later drives. */
    private void turnToHeading(double headingDeg) {
        if (!opModeIsActive()) return;
        targetHeading = angleWrap(headingDeg);
        straighten(BIG_TURN_TIMEOUT_SEC);
        holdPosition();
    }

    /** Actively lock the wheels where they are for a moment so the robot doesn't coast. */
    private void holdPosition() {
        for (DcMotor m : driveMotors) {
            m.setTargetPosition(m.getCurrentPosition());
            m.setMode(DcMotor.RunMode.RUN_TO_POSITION);
            m.setPower(HOLD_POWER);
        }
        ElapsedTime t = new ElapsedTime();
        while (opModeIsActive() && t.seconds() < HOLD_SEC) {
            idle();
        }
        for (DcMotor m : driveMotors) {
            m.setPower(0);
            m.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        }
    }

    /** Turn in place to targetHeading. */
    private void straighten(double timeoutSec) {
        ElapsedTime turnTimer = new ElapsedTime();
        ElapsedTime settleTimer = new ElapsedTime();
        boolean inTol = false;

        while (opModeIsActive() && turnTimer.seconds() < timeoutSec) {
            double error = angleWrap(getHeading() - targetHeading);

            if (Math.abs(error) <= HEADING_TOL_DEG) {
                if (!inTol) { inTol = true; settleTimer.reset(); }
                stopDrive();
                if (settleTimer.seconds() >= TURN_SETTLE_SEC) break;
            } else {
                inTol = false;
                double turn = error * TURN_KP;
                turn = Math.signum(turn) * Range.clip(Math.abs(turn), TURN_MIN_POWER, TURN_MAX_POWER);
                setDrivePowers(0, 0, turn);
            }

            telemetry.addData("Turning", "heading %.1f deg -> target %.0f", getHeading(), targetHeading);
            showShooterTelemetry();
            telemetry.update();
        }
        stopDrive();
    }

    /** Same mecanum mixing as TeleOp: axial (+fwd), lateral (+right), yaw (+clockwise). */
    private void setDrivePowers(double axial, double lateral, double yaw) {
        double fl = axial + lateral + yaw;
        double fr = axial - lateral - yaw;
        double bl = axial - lateral + yaw;
        double br = axial + lateral - yaw;

        double max = Math.max(Math.max(Math.abs(fl), Math.abs(fr)), Math.max(Math.abs(bl), Math.abs(br)));
        if (max > 1.0) { fl /= max; fr /= max; bl /= max; br /= max; }

        frontLeftDrive.setPower(fl);
        frontRightDrive.setPower(fr);
        backLeftDrive.setPower(bl);
        backRightDrive.setPower(br);
    }

    private void stopDrive() {
        for (DcMotor m : driveMotors) m.setPower(0);
    }

    // ===================== Heading helpers =====================

    /** Heading relative to the starting direction: 0 = how the robot was aimed at START. */
    private double getHeading() {
        return angleWrap(getRawYaw() - headingOffset);
    }

    private double getRawYaw() {
        return imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES);
    }

    /** Make the robot's current direction count as 0 degrees. */
    private void zeroHeading() {
        headingOffset = getRawYaw();
    }

    /** Keep an angle between -180 and +180. */
    private double angleWrap(double deg) {
        while (deg > 180)   deg -= 360;
        while (deg <= -180) deg += 360;
        return deg;
    }

    private void waitSeconds(double seconds, String label) {
        ElapsedTime t = new ElapsedTime();
        while (opModeIsActive() && t.seconds() < seconds) {
            telemetry.addData(label, "%.1f / %.1f s", t.seconds(), seconds);
            telemetry.addData("Heading", "%.1f deg", getHeading());
            showShooterTelemetry();
            telemetry.update();
        }
    }

    // ===================== Shooter helpers =====================

    private void setBarrelRPM(double rpm) {
        double tps = rpm * BARREL_TICKS_PER_REV / 60.0;
        barrel.setVelocity(tps);
        barreltwo.setVelocity(tps);
    }

    private double getRPM(DcMotorEx m) {
        return m.getVelocity() * 60.0 / BARREL_TICKS_PER_REV;
    }

    private void waitForBarrelRPM(double target, double timeoutSec) {
        ElapsedTime t = new ElapsedTime();
        while (opModeIsActive() && t.seconds() < timeoutSec &&
                (Math.abs(getRPM(barrel) - target) > RPM_TOLERANCE ||
                        Math.abs(getRPM(barreltwo) - target) > RPM_TOLERANCE)) {
            telemetry.addData("Shooter", "Spinning up...");
            showShooterTelemetry();
            telemetry.update();
        }
    }

    private void showShooterTelemetry() {
        telemetry.addData("Barrel RPM", "%.0f / %.0f", getRPM(barrel), getRPM(barreltwo));
    }
}