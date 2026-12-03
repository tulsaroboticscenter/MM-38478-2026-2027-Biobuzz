package org.firstinspires.ftc.teamcode.opModes.Auto;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

@Autonomous(name="Park Only", group="Auto")
public class ParkOnly extends LinearOpMode {

    // ---------------- Hardware ----------------
    private DcMotor frontLeftDrive, frontRightDrive, backLeftDrive, backRightDrive;
    private DcMotor[] driveMotors;
    private IMU imu;
    private double headingOffset = 0;   // raw IMU yaw that counts as "0 degrees"

    // ---------------- IMU mounting ----------------
    static final RevHubOrientationOnRobot.LogoFacingDirection HUB_LOGO =
            RevHubOrientationOnRobot.LogoFacingDirection.UP;
    static final RevHubOrientationOnRobot.UsbFacingDirection HUB_USB =
            RevHubOrientationOnRobot.UsbFacingDirection.FORWARD;

    // ---------------- Parking ----------------
    static final double PARK_FORWARD_IN = 12;   // drive forward 12 in
    static final double PARK_POWER      = 0.4;

    // ---------------- Drive constants ----------------
    // goBILDA 5203 435 RPM (1:1) = 384.5 ticks/rev; goBILDA 96mm mecanum.
    static final double DRIVE_TICKS_PER_REV = 384.5;
    static final double WHEEL_DIAMETER_IN   = 96.0 / 25.4;
    static final double TICKS_PER_INCH      = DRIVE_TICKS_PER_REV / (Math.PI * WHEEL_DIAMETER_IN); // ~32.4
    static final double STRAFE_CORRECTION   = 1.1;

    static final double MIN_DRIVE_POWER = 0.15;  // enough to keep moving at the end
    static final double ACCEL_TIME_SEC  = 0.4;   // ramp up to full power over this time
    static final double SLOWDOWN_IN     = 10.0;  // start slowing this far from target
    static final double POSITION_TOL_IN = 0.25;  // "arrived" when this close

    // ---------------- Braking ----------------
    static final double HOLD_POWER = 0.3;
    static final double HOLD_SEC   = 0.2;

    // ---------------- Heading (IMU) correction while driving ----------------
    static final double TARGET_HEADING     = 0.0;    // = how robot was aimed at START
    static final double DRIVE_HEADING_KP   = 0.05;
    static final double DRIVE_HEADING_KI   = 0.004;
    static final double HEADING_I_LIMIT    = 0.15;
    static final double MAX_DRIVE_CORRECT  = 0.3;

    // ---------------- Sideways drift correction while driving ----------------
    static final double CROSS_TRACK_KP     = 0.12;
    static final double MAX_CROSS_CORRECT  = 0.25;

    // ---------------- Straightening in place ----------------
    static final double TURN_KP            = 0.02;
    static final double TURN_MIN_POWER     = 0.10;
    static final double TURN_MAX_POWER     = 0.40;
    static final double HEADING_TOL_DEG    = 1.0;
    static final double TURN_SETTLE_SEC    = 0.15;
    static final double TURN_TIMEOUT_SEC   = 1.5;

    @Override
    public void runOpMode() {

        // ---- Hardware map (same names as TeleOp) ----
        frontLeftDrive  = hardwareMap.get(DcMotor.class, "front_left_drive");
        backLeftDrive   = hardwareMap.get(DcMotor.class, "back_left_drive");
        frontRightDrive = hardwareMap.get(DcMotor.class, "front_right_drive");
        backRightDrive  = hardwareMap.get(DcMotor.class, "back_right_drive");
        driveMotors = new DcMotor[]{frontLeftDrive, frontRightDrive, backLeftDrive, backRightDrive};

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

        // ---- INIT: keep heading zeroed while the robot sits in position ----
        while (opModeInInit()) {
            zeroHeading();

            telemetry.addLine("Park Only");
            telemetry.addData("Park", "Forward %.0f in", PARK_FORWARD_IN);
            telemetry.addData("Heading (zeroed)", "%.1f deg", getHeading());
            telemetry.update();
        }

        if (isStopRequested()) return;

        // Lock in the starting direction as 0 degrees at the moment START is pressed.
        zeroHeading();

        // ================= AUTONOMOUS =================
        driveInches(PARK_FORWARD_IN, 0, PARK_POWER);

        telemetry.addData("Auto", "Complete");
        telemetry.update();
        while (opModeIsActive()) idle();
    }

    // ===================== Drive helpers =====================

    /**
     * Drive a set distance using encoders while holding heading with the IMU,
     * correcting sideways drift, and ramping speed. Then brake and straighten.
     * forwardIn: + forward, - backward.   strafeIn: + right, - left.
     */
    private void driveInches(double forwardIn, double strafeIn, double maxPower) {
        if (!opModeIsActive()) return;

        double fwdTicks = forwardIn * TICKS_PER_INCH;
        double strTicks = strafeIn  * TICKS_PER_INCH * STRAFE_CORRECTION;
        double totalTicks = Math.hypot(fwdTicks, strTicks);
        if (totalTicks < 1) return;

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

            double movedAxial   = (dFL + dFR + dBL + dBR) / 4.0;
            double movedLateral = (dFL - dFR - dBL + dBR) / 4.0;

            double progress   = movedAxial * dirAxial  + movedLateral * dirLateral;
            double crossTrack = movedAxial * perpAxial + movedLateral * perpLateral;
            double remaining  = totalTicks - progress;
            if (remaining <= tolTicks) break;

            double rampUp   = MIN_DRIVE_POWER + (maxPower - MIN_DRIVE_POWER) * (driveTimer.seconds() / ACCEL_TIME_SEC);
            double rampDown = maxPower * (remaining / slowdownTicks);
            double speed = Math.min(maxPower, Math.min(rampUp, rampDown));
            speed = Math.max(speed, MIN_DRIVE_POWER);

            double headingError = angleWrap(getHeading() - TARGET_HEADING);
            headingIntegral += headingError * dt;
            double iTerm = Range.clip(headingIntegral * DRIVE_HEADING_KI, -HEADING_I_LIMIT, HEADING_I_LIMIT);
            double turn  = Range.clip(headingError * DRIVE_HEADING_KP + iTerm,
                    -MAX_DRIVE_CORRECT, MAX_DRIVE_CORRECT);

            double crossIn  = crossTrack / TICKS_PER_INCH;
            double crossCmd = Range.clip(-crossIn * CROSS_TRACK_KP, -MAX_CROSS_CORRECT, MAX_CROSS_CORRECT);

            double axialCmd   = dirAxial   * speed + perpAxial   * crossCmd;
            double lateralCmd = dirLateral * speed + perpLateral * crossCmd;

            setDrivePowers(axialCmd, lateralCmd, turn);

            telemetry.addData("Driving", "fwd %.0f in", forwardIn);
            telemetry.addData("Remaining", "%.1f in", remaining / TICKS_PER_INCH);
            telemetry.addData("Heading", "%.1f deg", getHeading());
            telemetry.update();
        }

        stopDrive();
        holdPosition();
        straighten();
        holdPosition();
    }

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

    private void straighten() {
        ElapsedTime turnTimer = new ElapsedTime();
        ElapsedTime settleTimer = new ElapsedTime();
        boolean inTol = false;

        while (opModeIsActive() && turnTimer.seconds() < TURN_TIMEOUT_SEC) {
            double error = angleWrap(getHeading() - TARGET_HEADING);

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

            telemetry.addData("Straightening", "heading %.1f deg", getHeading());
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

    private double getHeading() {
        return angleWrap(getRawYaw() - headingOffset);
    }

    private double getRawYaw() {
        return imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES);
    }

    private void zeroHeading() {
        headingOffset = getRawYaw();
    }

    private double angleWrap(double deg) {
        while (deg > 180)   deg -= 360;
        while (deg <= -180) deg += 360;
        return deg;
    }
}