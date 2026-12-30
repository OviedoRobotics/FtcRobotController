package org.firstinspires.ftc.teamcode;

import static java.lang.Math.toRadians;

import android.os.SystemClock;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

public abstract class AutonomousBase extends LinearOpMode {
    /* Declare OpMode members. */
    HardwareBuzzBot robot = new HardwareBuzzBot();

    // These constants define the desired driving/control characteristics
    // The can/should be tweaked to suite the specific robot drivetrain.
    static final boolean DRIVE_Y = true;    // Drive forward/backward
    static final boolean DRIVE_X = false;   // Drive right/left (not DRIVE_Y)

    static final int     DRIVE_TO             = 1;       // ACCURACY: tighter tolerances, and slows then stops at final position
    static final int     DRIVE_THRU           = 2;       // SPEED: looser tolerances, and leave motors running (ready for next command)
    static final double  P_DRIVE_COEFF        = 0.005;   // Larger is more responsive, but also less stable
    static final double  HEADING_THRESHOLD    = 2.0;     // Minimum of 1 degree for an integer gyro
    static final double  P_TURN_COEFF         = 0.050;   // Larger is more responsive, but also less stable
    static final double  DRIVE_SPEED_10       = 0.10;    // 
    static final double  DRIVE_SPEED_12       = 0.12;    //
    static final double  DRIVE_SPEED_15       = 0.15;    //
    static final double  DRIVE_SPEED_20       = 0.20;    // Lower speed for moving from a standstill
    static final double  DRIVE_SPEED_30       = 0.30;    // Lower speed for fine control going sideways
    static final double  DRIVE_SPEED_40       = 0.40;    // Normally go slower to achieve better accuracy
    static final double  DRIVE_SPEED_45       = 0.45;    // 
    static final double  DRIVE_SPEED_50       = 0.50;    //
    static final double  DRIVE_SPEED_55       = 0.55;    //
    static final double  DRIVE_SPEED_60       = 0.60;    //
    static final double  DRIVE_SPEED_70       = 0.70;    //
    static final double  DRIVE_SPEED_75       = 0.75;    //
    static final double  DRIVE_SPEED_80       = 0.80;    //
    static final double  DRIVE_SPEED_90       = 0.90;    //
    static final double  DRIVE_SPEED_100      = 1.00;    //
    static final double  TURN_SPEED_5         = 0.05;    //
    static final double  TURN_SPEED_10        = 0.10;    //
    static final double  TURN_SPEED_15        = 0.15;    //
    static final double  TURN_SPEED_20        = 0.15;    //
    static final double  TURN_SPEED_30        = 0.30;    //
    static final double  TURN_SPEED_40        = 0.40;    //
    static final double  TURN_SPEED_50        = 0.50;    //
    static final double  TURN_SPEED_55        = 0.55;    //
    static final double  TURN_SPEED_60        = 0.60;    //
    static final double  TURN_SPEED_70        = 0.70;    //
    static final double  TURN_SPEED_80        = 0.80;    //
    static final double  TURN_SPEED_90        = 0.90;    //
    static final double  TURN_SPEED_100       = 1.00;    //
    static final double STRAFE_MULTIPLIER  = 1.5;
    static final double MIN_SPIN_RATE      = 0.06;    // Minimum power to turn the robot
    static final double MIN_DRIVE_POW      = 0.06;    // Minimum speed to move the robot
    static final double MIN_DRIVE_MAGNITUDE = Math.sqrt(MIN_DRIVE_POW*MIN_DRIVE_POW+MIN_DRIVE_POW*MIN_DRIVE_POW);

    // NOTE: Initializing the odometry global X-Y and ANGLE to 0-0 and 0deg means the frame of reference for all movements is
    // the starting positioning/orientation of the robot.  An alternative is to make the bottom-left corner of the field the 0-0
    // point, with 0deg pointing forward.  That allows all absolute driveToPosition() commands to be an absolute x-y location
    // on the field.
    double robotGlobalXCoordinatePosition       = 0.0;   // inches
    double robotGlobalYCoordinatePosition       = 0.0;   // inches
    double robotOrientationRadians              = 0.0;   // radians 0deg (straight forward)

    double GLOBAL_DRIVE_TOLERANCE = 0.5; // default tolerance for DRIVE_TO unless override for a given driveToPosition()

    boolean runningAutonomous1 = true;  // affects our target location
    double  autoAimDistance                     = 0.0;   // inches  (always calculated)
    double  autoAimPower                        = 0.0;   // power   (always calculated)
    double  autoAimAngleDeg                     = 0.0;   // degrees (always calculated)
    boolean autoAimEnabled                      = false; // turret power/angle only adjusted when this flag is enabled
    
    String      storageDir;
    boolean     redAlliance      = true;   // Is alliance BLUE (true) or RED (false)?  Replaced in the individual autonomous programs!
    int         initMenuSelected = 1;      // start on the first entry
    int         initMenuMax      = 1;      // we have 1 total entries
    int         shoot1st_program = 2;      // Which autonomous routine should we run for the shoot 1st autonomous?
                                           // 1 = Coordinated 3-tip (4 preload, side flower, wait, garden, park)
                                           // 2 = Solo 2-tip (4 preload, side flower, rear flower, park)
                                           // 3 = Shoot Preload & Park
                                           // 4 = Only Park
    int         shoot2nd_program = 1;      // Which autonomous routine should we run for the shoot 2nd autonomous?
                                           // 1 = Coordinated 3-tip (wait, 4 preload, rear flower, park)
                                           // 2 = Solo 2-tip (wait, 4 preload, side flower, rear flower, park)
                                           // 3 = Shoot Preload & Park (wait, shoot, park)
                                           // 4 = Only Park
    int         waitBeforePL     = 0;      // wait before shooting preload [seconds]

    boolean     showAprilTagTelemetry = true;   // enable for debugging; disable when not needed

    //---------------------------------------------------------------------------------------

    ElapsedTime autonomousTimer     = new ElapsedTime();  // overall
    ElapsedTime motionTimer         = new ElapsedTime();  // for driving

    // gamepad controls for changing autonomous options
    boolean gamepad1_circle_last,   gamepad1_circle_now  =false;
    boolean gamepad1_cross_last,    gamepad1_cross_now   =false;
    boolean gamepad1_l_bumper_last, gamepad1_l_bumper_now=false;
    boolean gamepad1_r_bumper_last, gamepad1_r_bumper_now=false;
    boolean gamepad1_dpad_up_last, gamepad1_dpad_up_now = false;
    boolean gamepad1_dpad_down_last, gamepad1_dpad_down_now = false;
    boolean gamepad1_dpad_left_last, gamepad1_dpad_left_now = false;
    boolean gamepad1_dpad_right_last, gamepad1_dpad_right_now = false;

    /*---------------------------------------------------------------------------------*/
    protected void captureGamepad1Buttons() {
        gamepad1_circle_last     = gamepad1_circle_now;      gamepad1_circle_now     = gamepad1.circle;
        gamepad1_cross_last      = gamepad1_cross_now;       gamepad1_cross_now      = gamepad1.cross;
        gamepad1_l_bumper_last   = gamepad1_l_bumper_now;    gamepad1_l_bumper_now   = gamepad1.left_bumper;
        gamepad1_r_bumper_last   = gamepad1_r_bumper_now;    gamepad1_r_bumper_now   = gamepad1.right_bumper;
        gamepad1_dpad_up_last    = gamepad1_dpad_up_now;     gamepad1_dpad_up_now    = gamepad1.dpad_up;
        gamepad1_dpad_down_last  = gamepad1_dpad_down_now;   gamepad1_dpad_down_now  = gamepad1.dpad_down;
        gamepad1_dpad_left_last  = gamepad1_dpad_left_now;   gamepad1_dpad_left_now  = gamepad1.dpad_left;
        gamepad1_dpad_right_last = gamepad1_dpad_right_now;  gamepad1_dpad_right_now = gamepad1.dpad_right;
    } // captureGamepad1Buttons

    protected void processAutonomousInitMenu(boolean auto5) {
        // Refresh the gamepad controls
        captureGamepad1Buttons();
        // Update mechanisms (including bulkread, odometry, and limelight AprilTag hive status)
        performEveryLoopAuto();

        boolean nextEntry = (gamepad1_dpad_down_now  && !gamepad1_dpad_down_last);
        boolean prevEntry = (gamepad1_dpad_up_now    && !gamepad1_dpad_up_last);
        boolean nextValue = (gamepad1_dpad_right_now && !gamepad1_dpad_right_last);
        boolean prevValue = (gamepad1_dpad_left_now  && !gamepad1_dpad_left_last);

        // Shift DOWN one menu entry?
        if( nextEntry ) {
            initMenuSelected++;
            if (initMenuSelected > initMenuMax) {
                initMenuSelected = 1;  // wrap back to the start
            }
        } // next

        // Shift UP one menu entry?
        if( prevEntry ) {
            initMenuSelected--;
            if (initMenuSelected < 1) {
                initMenuSelected = initMenuMax;  // wrap down to the end
            }
        } // prev

        switch( initMenuSelected ) {
            //-------------- DELAY PRE-LOAD SHOOTING [0.5 sec resolution] --------------
            case 1 :
                if( nextValue ) {
                    if (waitBeforePL < 9) {
                        waitBeforePL++;
                    }
                } // next
                if( prevValue ) {
                    if (waitBeforePL > 0) {
                        waitBeforePL--;
                    }
                } // prev
                break;
            //-------------- SHOULDN'T GET HERE --------------
            default : // recover from bad state
                initMenuSelected = 1;
                break;
        } // switch()

        // Update our telemetry
        telemetry.addData("ALLIANCE", "%s", ((redAlliance)? "RED":"BLUE"));
        telemetry.addData("Preload delay", "%.1f sec %s",  waitBeforePL /2.0,    ((initMenuSelected==1)? "<-":"  ") );
        telemetry.addData("Odometry","x=%.2f y=%.2f  %.2f deg",
                robotGlobalXCoordinatePosition, robotGlobalYCoordinatePosition, Math.toDegrees(robotOrientationRadians) );

        if( showAprilTagTelemetry ) {
            updateAprilTagTelemetry(false);
        }
        telemetry.addData(">","version 100" );
        telemetry.update();
    } // processAutonomousInitMenu

    /*--------------------------------------------------------------------------------------------*/
    public void updateAprilTagTelemetry( boolean update_telemetry ) {
        telemetry.addLine("APRILTAG CLUSTER DATA");
        telemetry.addData(" Red Audience ","%d/4 visible, %d upright (%s)",
                robot.redAudienceVisible, robot.redAudienceScorable, ((robot.redAudienceUp)? "SCORABLE":"---"));
        telemetry.addData(" Red Scoring  ","%d/4 visible, %d upright (%s)",
                robot.redScoringVisible, robot.redScoringScorable, ((robot.redScoringUp)? "SCORABLE":"---"));
        telemetry.addData(" Blue Audience","%d/4 visible, %d upright (%s)",
                robot.blueAudienceVisible, robot.blueAudienceScorable, ((robot.blueAudienceUp)? "SCORABLE":"---"));
        telemetry.addData(" Blue Scoring ","%d/4 visible, %d upright (%s)",
                robot.blueScoringVisible, robot.blueScoringScorable, ((robot.blueScoringUp)? "SCORABLE":"---"));
        if( update_telemetry ) telemetry.update();
    } // updateAprilTagTelemetry

    /*--------------------------------------------------------------------------------------------*/
    // Establishes odometry starting position and angle for autonomous
    public void resetGlobalCoordinatePositionAuto(double posX, double posY, double posAngleDegree ){
//      robot.odom.resetPosAndIMU();   // don't need full recalibration; just reset our position in case of any movement
        robot.setPinpointFieldPosition( posX, posY );
        robot.odom.setHeading(posAngleDegree, AngleUnit.DEGREES);
        // TODO: currently autonomous has a separate set of robotGlobal coordinates.  Need to
        // merge those used in AutonomousBase with those in the hardware class used during Teleop.
        robotGlobalXCoordinatePosition = posX;  // This will get overwritten the first time
        robotGlobalYCoordinatePosition = posY;  // we call robot.odom.update()!
        robotOrientationRadians        = Math.toRadians( posAngleDegree );
    } // resetGlobalCoordinatePosition

    /*---------------------------------------------------------------------------------*/
    public void performEveryLoopAuto() {
        robot.readBulkData();  // 7.3 msec for readBulkData
        // Update the pinpoint odometry positions
        robot.updatePinpointFieldPosition();
        robotGlobalXCoordinatePosition = robot.robotGlobalXCoordinatePosition;
        robotGlobalYCoordinatePosition = robot.robotGlobalYCoordinatePosition;
        robotOrientationRadians        = Math.toRadians( robot.robotOrientationDegrees );
        // Use the limelight 3A to assess hive cell status
        robot.limelightHiveStatusUpdate();
        // Compute the power/angle needed for auto-aiming
//        autoAimDistance = getShootDistanceAutoFar();
//        autoAimPower    = robot.computeShooterPower(autoAimDistance);
//        autoAimAngleDeg = getShootAngleDegAutoFar();
//        if( autoAimEnabled ) {
//           robot.setTurretAngle(autoAimAngleDeg);
//           robot.shooterMotorsSetPower(autoAimPower);
//      }
    } // performEveryLoopAuto

    /*---------------------------------------------------------------------------------*/
    void driveAndRotate(double drivePower, double turnPower) {
        double frontRight, frontLeft, rearRight, rearLeft, maxPower;

        frontLeft  = drivePower - turnPower;
        frontRight = drivePower + turnPower;
        rearLeft   = drivePower - turnPower;
        rearRight  = drivePower + turnPower;

        // Normalize the values so none exceed +/- 1.0
        maxPower = Math.max( Math.max( Math.abs(rearLeft),  Math.abs(rearRight)  ),
                   Math.max( Math.abs(frontLeft), Math.abs(frontRight) ) );
        if (maxPower > 1.0)
        {
            rearLeft   /= maxPower;
            rearRight  /= maxPower;
            frontLeft  /= maxPower;
            frontRight /= maxPower;
        }
        // Update motor power settings:
        robot.driveTrainMotors( frontLeft, frontRight, rearLeft, rearRight );
    } // driveAndRotate

    /*---------------------------------------------------------------------------------------------
     * getAngle queries the current gyro angle
     * @return  current gyro angle (-179.9 to +180.0)
     */
    protected double getAngle() {
        // calculate error in -179.99 to +180.00 range  (
        double gryoAngle = robot.headingIMU();
        while (gryoAngle >   180.0) gryoAngle -= 360.0;
        while (gryoAngle <= -180.0) gryoAngle += 360.0;
        return gryoAngle;
    } // getAngle()

    /*---------------------------------------------------------------------------------------------
     * getError determines the error between the target angle and the robot's current heading
     * @param   targetAngle  Desired angle (relative to global reference established at last Gyro Reset).
     * @return  error angle: Degrees in the range +/- 180. Centered on the robot's frame of reference
     *          Positive error means the robot should turn LEFT (CCW) to reduce error.
     */
    protected double getError(double targetAngle) {
        // calculate error in -179 to +180 range  (
        double robotError = targetAngle - robot.headingIMU();
        while (robotError >  180.0)  robotError -= 360.0;
        while (robotError <= -180.0) robotError += 360.0;
        return robotError;
    } // getError()

    /*---------------------------------------------------------------------------------------------
     * getAngleError determines the error between the target angle and the robot's current heading
     * @param   targetAngle  Desired angle (relative to global reference established at last Gyro Reset).
     * @return  error angle: Degrees in the range +/- 180. Centered on the robot's frame of reference
     *          Positive error means the robot should turn LEFT (CCW) to reduce error.
     */
    protected double getAngleError(double targetAngle) {
        // calculate error in -179 to +180 range  (
        double robotError = targetAngle - robot.headingIMU();
        while (robotError >  180.0)  robotError -= 360.0;
        while (robotError <= -180.0) robotError += 360.0;
        return robotError;
    } // getAngleError()

    /*---------------------------------------------------------------------------------------------
     * returns desired steering force.  +/- 1 range.  positive = steer left
     * @param error   Error angle in robot relative degrees
     * @param PCoeff  Proportional Gain Coefficient
     * @return clippedSteering
     */
    protected double getSteer(double error, double PCoeff) {
        return Range.clip(error * PCoeff, -1, 1);
    } // getSteer()

    /*---------------------------------------------------------------------------------------------
     *  Method to spin on central axis to point in a new direction.
     *  Move will stop if either of these conditions occur:
     *  1) Move gets to the heading (angle)
     *  2) Driver stops the opmode running.
     *
     * @param speed Desired speed of turn.
     * @param angle      Absolute Angle (in Degrees) relative to last gyro reset.
     *                   0 = fwd. +ve is CCW from fwd. -ve is CW from forward.
     *                   If a relative angle is required, add/subtract from current heading.
     */
    public void gyroTurn( double speed, double angle ) {

        // keep looping while we are still active, and not on heading.
        while( opModeIsActive() && !onHeading(speed, angle, P_TURN_COEFF, 0.0,0.0) ) {
            // Bulk-refresh the Hub1/Hub2 device status (motor status, digital I/O) -- FASTER!
            performEveryLoopAuto();

            // update range sensor data
//          robot.updateRangeL();
//          robot.updateRangeR();
        }
    } // gyroTurn()

    /*---------------------------------------------------------------------------------------------
     *  Method to obtain & hold a heading for a finite amount of time
     *  Move will stop once the requested time has elapsed
     *
     * @param speed      Desired speed of turn.
     * @param angle      Absolute Angle (in Degrees) relative to last gyro reset.
     *                   0 = fwd. +ve is CCW from fwd. -ve is CW from forward.
     *                   If a relative angle is required, add/subtract from current heading.
     * @param holdTime   Length of time (in seconds) to hold the specified heading.
     */
    public void gyroHold( double speed, double angle, double holdTime) {

        ElapsedTime holdTimer = new ElapsedTime();

        // range check the provided angle
        if( (angle > 360.0) || (angle < -360.0) ) {
            angle = getAngle();  // maintain current angle
        }

        // keep looping while we have time remaining.
        holdTimer.reset();
        while (opModeIsActive() && (holdTimer.time() < holdTime)) {
            // Bulk-refresh the Hub1/Hub2 device status (motor status, digital I/O) -- FASTER!
            performEveryLoopAuto();
            // Update telemetry & Allow time for other processes to run.
            onHeading(speed, angle, P_TURN_COEFF, 0.0,0.0);
//          telemetry.update();
        }

        // Stop all motion;
        robot.driveTrainMotorsZero();
    } // gyroHold

    /*---------------------------------------------------------------------------------------------
     * Perform one cycle of closed loop heading control.
     *
     * @param speed     Desired speed of turn.
     * @param angle     Absolute Angle (in Degrees) relative to last gyro reset.
     *                  0 = fwd. +ve is CCW from fwd. -ve is CW from forward.
     *                  If a relative angle is required, add/subtract from current heading.
     * @param PCoeff    Proportional Gain coefficient
     * @param left_right Movement left/right  (positive=left,    negative=right)
     * @param fore_aft   Movement forward/aft (positive=forward, negative=aft)
     * @return onHeading
     */
    boolean onHeading(double speed, double angle, double PCoeff, double left_right, double fore_aft ) {
        double  error;
        double  steer;
        double  baseSpeed;
        double  faSpeed;
        double  lrSpeed;
        boolean onTarget = false;
        double  frontLeft;
        double  frontRight;
        double  backLeft;
        double  backRight;

        // determine turn power based on +/- error
        error = getError(angle);

        if (Math.abs(error) <= HEADING_THRESHOLD) {
            steer = 0.0;
            frontLeft  = 0.0;  // desired angle achieved; shut down all 4 motors
            frontRight = 0.0;
            backLeft   = 0.0;
            backRight  = 0.0;
            onTarget = true;
        }
        else {
            steer = getSteer(error, PCoeff);
            baseSpeed  = speed * steer;
            lrSpeed    = speed * left_right;  // scale left/right speed (-1.0 .. +1.0) using turn speed
            faSpeed    = speed * fore_aft;    // scale fore/aft   speed (-1.0 .. +1.0) using turn speed
            frontLeft  =  baseSpeed + lrSpeed;  // increases LEFT speed
            frontRight = -baseSpeed + lrSpeed;  // decreased RIGHT speed (less negative)
            backLeft   = frontLeft  - faSpeed;  // decreases
            backRight  = frontRight + faSpeed;  // increases
        }

        // Send desired speeds to motors.
        robot.frontLeftMotor.setPower(frontLeft);
        robot.frontRightMotor.setPower(frontRight);
        robot.rearLeftMotor.setPower(backLeft);
        robot.rearRightMotor.setPower(backRight);

        // Display drive status for the driver.
        if( false ) {
            // Display it for the driver.
            telemetry.addData("Target", "%5.2f", angle);
            telemetry.addData("Err/St", "%5.2f/%5.2f", error, steer);
            telemetry.addData("Speed Front", "%5.2f:%5.2f", frontLeft, frontRight);
            telemetry.addData("Speed Back ", "%5.2f:%5.2f", backLeft, backRight);
            telemetry.update();
        }
        return onTarget;
    } // onHeading()

    /**
     *
     * @param fl Front left motor power
     * @param fr Front right motor power
     * @param bl Back left motor power
     * @param br Back right motor power
     * @return Scaling factor to make sure power level is set to less than 1
     */
    public double scalePower(double fl, double fr, double bl, double br) {
        double scaleFactor = 1.0;
        double maxValue = Math.max(Math.abs(fl), Math.max(Math.abs(fr),
                Math.max(Math.abs(bl), Math.abs(br))));
        if(maxValue > 1.0) {
            scaleFactor = 1.0 / maxValue;
        }
        return scaleFactor;
    }

    //============================ TIME-BASED NAVIGATION FUNCTIONS ============================

    /*---------------------------------------------------------------------------------------------
     * Method will drive straight for a specified time.
     * @param speed  Speed to set all motors, positive forward, negative backward
     * @param time   How long to drive (milliseconds)
     */
    public void timeDriveStraight( double speed, int time ) {
        motionTimer.reset();
        robot.driveTrainMotors(speed, speed, speed, speed);
        while(opModeIsActive() && (motionTimer.milliseconds() <= time)) {
            performEveryLoopAuto();
        }
        robot.stopMotion();
    } // timeDriveStraight

    /*---------------------------------------------------------------------------------------------
     * Method will strafe straight for a specified time.
     * @param speed  Speed to set all motors, postive strafe left, negative strafe right
     * @param time   How long to strafe (milliseconds)
     */
    public void timeDriveStrafe( double speed, int time ) {
        motionTimer.reset();
        robot.driveTrainMotors(-speed, speed, speed, -speed);
        while(opModeIsActive() && (motionTimer.milliseconds() <= time)) {
            performEveryLoopAuto();
        }
        robot.stopMotion();
    } // timeDriveStrafe

    //============================ IMU/GYRO-BASED NAVIGATION FUNCTIONS ============================

    /*---------------------------------------------------------------------------------------------
     *  Method to drive on a fixed compass bearing (angle), based on encoder counts.
     *  Move will stop if either of these conditions occur:
     *  1) Move gets to the desired position
     *  2) Driver stops the opmode running.
     *
     * @param speed      Target speed for forward motion.  Should allow for _/- variance for adjusting heading
     * @param distance   Distance (in inches) to move from current position.  Negative distance means move backwards.
     * @param angle      Absolute Angle (in Degrees) relative to last gyro reset.
     *                   0 = fwd. +ve is CCW from fwd. -ve is CW from forward.
     *                   If a relative angle is required, add/subtract from current heading.
     */
    public void gyroDrive( double maxSpeed, boolean driveY, double distance, double angle, int driveType ) {
        double  error, steer;
        double  curSpeed, leftSpeed, rightSpeed, max;
        boolean reachedTarget;
        int     loopCount = 0;
        int     posTol = (driveType == DRIVE_TO)? 15:40;

        // Ensure that the opmode is still active
        if (opModeIsActive()) {

            // Bulk-refresh the Hub1/Hub2 device status (motor status, digital I/O) -- FASTER!
            performEveryLoopAuto();

            // range check the provided angle
            if( (angle > 360.0) || (angle < -360.0) ) {
                angle = getAngle();  // maintain current angle
            }

            // configure RUN_TO_POSITION drivetrain motor setpoints
            robot.setRunToPosition( driveY, distance );

            // start motion.
            maxSpeed = Range.clip(Math.abs(maxSpeed), -1.0, 1.0);
            robot.frontLeftMotor.setPower(maxSpeed);
            robot.frontRightMotor.setPower(maxSpeed);
            robot.rearLeftMotor.setPower(maxSpeed);
            robot.rearRightMotor.setPower(maxSpeed);

            // Allow movement to start before checking isBusy()
            sleep( 150 ); // 150 msec

            // keep looping while we are still active, and ALL motors are running.
            while( opModeIsActive() ) {

                // Bulk-refresh the Hub1/Hub2 device status (motor status, digital I/O) -- FASTER!
                performEveryLoopAuto();

                int frontLeftError  = Math.abs(robot.frontLeftMotorTgt - robot.frontLeftMotorPos);
                int frontRightError = Math.abs(robot.frontRightMotorTgt - robot.frontRightMotorPos);
                int rearLeftError   = Math.abs(robot.rearLeftMotorTgt - robot.rearLeftMotorPos);
                int rearRightError  = Math.abs(robot.rearRightMotorTgt - robot.rearRightMotorPos);
                int avgError = (frontLeftError + frontRightError + rearLeftError + rearRightError) / 4;

                // 19.2:1 is 537 counts/rotation (18.85" distance).  1/2" tolerance = 14.24 counts
                reachedTarget = ((frontLeftError < posTol) && (frontRightError < posTol) &&
                                 (rearLeftError  < posTol) && (rearRightError  < posTol) );
//              reachedTarget = !robot.frontLeftMotor.isBusy() && !robot.frontRightMotor.isBusy() &&
//                              !robot.rearLeftMotor.isBusy() && !robot.rearRightMotor.isBusy();
                if (reachedTarget) break;

                // update range sensor data
//              robot.updateRangeL();
//              robot.updateRangeR();

                // reduce motor speed as we get close so we don't overshoot
                if (avgError < 75) {
                    curSpeed = 0.15;
                } else if (avgError < 300) {
                    curSpeed = 0.75 * maxSpeed;
                }
                else {
                    curSpeed = maxSpeed;
                }

                // adjust relative speed based on heading error.
                error = getError(angle);
                steer = getSteer(error, P_DRIVE_COEFF);

                // if driving in reverse, the motor correction also needs to be reversed
                if (distance < 0)
                    steer *= -1.0;

                leftSpeed  = curSpeed - steer;
                rightSpeed = curSpeed + steer;

                // Normalize speeds if any one exceeds +/- 1.0;
                max = Math.max(Math.abs(leftSpeed), Math.abs(rightSpeed));
                if (max > 1.0)
                {
                    leftSpeed /= max;
                    rightSpeed /= max;
                }

                robot.frontLeftMotor.setPower(leftSpeed);
                robot.frontRightMotor.setPower(rightSpeed);
                robot.rearLeftMotor.setPower(leftSpeed);
                robot.rearRightMotor.setPower(rightSpeed);

                loopCount++; // still working, or stale data?

                // Display drive status for the driver.
                if( false ) {
                    telemetry.addData("loopCount", "%d", loopCount );
                    telemetry.addData("Err/St", "%5.1f/%5.3f", error, steer);
                    telemetry.addData("Target F", "%7d:%7d", robot.frontLeftMotorTgt, robot.frontRightMotorTgt);
                    telemetry.addData("Target R", "%7d:%7d", robot.rearLeftMotorTgt, robot.rearRightMotorTgt);
                    telemetry.addData("Error F", "%7d:%7d", frontLeftError, frontRightError);
                    telemetry.addData("Error R", "%7d:%7d", rearLeftError, rearRightError);
                    telemetry.addData("Speed", "%5.3f:%5.3f", leftSpeed, rightSpeed);
                    telemetry.update();
                }
            } // opModeIsActive

            if( driveType == DRIVE_TO ) {
                // Stop all motion
                robot.driveTrainMotorsZero();
            }

            // Turn off RUN_TO_POSITION
//          sleep( 100 ); // 100 msec delay before changing modes
            robot.frontLeftMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            robot.frontRightMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            robot.rearLeftMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            robot.rearRightMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        } // opModeIsActive()
    } // gyroDrive()

    //============================ ODOMETRY-BASED NAVIGATION FUNCTIONS ============================
    public void driveToPosition(double xTarget, double yTarget, double angleTarget,
                                double speedMax, double turnMax, int driveType) {
        // Loop until we get to destination.
        performEveryLoopAuto();
        while(!driveToXY( xTarget, yTarget, angleTarget,
                speedMax, driveType)
                && opModeIsActive()) {
            performEveryLoopAuto();
            if( false ) {
                telemetry.addData("Drive", "x=%.1f, y=%.1f, %.1f deg",
                        robotGlobalXCoordinatePosition, robotGlobalYCoordinatePosition, Math.toDegrees(robotOrientationRadians));
                telemetry.update();
            }
        }

        // Fix the angle if we didn't reach angle in the drive
        if(driveType == DRIVE_TO) {
            rotateToAngle(angleTarget, turnMax);
        }
    }

    /*---------------------------------------------------------------------------------*/
    /**
     * @param angleTarget  - The angle the robot should try to face when reaching destination.
     * @param turnMax - Highest value to use for turn speed.
     */
    public void rotateToAngle(double angleTarget,
                              double turnMax) {
        // Move the robot away from the wall.
        performEveryLoopAuto();
        rotateToAngle(angleTarget, true);
        // Loop until we get to destination.
        performEveryLoopAuto();
        while(!rotateToAngle(angleTarget, false) && opModeIsActive()) {
            performEveryLoopAuto();
        }
    }

    /*---------------------------------------------------------------------------------*/
    public void herdForwardQuickly(double yTarget, double xTarget, double angleTarget, double speedMax ) {
        double errorMultiplier = 0.04;
        double speedMin = MIN_DRIVE_MAGNITUDE;
        double allowedError = 1.5;
        performEveryLoopAuto();
        // Loop until we get to destination.
        while(!driveToXY(yTarget, xTarget, angleTarget, speedMin, speedMax, errorMultiplier, allowedError, DRIVE_TO)
                && opModeIsActive()) {
            performEveryLoopAuto();
        }
    } // herdForwardQuickly

    /*---------------------------------------------------------------------------------*/
    /**
     * @param angleTarget  - The angle the robot should try to face when reaching destination.
     * @param resetDriveAngle - When we start a new drive, need to reset the starting drive angle.
     * @return - Boolean true we have reached destination, false we have not
     */
    protected double lastDriveAngle;
    protected boolean rotateToAngle(double angleTarget, boolean resetDriveAngle) {
        boolean reachedDestination = false;
        double xMovement, yMovement, turnMovement;
        double errorMultiplier = 0.016;
        double turnMin = MIN_SPIN_RATE;
        double deltaAngle = AngleWrapRadians(toRadians(angleTarget) - robotOrientationRadians);
        double turnSpeed = Math.toDegrees(deltaAngle) * errorMultiplier;

        // This should be set on the first call to start us on a new path.
        if(resetDriveAngle) {
            lastDriveAngle = deltaAngle;
        }

        // We are done if we are within 2.0 degrees
        if(Math.abs(Math.toDegrees(deltaAngle)) < 2.0) {
            // We have reached our destination if the angle is close enough
            robot.stopMotion();
            reachedDestination = true;
            // We are done when we flip signs.
        } else if(lastDriveAngle < 0) {
            // We have reached our destination if the delta angle sign flips from last reading
            if(deltaAngle >= 0) {
                robot.stopMotion();
                reachedDestination = true;
            } else {
                // We still have some turning to do.
                xMovement = 0;
                yMovement = 0;
                if(turnSpeed > -turnMin) {
                    turnSpeed = -turnMin;
                }
                turnMovement = turnSpeed;
                ApplyMovement(yMovement, xMovement, turnMovement);
            }
        } else {
            // We have reached our destination if the delta angle sign flips
            if(deltaAngle <= 0) {
                robot.stopMotion();
                reachedDestination = true;
            } else {
                // We still have some turning to do.
                xMovement = 0;
                yMovement = 0;
                if(turnSpeed < turnMin) {
                    turnSpeed = turnMin;
                }
                turnMovement = turnSpeed;
                ApplyMovement(yMovement, xMovement, turnMovement);
            }
        }
        lastDriveAngle = deltaAngle;

        return reachedDestination;
    }

/**
 * Drives the robot to a field-centric (X, Y) position while facing a desired angle.
 * 
 * @param xTarget         - The X field coordinate to go to (forward is +X)
 * @param yTarget         - The Y field coordinate to go to (left is +Y)
 * @param angleTarget     - The angle [deg] robot should face at destination (CCW positive)
 * @param speedMin        - Minimum speed that allows movement
 * @param speedMax        - Maximum speed to drive
 * @param errorMultiplier - Proportional gain for slowing down as we approach target
 * @param errorAllowed    - Distance error (inches) considered "reached"
 * @param driveType       - Use DRIVE_THRU for waypoints you want to pass through without stopping
 * @return                - true when target is reached (within errorAllowed)
 */
protected boolean driveToXY(double xTarget, double yTarget, double angleTarget, double speedMin,
                            double speedMax, double errorMultiplier, double errorAllowed,
                            int driveType) {
    boolean reachedDestination = false;

    double xWorld = robotGlobalXCoordinatePosition;  // inches
    double yWorld = robotGlobalYCoordinatePosition;  // inches

    double deltaX = xTarget - xWorld;
    double deltaY = yTarget - yWorld;

    // Angle from robot to target point in world frame (0deg = +X forward, 90deg = +Y left)
    double driveAngle = Math.atan2(deltaY, deltaX);

    // Desired robot orientation at target (converted to radians)
    double deltaAngle = AngleWrapRadians(Math.toRadians(angleTarget) - robotOrientationRadians);

    double magnitude = Math.hypot(deltaX, deltaY);

    // Proportional turning speed
    double turnSpeed = Math.toDegrees(deltaAngle) * errorMultiplier;

    // Convert world-space drive direction to robot-relative angle
    double robotDriveAngle = AngleWrapRadians(driveAngle - robotOrientationRadians);

    // === SPEED CALCULATION ===
    double driveSpeed;
    // This will allow us to do multi-point routes without huge slowdowns.
    // Such use cases will be changing angles, or triggering activities at
    // certain points.
    if (driveType != DRIVE_THRU) {
        driveSpeed = magnitude * errorMultiplier; // slow down as we get closer
    } else {
        driveSpeed = speedMax; // full speed for drive-through waypoints
    }

    // Clamp driveSpeed between min and max
    driveSpeed = Math.max(speedMin, Math.min(speedMax, driveSpeed));

    double xMovement, yMovement, turnMovement;
    // Check if we passed through our point

    if (magnitude <= errorAllowed) {
        reachedDestination = true;

        if (driveType != DRIVE_THRU) {
            robot.stopMotion();
            return true;
        } else {
            // Already at point but it's a drive-through, so keep moving in the direction we were going
            xMovement = driveSpeed * Math.cos(robotDriveAngle);
            yMovement = driveSpeed * Math.sin(robotDriveAngle); // left strafe is positive Y
            turnMovement = turnSpeed;
        }
    } else {
        // Normal case: drive toward the point
        xMovement = driveSpeed * Math.cos(robotDriveAngle);  // FWD/BACK +X = forward
        yMovement = driveSpeed * Math.sin(robotDriveAngle);  // STRAFE:  +Y = left
        turnMovement = turnSpeed;
    }

    ApplyMovement(yMovement, xMovement, turnMovement);

    // Optional debug telemetry (keep or remove as needed)
    boolean ODOMETRY_DEBUG = false;
    if (ODOMETRY_DEBUG) {
        sleep(250);                   // allow 0.25 seconds of progress (from prior loop)...
        robot.driveTrainMotorsZero(); // then stop and observe
        telemetry.addData("World X (inches)", "%.2f", xWorld);
        telemetry.addData("World Y (inches)", "%.2f", yWorld);
        telemetry.addData("Orientation (deg)", "%.2f", Math.toDegrees(robotOrientationRadians));
        telemetry.addData("Distance to target", "%.2f in", magnitude);
        telemetry.addData("Drive angle (world)", "%.4f deg", Math.toDegrees(driveAngle));
        telemetry.addData("deltaAngleToPoint", "%.4f deg", Math.toDegrees(deltaAngle));
        telemetry.addData("relative_x_to_point", "%.2f in", deltaX);
        telemetry.addData("relative_y_to_point", "%.2f in", deltaY);
        //telemetry.addData("robot_radian_err", "%.4f deg", Math.toDegrees(robot_radian_err));
        telemetry.addData("movement_x_power", "%.3f", xMovement);
        telemetry.addData("movement_y_power", "%.3f", yMovement);
        telemetry.addData("rotation_power", "%.3f", turnMovement);
        telemetry.update();
        sleep(5000);   // so we can read the output above
    } // ODOMETRY_DEBUG

    return reachedDestination;
}

    /**
     * @param yTarget     - The Y field coordinate to go to.
     * @param xTarget     - The X field coordinate to go to.
     * @param angleTarget - The angle the robot should try to face when reaching destination in degrees.
     * @param speedMax    - Sets the speed when we are driving through the point.
     * @param driveType   - Slows the robot down to stop at destination coordinate.
     * @return - Boolean true we have reached destination, false we have not
     */
    protected boolean driveToXY(double xTarget, double yTarget, double angleTarget,
                                double speedMax, int driveType) {

        // Convert from cm to inches
        double errorMultiplier = 0.033;  // ramp down from 100% starting at 30" from target
        double speedMin = MIN_DRIVE_MAGNITUDE;
        double allowedError = (driveType == DRIVE_THRU) ? 2.50 : GLOBAL_DRIVE_TOLERANCE;

        return (driveToXY(xTarget, yTarget, angleTarget, speedMin, speedMax, errorMultiplier,
                allowedError, driveType));
    }

    // Odometry updates
    private long lastUpdateTime = 0;

    /**converts xMovement, movement_x, movement_turn into motor powers */
    public void ApplyMovement(double yMovement, double xMovement, double turnMovement) {
        long currTime = SystemClock.uptimeMillis();
        if(currTime - lastUpdateTime < 16){
            return;
        }
        lastUpdateTime = currTime;

        double frontRight = xMovement + yMovement + turnMovement;
        double frontLeft  = xMovement - yMovement - turnMovement;
        double backRight  = xMovement - yMovement + turnMovement;
        double backLeft   = xMovement + yMovement - turnMovement;

        //find the maximum of the powers
        double maxRawPower = Math.abs(frontLeft);
        if(Math.abs(backLeft) > maxRawPower){ maxRawPower = Math.abs(backLeft);}
        if(Math.abs(backRight) > maxRawPower){ maxRawPower = Math.abs(backRight);}
        if(Math.abs(frontRight) > maxRawPower){ maxRawPower = Math.abs(frontRight);}

        //if the maximum is greater than 1, scale all the powers down to preserve the shape
        double scaleDownAmount = 1.0;
        if(maxRawPower > 1.0){
            //when max power is multiplied by this ratio, it will be 1.0, and others less
            scaleDownAmount = 1.0/maxRawPower;
        }
        frontLeft *= scaleDownAmount;
        backLeft *= scaleDownAmount;
        backRight *= scaleDownAmount;
        frontRight *= scaleDownAmount;

        //now we can set the powers ONLY IF THEY HAVE CHANGED TO AVOID SPAMMING USB COMMUNICATIONS
        robot.driveTrainMotors(frontLeft, frontRight, backLeft, backRight);
    }

    /*--------------------------------------------------------------------------------------------*/

    /**
     * Ensure angle is in the range of -PI to +PI (-180 to +180 deg)
     * @param angleRadians
     * @return
     */
    public double AngleWrapRadians( double angleRadians ) {
        while( angleRadians < -Math.PI ) {
            angleRadians += 2.0*Math.PI;
        }
        while( angleRadians > Math.PI ){
            angleRadians -= 2.0*Math.PI;
        }
        return angleRadians;
    }

    /**
     * Ensure angle is in the range of -180 to +180 deg (-PI to +PI)
     * @param angleDegrees
     * @return
     */
    public double AngleWrapDegrees( double angleDegrees ){
        while( angleDegrees < -180 ) {
            angleDegrees += 360.0;
        }
        while( angleDegrees > 180 ){
            angleDegrees -= 360.0;
        }
        return angleDegrees;
    } // AngleWrapDegrees

    /*--------------------------------------------------------------------------------------------*/
    // TEST CODE: Verify gyro/encoder-based motion functions against a tape measure
    public void testGyroDrive() {
        double startAngle;
        gyroDrive(DRIVE_SPEED_20, DRIVE_Y, 12.0, 999.9, DRIVE_THRU ); // Drive FWD 12" along current heading
        gyroDrive(DRIVE_SPEED_20, DRIVE_X, 12.0, 999.9, DRIVE_TO  ); // Strafe RIGHT 12" along current heading
        // What is our starting angle?
        startAngle = getAngle();
        gyroTurn(TURN_SPEED_20, (startAngle + 45) );   // Turn CW 45 degrees
    } // testGyroDrive

    /*--------------------------------------------------------------------------------------------*/
    // TEST CODE: Verify odometry-based motion functions against a tape measure
    public void testOdometryDrive() {
        double driveTime;
        telemetry.addData("Target", "x=24.0, y=0.0f, 0.00 deg (50%)");
        // reset our timer and drive forward 24"
        autonomousTimer.reset();
        driveToPosition(24.0, 0.0, 0.0, DRIVE_SPEED_50, TURN_SPEED_40, DRIVE_TO);
        driveTime = autonomousTimer.milliseconds() / 1000.0;
        performEveryLoopAuto();  // ensure our odometry is updated
        telemetry.addData("Odometry", "x=%.2f, y=%.2f, %.2f deg", robotGlobalXCoordinatePosition, robotGlobalYCoordinatePosition, Math.toDegrees(robotOrientationRadians));
        telemetry.addData("Drive Time", "%.3f sec", driveTime);
        telemetry.update();
        sleep(3000);

        telemetry.addData("Target", "x=24.0, y=24.0f, 0.00 deg (50%)");
        // reset our timer and drive left 24"
        autonomousTimer.reset();
        driveToPosition(24.0, 24.0, 0.0, DRIVE_SPEED_50, TURN_SPEED_40, DRIVE_TO);
        driveTime = autonomousTimer.milliseconds() / 1000.0;
        performEveryLoopAuto();  // ensure our odometry is updated
        telemetry.addData("Odometry", "x=%.2f, y=%.2f, %.2f deg", robotGlobalXCoordinatePosition, robotGlobalYCoordinatePosition, Math.toDegrees(robotOrientationRadians));
        telemetry.addData("Drive Time", "%.3f sec", driveTime);
        telemetry.update();
        sleep(3000);

        telemetry.addData("Target", "x=24.0, y=24.0f, 90 deg (50%)");
        // reset our timer and rotate 90deg
        autonomousTimer.reset();
        driveToPosition(24.0, 24.0, 90.0, DRIVE_SPEED_50, TURN_SPEED_50, DRIVE_TO);
        driveTime = autonomousTimer.milliseconds() / 1000.0;
        performEveryLoopAuto();  // ensure our odometry is updated
        telemetry.addData("Odometry", "x=%.2f, y=%.2f, %.2f deg", robotGlobalXCoordinatePosition, robotGlobalYCoordinatePosition, Math.toDegrees(robotOrientationRadians));
        telemetry.addData("Drive Time", "%.3f sec", driveTime);
        telemetry.update();
        sleep(24000);
    } // testOdometryDrive

    /*--------------------------------------------------------------------------------------------*/
    /* TEST CODE: Find center of the field for odometry                                           */
    /* This routine is used to confirm the correct starting field positions (x,y,angle) have      */
    /* been defined.  It assumes the center of the field is <0,0> and that starting against one   */
    /* wall and driving to the other side should result in a position against the opposite wall.  */
    /* Be sure to call  robot.resetGlobalCoordinatePosition() before calling this routine.        */
    /*--------------------------------------------------------------------------------------------*/
    public void testFindFieldCenter( int start_position ) {
        // a) drive from the starting position to the center of the field
        // b) rotate 180 degrees
        // c) back toward the wall quickly
        // d) back slowly to the final position
        switch( start_position ) {
            case 1: // red 1st
                break;
            case 2: // red 2nd
                break;
            case 3: // blue 1st
                break;
            case 4: // blue 2nd
                driveToPosition(0.0, 0.0, 0.0, DRIVE_SPEED_50, TURN_SPEED_15, DRIVE_THRU);
                driveToPosition(0.0, 0.0, 180.0, DRIVE_SPEED_50, TURN_SPEED_40, DRIVE_THRU);
                driveToPosition(50.0, 2.0, 180.0, DRIVE_SPEED_50, TURN_SPEED_40, DRIVE_THRU);
                driveToPosition(62.0, 6.2, 180.0, DRIVE_SPEED_10, TURN_SPEED_15, DRIVE_TO);
                break;
            default:
                break;
        } // switch
        // pause here, displaying current odometry position, to assess the outcome
        // (we do this because odometry navigation has tolernaces, so we won't end at the exact commanded position)
        for(int i=0;i<40;i++){
            performEveryLoopAuto();  // ensure our odometry is updated during the pause
            telemetry.addData("Odometry", "x=%.2f, y=%.2f, %.2f deg", robotGlobalXCoordinatePosition, robotGlobalYCoordinatePosition, Math.toDegrees(robotOrientationRadians));
            telemetry.update();
            sleep(500);
        }
    } // testFindFieldCenter

} // AutonomousBase
