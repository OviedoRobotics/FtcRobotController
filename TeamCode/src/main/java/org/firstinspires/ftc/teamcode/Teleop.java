/* FTC Team 7572 - Version 1.0 (09/05/2025)
*/
package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.Gamepad;

/**
 * TeleOp for the 2026-2027 FTC BIOBUZZ Season
 */
//@Disabled
public abstract class Teleop extends LinearOpMode {
    double  yTranslation, xTranslation, rotation;                  /* Driver control inputs */
    double  rearLeft, rearRight, frontLeft, frontRight, maxPower;  /* Motor power levels */
    boolean backwardDriveControl = false; // drive controls backward (other end of robot becomes "FRONT")
    boolean controlMultSegLinear = true;

    public static final double DEFAULT_SHOOTER_VELOCITY = 1370.0;
    double  shooterVelocity = DEFAULT_SHOOTER_VELOCITY; // shooting default. scale for location.
    double  autoAimVelocityTrim = 0.0;  // driver bumper adjustment while auto-aim is enabled
    double  odoShootDistance = 0.0;
    double  odoShootAngleDeg = 0.0;

    // Auto-aim angle correction [degrees]. The tuned autonomous shots are all 5-8 deg more negative
    // than the computed angle to the target. TODO: refine on the field
    public static final double AUTO_AIM_ANGLE_BIAS_DEG = -6.0;

    // Shooting target coordinates [inches] (easily configurable here)
    public static final double TARGET_X_AUDIENCE      =  18.0;
    public static final double TARGET_X_SCORING_TABLE = -18.0;
    public static final double TARGET_Y_BLUE          =  12.0;
    public static final double TARGET_Y_RED           = -12.0;
    boolean isAutoShooterAngleGood = false; // false if the robot facing too far away from the target
    boolean isAutoShooterSpeedGood = false; // is shooter motor up to target speed

    // Correct the auto-aim angle for robot motion? Leave OFF until stationary shots are accurate.
    // The correction is always shown in telemetry ("Motion lead") so it can be checked first.
    public static final boolean AUTO_AIM_LEAD_ENABLED = false;
    double  odoShootLeadDeg = 0.0;

    boolean autoAimEnabled         = false; // wait until we move to avoid early PLAY button movement penalty
    double MIN_SHOOT_DISTANCE_INCHES = 33; // minimum distance [inches] required to shoot (closest tuned auto shot)
    boolean targetAudienceCell = false;    // which hive cell to aim at (see updateTargetCell)

    boolean leftTriggerPressNow   = false;
    boolean leftTriggerPressLast  = false;
    boolean rightTriggerPressNow  = false;
    boolean rightTriggerPressLast = false;

    boolean blueAlliance;   // set in the Blue/Red
    boolean farAlliance;    //
    int     aprilTagGoal;

    final int DRIVER_MODE_SINGLE_WHEEL = 1;
    final int DRIVER_MODE_STANDARD     = 2;
    final int DRIVER_MODE_DRV_CENTRIC  = 3;
    int       driverMode               = DRIVER_MODE_STANDARD;
    double    driverAngle              = 0.0;  /* for DRIVER_MODE_DRV_CENTRIC */
    boolean   wasAuto1;

    boolean enableOdometry   = true;
    boolean intakeMotorOnFwd = false;
    boolean intakeMotorOnRev = false;
    boolean shooterMotorsOn  = false;

    Gamepad.RumbleEffect tooCloseRumbleLR;    // Too close to shoot!
    Gamepad.RumbleEffect spindexerRumbleL;    // Can't spin further LEFT!
    Gamepad.RumbleEffect spindexerRumbleR;    // Can't spin further RIGHT!
    Gamepad.RumbleEffect odoUpdateRumble;

    long      nanoTimeCurr=0, nanoTimePrev=0;
    double    cycleTimeElapsed, cycleTimeHz;

    double    targetAngleDegrees = 0.0; // should equate tp the TURRETP_SERVO_INIT in degrees!

    /* Declare OpMode members. */
    HardwareBuzzBot robot = new HardwareBuzzBot();
    // sets unique behavior based on alliance
    public abstract void setAllianceSpecificBehavior();

    @Override
    public void runOpMode() throws InterruptedException {

        telemetry.addData("State", "Initializing (please wait)");
        telemetry.update();

        tooCloseRumbleLR = new Gamepad.RumbleEffect.Builder()
                .addStep(1.0, 1.0, 300)  //  Rumble BOTH motor 100% for 300 mSec
                .addStep(0.0, 0.0, 250)  //  Pause for 250 mSec
                .addStep(1.0, 1.0, 300)  //  Rumble BOTH motor 100% for 300 mSec
                .build();

        spindexerRumbleL = new Gamepad.RumbleEffect.Builder()
                .addStep(1.0, 0.0, 250)  //  Rumble LEFT motor 100% for 250 mSec
                .build();

        spindexerRumbleR = new Gamepad.RumbleEffect.Builder()
                .addStep(0.0, 1.0, 250)  //  Rumble RIGHT motor 100% for 250 mSec
                .build();

        odoUpdateRumble = new Gamepad.RumbleEffect.Builder()
                .addStep(1.0, 0.0, 250)  //  Rumble LEFT motor 100% for 250 mSec
                .addStep(0.0, 1.0, 250)  //  Rumble RIGHT motor 100% for 250 mSec
                .build();
                
        // Initialize robot hardware (not autonomous mode)
        robot.init(hardwareMap,false);
        // Limelight stays OFF in teleop (unreliable when other robots block it).
        // Stop it here in case autonomous ended without doing so.
        robot.limelightStop();
        // Establish whether this is the RED or BLUE alliance
        setAllianceSpecificBehavior();

        // Initialize driver centric angle based on the alliance color
        driverMode  = DRIVER_MODE_DRV_CENTRIC;
        wasAuto1 = (boolean) blackboard.getOrDefault("AUTO_WAS_1", true);
        if(wasAuto1) {
            driverAngle = (blueAlliance) ? +90.0 : -90.0;  // assumes auto ended from BLUE1 or RED1
        } else { // both near autonomous start with robot facing toward driver
            driverAngle = 0.0;                            // assumes auto ended from BLUE2 or RED2
        }
        // Wait for the game to start (driver presses PLAY)
        while (!isStarted()) {
            // Send telemetry message to signify robot waiting;
            telemetry.addData("State", "Ready");
            telemetry.addLine("Press X (cross) to reset encoders");
            telemetry.addLine("(to run Teleop without Auto first)");
            // Bulk-refresh the hub data and updates our state machines (spindexer!)
            performEveryLoopTeleop();
            telemetry.addData("Pinpoint","x=%.2f y=%.2f  %.2f deg (odom)",
                    robot.robotGlobalXCoordinatePosition, robot.robotGlobalYCoordinatePosition, robot.robotOrientationDegrees );
            telemetry.addData(" "," %.2f in/sec %.2f in/sec %.2f deg/sec",
                    robot.robotGlobalXvelocity, robot.robotGlobalYvelocity, robot.robotAngleVelocity );
            telemetry.update();
            // Normally autonomous resets encoders/odometry.  Do we need to for teleop??
            if( gamepad1.crossWasPressed() ) {
                robot.resetEncoders();
                robot.resetGlobalCoordinatePosition( 0.0, 0.0, 0.0 );
            }
            // Pause briefly before looping
            idle();
        } // !isStarted

        // Start with the closer hive cell (updateTargetCell changes it as we drive)
        targetAudienceCell = (robot.robotGlobalXCoordinatePosition > 0);

        // run until the end of the match (driver presses STOP)
        while (opModeIsActive())
        {
            // Bulk-refresh the hub data and updates our state machines
            performEveryLoopTeleop();

            // Check for an OFF-to-ON toggle of the gamepad1 TRIANGLE button (toggles SINGLE-MOTOR drive control)
//          if( gamepad1.triangleWasPressed())
//          {
//              driverMode = DRIVER_MODE_SINGLE_WHEEL; // allow control of individual drive motors
//          }

            // Check for an OFF-to-ON toggle of the gamepad1 SQUARE button (toggles DRIVER-CENTRIC drive control)
            if( gamepad1.squareWasPressed() )
            {
                driverMode = DRIVER_MODE_DRV_CENTRIC;
            }

            // Check for an OFF-to-ON toggle of the gamepad1 CIRCLE button (toggles STANDARD/BACKWARD drive control)
            if( gamepad1.circleWasPressed() )
            {
                // If currently in DRIVER-CENTRIC mode, switch to STANDARD (robot-centric) mode
                if( driverMode != DRIVER_MODE_STANDARD ) {
                    driverMode = DRIVER_MODE_STANDARD;
                    backwardDriveControl = false;  // start with phone-end as front of robot
                }
                // Already in STANDARD mode; Just toggle forward/backward mode
                else {
                    backwardDriveControl = !backwardDriveControl; // reverses which end of robot is "FRONT"
                }
            }

            telemetry.addData("cross","Toggle Intake");
//          telemetry.addData("circle","Robot-centric (fwd/back modes)");
//          telemetry.addData("square","Driver-centric (set joystick!)");
//          telemetry.addData("d-pad","Fine control 15%)");

            if( processDpadDriveMode() == false ) {
                // Control based on joystick; report the sensed values
//              telemetry.addData("Joystick1", "x=%.3f, y=%.3f spin=%.3f",
//                      gamepad1.left_stick_x, -gamepad1.left_stick_y, gamepad1.right_stick_x );
//              telemetry.addData("Joystick2", "pan=%.3f, tilt=%.3f extend=%.3f",
//                      gamepad2.left_stick_x, -gamepad2.left_stick_y, gamepad2.right_stick_y );
                switch( driverMode ) {
                    case DRIVER_MODE_SINGLE_WHEEL :
                       telemetry.addData("Driver Mode", "SINGLE-WHEEL (tri)" );
                       processSingleWheelControl();
                       break;
                    case DRIVER_MODE_STANDARD :
                        telemetry.addData("Driver Mode", "STD-%s (cir)",
                                (backwardDriveControl)? "BACKWARD":"FORWARD" );
                        processStandardDriveMode();
                        break;
                    case DRIVER_MODE_DRV_CENTRIC :
                        telemetry.addData("Driver Mode", "DRIVER-CENTRIC (sq)" );
                        processDriverCentricDriveMode();
                        break;
                    default :
                        // should never happen; reset to standard drive mode
                        driverMode = DRIVER_MODE_STANDARD;
                        break;
                } // switch()
            } // processDpadDriveMode

            processCollectorTransporter();
            processFlowerBar();
            processShooter();
            processInjector();
            processTurretAutoAim();

            // do we need to reset our field position? (last resort)
            if( gamepad1.shareWasPressed() ) {
                autoAimEnabled = false;  // don't rotate turret in the corner!!
                robot.turretPanglelOffset = 0.0;  // clear first, since setTurretAngleP() applies it
                robot.setTurretAngleP(0.0);
                if( blueAlliance ) {
                    robot.resetGlobalCoordinatePosition( 64.20, 62.85, 180.00 );
                } else {
                    robot.resetGlobalCoordinatePosition( -62.90, -61.70, 0.0 );
                }
            } // share

            // Compute current cycle time
            nanoTimePrev = nanoTimeCurr;
            nanoTimeCurr = System.nanoTime();
            cycleTimeElapsed = (nanoTimeCurr - nanoTimePrev)/ 1000000.0;   // msec
            cycleTimeHz =  1000.0 / cycleTimeElapsed;

            // Update telemetry data
            telemetry.addData("Pinpoint","x=%.2f y=%.2f  %.2f deg (odom)",
                    robot.robotGlobalXCoordinatePosition, robot.robotGlobalYCoordinatePosition, robot.robotOrientationDegrees );
            telemetry.addData(" "," %.2f in/sec %.2f in/sec %.2f deg/sec",
                    robot.robotGlobalXvelocity, robot.robotGlobalYvelocity, robot.robotAngleVelocity );
            telemetry.addData("Motion lead", "%.1f deg (%s)", odoShootLeadDeg, (AUTO_AIM_LEAD_ENABLED)? "ON":"off" );

            telemetry.addLine("POLLEN TURRET");
            telemetry.addData(" Set/Cur/Angle", "%.3f  %.3f  %.3f deg",
                                robot.turretPservoSet, robot.turretPservoCur, robot.turretPservoAng );
            telemetry.addData(" Flywheel Set/Cur", "%.0f  %.0f ticks/sec", robot.shooterTargetVel, robot.shooterMotorPVel );

            telemetry.addLine("NECTAR TURRET");
            telemetry.addData(" Set/Cur/Angle", "%.3f  %.3f  %.3f deg",
                                robot.turretNservoSet, robot.turretNservoCur, robot.turretNservoAng );
 //          telemetry.addData(" Flywheel Speed", "%.1f deg", shooterVelocity );

            telemetry.addData("Auto-aim", "%.1f in  %.1f deg", odoShootDistance, odoShootAngleDeg );
            telemetry.addData("autoAimEnabled", autoAimEnabled );
            telemetry.addData("Target Cell", "%s", (targetAudienceCell)? "AUDIENCE":"SCORING TABLE" );
            telemetry.addData("CycleTime", "%.1f msec (%.1f Hz)", cycleTimeElapsed, cycleTimeHz);
            telemetry.update();

            // Pause for metronome tick.  40 mS each cycle = update 25 times a second.
//          robot.waitForTick(40);
        } // opModeIsActive

    } // runOpMode

    /*---------------------------------------------------------------------------------*/
    void performEveryLoopTeleop() {
        robot.readBulkData();
/*      isAutoShooterSpeedGood = robot.shooterMotorsReady;
        robot.processSpindexerMovement();
        robot.processInjectionStateMachine();
        robot.processTripleShotStateMachine();
        robot.processColorShootStateMachine();
        robot.processColorDetection();
        robot.autoSpindexTeleopIfAppropriate();

 */
        if( enableOdometry ) {
            robot.updatePinpointFieldPosition();
        } // enableOdometry
    } // performEveryLoopTeleop

    /*---------------------------------------------------------------------------------*/
    /*  TELE-OP: Mecanum-wheel drive control using Dpad (slow/fine-adjustment mode)    */
    /*---------------------------------------------------------------------------------*/
    boolean processDpadDriveMode() {
        double fineControlSpeed = 0.15;
        boolean dPadMode = true;
        // Only process 1 Dpad button at a time
        if( gamepad1.dpad_up ) {
            telemetry.addData("Dpad","FORWARD");
            frontLeft  = fineControlSpeed;
            frontRight = fineControlSpeed;
            rearLeft   = fineControlSpeed;
            rearRight  = fineControlSpeed;
        }
        else if( gamepad1.dpad_down ) {
            telemetry.addData("Dpad","BACKWARD");
            frontLeft  = -fineControlSpeed;
            frontRight = -fineControlSpeed;
            rearLeft   = -fineControlSpeed;
            rearRight  = -fineControlSpeed;
        }
        else if( gamepad1.dpad_left ) {
            telemetry.addData("Dpad","LEFT");
            frontLeft  = -fineControlSpeed;
            frontRight =  fineControlSpeed;
            rearLeft   =  fineControlSpeed;
            rearRight  = -fineControlSpeed;
        }
        else if( gamepad1.dpad_right ) {
            telemetry.addData("Dpad","RIGHT");
            frontLeft  =  fineControlSpeed;
            frontRight = -fineControlSpeed;
            rearLeft   = -fineControlSpeed;
            rearRight  =  fineControlSpeed;
        }
        else {
            dPadMode = false;
        }
        if( dPadMode ) {
            robot.driveTrainMotors( frontLeft, frontRight, rearLeft, rearRight);
        }
        return dPadMode;
    } // processDpadDriveMode

    private double minThreshold( double valueIn ) {
        double valueOut;

        //========= NO/MINIMAL JOYSTICK INPUT =========
        if( Math.abs( valueIn) < 0.02 ) {
            valueOut = 0.0;
        }
        else {
            valueOut = valueIn;
        }
        return valueOut;
    } // minThreshold

    private double multSegLinearRot( double valueIn ) {
        double valueOut;

        //========= NO JOYSTICK INPUT =========
        if( Math.abs( valueIn) < 0.05 ) {
            valueOut = 0.0;
        }
        //========= POSITIVE JOYSTICK INPUTS =========
        else if( valueIn > 0.0 ) {
            if( valueIn < 0.33 ) {                      // NOTE: approx 0.06 required to **initiate** rotation
                valueOut = (0.25 * valueIn) + 0.0650;   // 0.02=0.070  0.33=0.1475
            }
            else if( valueIn < 0.60 ) {
                valueOut = (0.50 * valueIn) - 0.0175;   // 0.33=0.1475  0.60=0.2825
            }
            else if( valueIn < 0.90 ) {
                valueOut = (0.75 * valueIn) - 0.1675;   // 0.60=0.2825  0.90=0.5075
            }
            else
                valueOut = (6.00 * valueIn) - 4.8925;   // 0.90=0.5075  1.00=1.1075 (clipped!)
        }
        //========= NEGATIVE JOYSTICK INPUTS =========
        else { // valueIn < 0.0
            if( valueIn > -0.33 ) {
                valueOut = (0.25 * valueIn) - 0.0650;
            }
            else if( valueIn > -0.60 ) {
                valueOut = (0.50 * valueIn) + 0.0175;
            }
            else if( valueIn > -0.90 ) {
                valueOut = (0.75 * valueIn) + 0.1675;
            }
            else
                valueOut = (6.00 * valueIn) + 4.8925;
        }

        return valueOut/2.0;
    } // multSegLinearRot

    private double multSegLinearXY( double valueIn ) {
        double valueOut;

        //========= NO JOYSTICK INPUT =========
        if( Math.abs( valueIn) < 0.05 ) {
            valueOut = 0.0;
        }
        //========= POSITIVE JOYSTICK INPUTS =========
        else if( valueIn > 0.0 ) {
            if( valueIn < 0.50 ) {                       // NOTE: approx 0.06 required to **initiate** rotation
                valueOut = (0.25 * valueIn) + 0.040;     // 0.01=0.0425   0.50=0.1650
            }
            else if( valueIn < 0.90 ) {
                valueOut = (0.75 * valueIn) - 0.210;     // 0.50=0.1650   0.90=0.4650
            }
            else
                valueOut = (8.0 * valueIn) - 6.735;      // 0.90=0.4650   1.00=1.265 (clipped)
        }
        //========= NEGATIVE JOYSTICK INPUTS =========
        else { // valueIn < 0.0
            if( valueIn > -0.50 ) {
                valueOut = (0.25 * valueIn) - 0.040;
            }
            else if( valueIn > -0.90 ) {
                valueOut = (0.75 * valueIn) + 0.210;
            }
            else
                valueOut = (8.0 * valueIn) + 6.735;
        }

        return valueOut;
    } // multSegLinearXY

    /*---------------------------------------------------------------------------------*/
    /*  TELE-OP: Drive-motor diagnostic tool (command one wheel/motor at a time)       */
    /*---------------------------------------------------------------------------------*/
    void processSingleWheelControl() {
        // Use the motor-power variables so our telemetry updates correctly
        frontLeft  = minThreshold( gamepad1.left_stick_y  );
        frontRight = minThreshold( gamepad1.right_stick_y );
        rearLeft   = minThreshold( gamepad1.left_stick_x  );
        rearRight  = minThreshold( gamepad1.right_stick_x );

        // Update motor power settings:
        robot.driveTrainMotors( frontLeft, frontRight, rearLeft, rearRight );
    } // processSingleWheelControl

    /*---------------------------------------------------------------------------------*/
    /*  TELE-OP: Standard Mecanum-wheel drive control (no dependence on gyro!)         */
    /*---------------------------------------------------------------------------------*/
    void processStandardDriveMode() {
        // Retrieve X/Y and ROTATION joystick input
        if( controlMultSegLinear ) {  // robot centric results in 1.0 max power
            yTranslation = multSegLinearXY( -gamepad1.left_stick_y );
            xTranslation = multSegLinearXY(  gamepad1.left_stick_x );
            rotation     = multSegLinearRot( -gamepad1.right_stick_x );
        }
        else {
            yTranslation = -gamepad1.left_stick_y * 1.00;
            xTranslation = -gamepad1.left_stick_x * 1.25;
            rotation     = -gamepad1.right_stick_x * 0.50;
        }
        // If BACKWARD drive control, reverse the operator inputs
        if( backwardDriveControl ) {
            yTranslation = -yTranslation;
            xTranslation = -xTranslation;
          //rotation     = -rotation;  // clockwise/counterclockwise doesn't change
        } // backwardDriveControl
        // Normal teleop drive control:
        // - left joystick is TRANSLATE fwd/back/left/right
        // - right joystick is ROTATE clockwise/counterclockwise
        // NOTE: assumes the right motors are defined FORWARD and the
        // left motors are defined REVERSE so positive power is FORWARD.
        frontRight = yTranslation - xTranslation + rotation;
        frontLeft  = yTranslation + xTranslation - rotation;
        rearRight  = yTranslation + xTranslation + rotation;
        rearLeft   = yTranslation - xTranslation - rotation;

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
    } // processStandardDriveMode

    /*---------------------------------------------------------------------------------*/
    /*  TELE-OP: Driver-centric Mecanum-wheel drive control (depends on gyro!)         */
    /*---------------------------------------------------------------------------------*/
    void processDriverCentricDriveMode() {
        double y, x, rx;
        double botHeading;
        double effectiveHeading;

        // Retrieve X/Y and ROTATION joystick input
        y = gamepad1.left_stick_y;
        x = -gamepad1.left_stick_x;
        rx = gamepad1.right_stick_x;
        botHeading = -robot.headingIMU();  // Assume this returns degrees; negative sign may need adjustment based on IMU convention

        if (gamepad1.square) {
            // The driver presses SQUARE, then uses the left joystick to say what angle the robot
            // is aiming.  This will calculate the values as long as SQUARE is pressed, and will
            // not drive the robot using the left stick.  Once SQUARE is released, it will use the
            // final calculated angle and drive with the left stick.  Button should be released
            // before stick.  The default behavior of atan2 is 0 to -180 on Y Axis CCW, and 0 to
            // 180 CW.  This code normalizes that to 0 to 360 CCW from the Y Axis
            driverAngle = Math.toDegrees(Math.atan2(gamepad1.left_stick_x, gamepad1.left_stick_y));
            if (driverAngle < 0) {
                driverAngle += 360.0;
            }
            driverAngle -= botHeading;
            x = 0.0;
            y = 0.0;
            rx = 0.0;
        }

        // Adjust new gyro angle for the driver reference angle
        effectiveHeading = Math.toRadians(botHeading + driverAngle);

        // Rotate the movement direction counter to the bot's rotation
        double rotX = x * Math.cos(-effectiveHeading) - y * Math.sin(-effectiveHeading);
        double rotY = x * Math.sin(-effectiveHeading) + y * Math.cos(-effectiveHeading);

        // Apply strafing compensation if needed (adjust 1.1 based on empirical testing)
        rotX = rotX * 1.1;

        // Normalize the values so none exceed +/- 1.0
        double denominator = Math.max(Math.abs(rotY) + Math.abs(rotX) + Math.abs(rx), 1.0);
        double frontLeft = (rotY + rotX + rx) / denominator;
        double frontRight = (rotY - rotX - rx) / denominator;
        double rearLeft = (rotY - rotX + rx) / denominator;
        double rearRight = (rotY + rotX - rx) / denominator;

        // Update motor power settings (assuming left motors are defined as REVERSE mode in hardware,
        // or adjust signs here if necessary. If positive power to all moves forward without negation,
        // remove the negatives below.)
        robot.driveTrainMotors(frontLeft, frontRight, rearLeft, rearRight);
    } // processDriverCentricDriveMode

    /*---------------------------------------------------------------------------------*/
    void processCollectorTransporter() {
        if( gamepad2.crossWasPressed() )
        {
            if (intakeMotorOnFwd == false){
                // Turn on collector and transporter in FORWARD
                robot.intakeMotor.setPower( robot.INTAKE_FWD_COLLECT );
                robot.transportMotor.setPower( robot.TRANSPORT_COLLECT);
                intakeMotorOnFwd = true;
                intakeMotorOnRev = false;
            } else{
                // Shut OFF collector/transporter
                robot.intakeMotor.setPower(0.0);
                robot.transportMotor.setPower(0.0);
                intakeMotorOnFwd = false;
                intakeMotorOnRev = false;
            }
        } // cross
        // Do we have too many balls and need to ANTI-collect?
        if( gamepad2.squareWasPressed() )
        {
            if (intakeMotorOnRev == false){
                // Turn on collector in REVERSE
                robot.intakeMotor.setPower( robot.INTAKE_REV_REJECT );
                robot.transportMotor.setPower( robot.TRANSPORT_REV );
                intakeMotorOnFwd = false;
                intakeMotorOnRev = true;
            } else{
                // Shut OFF collector
                robot.intakeMotor.setPower(0.0);
                robot.transportMotor.setPower(0.0);
                intakeMotorOnFwd = false;
                intakeMotorOnRev = false;
            }
        } // square

        // Do we have have a ball stuck in the shooter
        if( gamepad2.right_bumper ) {
            shooterMotorsOn = false;  // so auto-aim and the injector logic don't fight the reversal
            robot.intakeMotor.setPower( robot.INTAKE_REV_REJECT );
            robot.transportMotor.setPower( robot.TRANSPORT_REV );
            robot.injectorMotorP(-1.0);
            robot.shooterMotorP.setPower( -1.0 );
        } else if( gamepad2.rightBumperWasReleased() ) {
            robot.intakeMotor.setPower( 0.0 );
            robot.transportMotor.setPower( 0.0 );
            robot.injectorMotorP(0.0 );
            robot.shooterMotorsSetVelocity( 0.0 );
        }

    } // processCollector

    /*---------------------------------------------------------------------------------*/
    void processShooter() {
        // Check for an OFF-to-ON toggle of the gamepad2 CIRCLE button (toggles SHOOTER on/off)
        if( gamepad2.circleWasPressed() )
        {
            if (shooterMotorsOn == false){
                robot.shooterMotorsSetVelocity( shooterVelocity );
                shooterMotorsOn = true;
                robot.injectorMotorP(-0.5 ); // prevent force-thru when not shooting
            } else {
                robot.shooterMotorsSetVelocity( 0.0 );
                shooterMotorsOn = false;
            }
        }
        // give driver a way to tweak shooter power
        double velocityChange = 0.0;
        if( gamepad1.rightBumperWasPressed() ) {
            velocityChange = 10.0;
        }
        else if( gamepad1.leftBumperWasPressed() ) {
            velocityChange = -10.0;
        }
        if( velocityChange != 0.0 ) {
            if( autoAimEnabled ) {
                autoAimVelocityTrim += velocityChange;  // applied in processTurretAutoAim()
            } else {
                shooterVelocity += velocityChange;
                if (shooterMotorsOn) {
                    robot.shooterMotorsSetVelocity(shooterVelocity);
                }
            }
        }
        
    } // processShooter

    /*---------------------------------------------------------------------------------*/
    // Choose which of our two hive cells to aim at, based on which end of the field we're on.
    // Each cell only opens outward (away from midfield) and we can't shoot from underneath the
    // hive, so no shot is possible in the middle zone. Keep the current target through there, and
    // switch once we're past the other cell and half the minimum shooting distance from it. That
    // leaves time to turn the turret before we're in range, but avoids aiming from right next to
    // the cell, where tiny position changes swing the angle wildly. The wide gap between the two
    // switch points stops the turret flipping back and forth.
    void updateTargetCell() {
        double otherX  = (targetAudienceCell) ? TARGET_X_SCORING_TABLE : TARGET_X_AUDIENCE;
        double targetY = blueAlliance ? TARGET_Y_BLUE : TARGET_Y_RED;
        if( robot.isOutsideCell(otherX) && (robot.getShootDistance(otherX, targetY) >= MIN_SHOOT_DISTANCE_INCHES / 2.0) ) {
            targetAudienceCell = !targetAudienceCell;
        }
    } // updateTargetCell

    /*---------------------------------------------------------------------------------*/
    void processTurretAutoAim() {
        updateTargetCell();
        double targetX = (targetAudienceCell) ? TARGET_X_AUDIENCE : TARGET_X_SCORING_TABLE;
        double targetY = blueAlliance ? TARGET_Y_BLUE : TARGET_Y_RED;

        // Compute the correction for robot motion (always, for telemetry)
        odoShootLeadDeg = robot.getShootLeadDeg(targetX, targetY);

        // Do we want to use auto-aim? (so long as the button is held...)
        if( autoAimEnabled ) {
            // now that we have the latest coordinate update, compute the auto-aim parameters
            odoShootDistance = robot.getShootDistance(targetX, targetY);
            odoShootAngleDeg = robot.getShootAngleDeg(targetX, targetY) + AUTO_AIM_ANGLE_BIAS_DEG;
            // set the turret angle and shooter power
            if( AUTO_AIM_LEAD_ENABLED ) odoShootAngleDeg += odoShootLeadDeg;
            isAutoShooterAngleGood = robot.setTurretAngleP(odoShootAngleDeg);
            if(shooterMotorsOn) {
                // No shot is possible from the closed side of the cell, so don't chase the distance there
                double shootDistance = robot.isOutsideCell(targetX)? odoShootDistance : robot.SHOT_MIN_DISTANCE;
                robot.shooterMotorsSetVelocity( robot.computeShootVelocity(shootDistance) + autoAimVelocityTrim );
            }
        } // autoAimEnabled
        else {
            // We're not going to use it to auto-aim, but still compute it for telemetry
            odoShootDistance = robot.getShootDistance(targetX, targetY);
            odoShootAngleDeg = robot.getShootAngleDeg(targetX, targetY) + AUTO_AIM_ANGLE_BIAS_DEG;
        }
        // Has something gone wrong and we want to reset to manual straight-on mode?

        if (gamepad1.crossWasPressed() ) {
            if (autoAimEnabled) {
                // reset turret to the center (0 deg) and reset shooter velocity to this year's default
                autoAimEnabled = false;
                robot.turretPanglelOffset = 0.0;
                robot.setTurretAngleP(0.0);
                autoAimVelocityTrim = 0.0;
                shooterVelocity = DEFAULT_SHOOTER_VELOCITY;
                if (shooterMotorsOn) {
                    robot.shooterMotorsSetVelocity(shooterVelocity);
                }
            } else {
                autoAimEnabled = true;
            }
        }

        // Does the driver want a manual adjustment of the auto-aim angle?
        double baseAngleDegrees = (autoAimEnabled)? odoShootAngleDeg : targetAngleDegrees;
        leftTriggerPressLast  = leftTriggerPressNow;
        leftTriggerPressNow   = (gamepad1.left_trigger > 0.25);
        rightTriggerPressLast = rightTriggerPressNow;
        rightTriggerPressNow  = (gamepad1.right_trigger > 0.25);

        if( leftTriggerPressNow && !leftTriggerPressLast  ) {
            robot.turretPanglelOffset += 3.0; // degrees
            if( robot.turretPanglelOffset > 15.0 ) robot.turretPanglelOffset = 15.0;
            robot.setTurretAngleP(baseAngleDegrees);
        } else if( rightTriggerPressNow && !rightTriggerPressLast ) {
            robot.turretPanglelOffset -= 3.0; // degrees
            if( robot.turretPanglelOffset < -15.0 ) robot.turretPanglelOffset = -15.0;
            robot.setTurretAngleP(baseAngleDegrees);
        }
    } // processTurretAutoAim

    /*---------------------------------------------------------------------------------*/
    void processInjector() {
        // Check for an OFF-to-ON toggle of the gamepad2 TRIANGLE button (toggles shooter/injector)
        if( gamepad2.triangle )  {
            robot.injectorMotorP(0.4 ); // changing this affects shooter distance!!
        } else if( shooterMotorsOn ) {
            robot.injectorMotorP(-0.5 ); // prevent force-thru by collector when not shooting
        } // triangle
    } // processInjector

    /*---------------------------------------------------------------------------------*/
    void processFlowerBar() {
        // Check for an OFF-to-ON toggle of the gamepad2 TRIANGLE button (toggles shooter/injector)
        if( gamepad1.triangleWasPressed() )
        {
            if( robot.flowerServoUp) {
                robot.flowerServo.setPosition(robot.FLOWER_SERVO_BAR_DOWN);
                robot.flowerServoUp = false;
            } else {
                robot.flowerServo.setPosition(robot.FLOWER_SERVO_BAR_UP);
                robot.flowerServoUp = true;
            }
        } // triangle
    } // processFlowerBar

} // Teleop
