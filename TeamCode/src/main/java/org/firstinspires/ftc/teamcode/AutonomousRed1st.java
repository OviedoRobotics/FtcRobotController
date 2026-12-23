/* FTC Team 7572 - Version 1.0 (11/07/2026)
 */
package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;

/**
 */
@Autonomous(name="RED Shoot 1st", group="7592", preselectTeleOp = "Teleop-Red")
//@Disabled
public class AutonomousRed1st extends AutonomousBase {

    // These constants define the desired driving/control characteristics
    // The can/should be tweaked to suite the specific robot drivetrain.
    static final boolean DRIVE_Y = true;    // Drive forward/backward
    static final boolean DRIVE_X = false;   // Drive right/left (not DRIVE_Y)

    @Override
    public void runOpMode() throws InterruptedException {

        // Initialize robot hardware (autonomous mode)
        telemetry.addData("State", "Initializing (please wait)");
        telemetry.update();
        robot.init(hardwareMap,true);
        redAlliance = true;
        runningAutonomous1 = true;
        blackboard.put("AUTO_WAS_1",true);

        robot.limelightPipelineSwitch( 0 );  // see robot.APRILTAG_PIPELINE
        robot.limelightStart();  // Start polling for data (skipping this has getLatestResult() return null results)

        // Wait for the game to start (driver presses PLAY).  While waiting, poll for options
        while (!isStarted()) {
            // Do we need to change any of the other autonomous options?
            processAutonomousInitMenu(false);  // not auto5 start position
            // Pause briefly before looping
            idle();
        } // !isStarted

        // set starting position
        robot.resetGlobalCoordinatePosition(62.2, -17.1, 180.00);

        //---------------------------------------------------------------------------------
        if( opModeIsActive() ) {  // don't call this if they hit STOP instead of RUN
//         unitTestOdometryDrive();
           // AUTONOMOUS ROUTINE:  The following method is our main autonomous.
           mainAutonomous();
        }

        robot.limelightStop();
        
        telemetry.addData("Program", "Complete");
        telemetry.update();

    } /* runOpMode() */

    /*--------------------------------------------------------------------------------------------*/
    // TEST CODE: Verify gyro/encoder-based motion functions against a tape measure
    private void testGyroDrive() {
        double startAngle;
        gyroDrive(DRIVE_SPEED_20, DRIVE_Y, 12.0, 999.9, DRIVE_THRU ); // Drive FWD 12" along current heading
        gyroDrive(DRIVE_SPEED_20, DRIVE_X, 12.0, 999.9, DRIVE_TO  ); // Strafe RIGHT 12" along current heading
        // What is our starting angle?
        startAngle = getAngle();
        gyroTurn(TURN_SPEED_20, (startAngle + 45) );   // Turn CW 45 degrees
    } // testGyroDrive

    /*--------------------------------------------------------------------------------------------*/
    // TEST CODE: Verify odometry-based motion functions against a tape measure
    private void unitTestOdometryDrive() {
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
    } // unitTestOdometryDrive

    /*--------------------------------------------------------------------------------------------*/
    /* Autonomous Shoot First (symmetric for RED or BLUE)                                         */
    /*   1 Score preloads                                                                         */
    /*   2 Collect from tick marks (1, 2)                                                         */
    /*   3 Drive back to launch zone                                                              */
    /*   4 Score collected balls                                                                  */
    /*--------------------------------------------------------------------------------------------*/
    private void mainAutonomous() {
        double targetAngleDegrees = -12.0;   // shoot 1st hive pollen preload angle
        double shooterVelocity = 1390.0;     // shoot 1st hive pollen preload angle

        // Start the autonomous timer so we know how much time is remaining when cycling samples
        autonomousTimer.reset();

        // drive forward 3" so not touching the wall when we fire up the shooter (vibration!)
        driveToPosition(59.0, -17.1, 180.0, DRIVE_SPEED_40, TURN_SPEED_15, DRIVE_TO);

        // Turn on shooter to ramp up to speed
        robot.shooterMotorsSetVelocity( shooterVelocity );
        robot.setTurretAngleP(targetAngleDegrees);

        // lower collector (it blocks the limelight view)
        robot.flowerServo.setPosition(robot.FLOWER_SERVO_BAR_UP);

        // give the flywheel 3sec to spin up
        sleep( 3000 );

        // Do we have an additional pause before shooting?
        if( waitBeforePL > 0 ) {
            sleep( waitBeforePL * 500 );
        }

        // Shoot the 4 preload balls (7sec)
        robot.injectorMotorP(0.4 );
        robot.transportMotor.setPower( robot.TRANSPORT_SHOOT);
        sleep( 7000 );

        // shut off shooter/injector
        robot.shooterMotorsSetVelocity( 0.0 );
        robot.setTurretAngleP(0.0);

        // Drive to parking area via waypoint so we can strafe into position safely
        driveToPosition(52.2, -17.1, 180.0, DRIVE_SPEED_70, TURN_SPEED_15, DRIVE_THRU);
        driveToPosition(39.4, -36.1, 90.0, DRIVE_SPEED_70, TURN_SPEED_60, DRIVE_THRU);
        driveToPosition(-7.8, -57.1, 90.0, DRIVE_SPEED_70, TURN_SPEED_20, DRIVE_THRU);
        driveToPosition(-19.8, -58.1, 90.0, DRIVE_SPEED_40, TURN_SPEED_20, DRIVE_TO);

        // ensure motors are turned off even if we run out of time
        robot.driveTrainMotorsZero();
        sleep(1000);
    } // mainAutonomous

} /* AutonomousRed1st */
