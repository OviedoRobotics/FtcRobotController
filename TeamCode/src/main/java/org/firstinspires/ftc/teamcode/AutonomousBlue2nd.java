/* FTC Team 7572 - Version 1.0 (11/07/2026)
 */
package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;

/**
 */
@Autonomous(name="BLUE Shoot 2nd", group="7592", preselectTeleOp = "Teleop-Blue")
//@Disabled
public class AutonomousBlue2nd extends AutonomousBase {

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
        redAlliance = false;
        runningAutonomous1 = false;
        blackboard.put("AUTO_WAS_1",false);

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
        robot.resetGlobalCoordinatePosition(-62.2, -6.2, 0.00);

        //---------------------------------------------------------------------------------
        if( opModeIsActive() ) {  // don't call this if they hit STOP instead of RUN
            // AUTONOMOUS ROUTINE:  The following method is our main autonomous.
            mainAutonomous();
        }

        robot.limelightStop();
        
        telemetry.addData("Program", "Complete");
        telemetry.update();

    } /* runOpMode() */

    /*--------------------------------------------------------------------------------------------*/
    /* Autonomous Shoot First (symmetric for RED or BLUE)                                         */
    /*   1 Score preloads                                                                         */
    /*   2 Collect from tick marks (1, 2)                                                         */
    /*   3 Drive back to launch zone                                                              */
    /*   4 Score collected balls                                                                  */
    /*--------------------------------------------------------------------------------------------*/
    private void mainAutonomousOdomCheck() {
        driveToPosition(0.0, 0.0, 0.0, DRIVE_SPEED_50, TURN_SPEED_15, DRIVE_THRU);
        driveToPosition(0.0, 0.0, 180.0, DRIVE_SPEED_50, TURN_SPEED_40, DRIVE_THRU);
        driveToPosition(50.0, 2.0, 180.0, DRIVE_SPEED_50, TURN_SPEED_40, DRIVE_THRU);
        driveToPosition(62.0, 6.2, 180.0, DRIVE_SPEED_10, TURN_SPEED_15, DRIVE_TO);
        for(int i=0;i<40;i++){
            performEveryLoopAuto();  // ensure our odometry is updated
            telemetry.addData("Odometry", "x=%.2f, y=%.2f, %.2f deg", robotGlobalXCoordinatePosition, robotGlobalYCoordinatePosition, Math.toDegrees(robotOrientationRadians));
            telemetry.update();
            sleep(500);
        }
    }

    private void mainAutonomous() {
        double targetAngleDegrees = -14.0;   // shoot 2nd hive pollen preload angle
        double shooterVelocity = 1390.0;     // shoot 1st hive pollen preload angle

        // Start the autonomous timer so we know how much time is remaining when cycling samples
        autonomousTimer.reset();

        // drive forward 3" so not touching the wall when we fire up the shooter (vibration!)
        driveToPosition(-59.0, -6.2, 0.0, DRIVE_SPEED_40, TURN_SPEED_15, DRIVE_TO);

        // Turn on shooter to ramp up to speed
        robot.shooterMotorsSetVelocity( shooterVelocity );
        robot.setTurretAngleP(targetAngleDegrees);

        // lower collector (it blocks the limelight view)
        robot.flowerServo.setPosition(robot.FLOWER_SERVO_BAR_UP);

        // give the flywheel 3sec to spin up
        sleep( 3000 );

        // Wait up to 10 sec for hive to tip, and then score
        for( int i=0; i<100; i++) {
            performEveryLoopAuto();
            updateAprilTagTelemetry(true );
            if( robot.blueAudienceUp ) break;
            sleep(100);
        }

        // Limelight can see the AprilTags "up" before hive is fully up.  Give it time...
        sleep( 1500 );

        // Shoot the 4 preload balls (7sec)
        robot.injectorMotorP(0.4 );
        robot.transportMotor.setPower( robot.TRANSPORT_SHOOT);
        sleep( 7000 );

        // shut off shooter/injector
        robot.shooterMotorsSetVelocity( 0.0 );
        robot.setTurretAngleP(0.0);

        // Drive to parking area via waypoint so we can strafe into position safely
        driveToPosition(-52.2, -6.2, 0.0, DRIVE_SPEED_70, TURN_SPEED_15, DRIVE_THRU);
        driveToPosition(-46.7, -31.2, +90.0, DRIVE_SPEED_70, TURN_SPEED_60, DRIVE_THRU);
        driveToPosition(-51.6, -56.2, +90.0, DRIVE_SPEED_40, TURN_SPEED_20, DRIVE_TO);

        // ensure motors are turned off even if we run out of time
        robot.driveTrainMotorsZero();
        sleep(1000);
    } // mainAutonomous

} /* AutonomousBlue2nd */
