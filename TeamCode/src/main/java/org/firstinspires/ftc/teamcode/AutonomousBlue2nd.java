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
//         testOdometryDrive();
//         testFindFieldCenter(4); // blue 2nd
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
    private void mainAutonomous() {
        // TODO: VERIFY ON FIELD that this angle scores in OUR hive. From the shooting position below,
        // -14 deg points at about (-18,-12), but Teleop and our "1st" autonomous have our hive at Y=+12
        // (see TARGET_Y_xxx). They can't both be right:
        // - -14 fits a cell at (-18,-12) well (computed -8, and our other tuned shots are also 5-8 deg
        //   more negative than computed). If it scores in our hive, recheck the Teleop targets and
        //   the "1st" autonomous.
        // - If our hive is at Y=+12, the only cell open to this side is (-18,+12), which needs about
        //   +18 deg (computed +24, less the same 6 deg).
        // Also confirm that blueAudienceUp (below) is the cell we're shooting at from here.
        double targetAngleDegrees = -14.0;   // shoot 2nd hive pollen preload angle
        double shooterVelocity = 1390.0;     // shoot 2nd pollen turret velocity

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
