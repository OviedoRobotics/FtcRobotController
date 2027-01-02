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
           // AUTONOMOUS ROUTINE:  The following methods are our main autonomous
           switch( shoot1st_program ) {
               case 1 :
//                CoordinatedThreeTip();			   
                  break;
               case 2:
//                SoloTwoTip();
                  break;
               case 3: 
                  ShootPreloadAndPark();
                  break;
               case 4:
                  OnlyPark();
                  break;
               default:
                  break;
           } // switch
           
        } // opModeIsActive

        robot.limelightStop();
        
        telemetry.addData("Program", "Complete");
        telemetry.update();

    } /* runOpMode() */

    /*--------------------------------------------------------------------------------------------*/
    /*--------------------------------------------------------------------------------------------*/
    /* Shoot 2nd Autonomous Routine #3 (shoot preloads and then park)                             */
    /*--------------------------------------------------------------------------------------------*/
    private void ShootPreloadAndPark() {
        double targetAngleDegrees = -14.0;   // shoot 2nd hive pollen preload angle
        double shooterVelocity = 1390.0;     // shoot 2nd pollen turret velocity

        // Start the autonomous timer so we know how much time is remaining when we park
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

        // Wait up to 6 sec for hive to tip, and then shoot preload balls
        for( int i=0; i<60; i++) {
            performEveryLoopAuto();
            updateAprilTagTelemetry(true );
            if( robot.blueAudienceUp ) break;
            sleep(100);
        }

        // Limelight can see the AprilTags "up" before hive is fully up.  Give it time...
        sleep( 1500 );

        // Shoot the 4 preload balls (4sec)
        robot.injectorMotorP(0.4 );
        robot.transportMotor.setPower( robot.TRANSPORT_SHOOT);
        sleep( 4000 );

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
    } // ShootPreloadAndPark

    /*--------------------------------------------------------------------------------------------*/
    /* Shoot 2nd Autonomous Routine #4 (only park)                                                */
    /*--------------------------------------------------------------------------------------------*/
    private void OnlyPark() {

        // drive forward 3" so not touching the wall when we navigate
        driveToPosition(-59.0, -6.2, 0.0, DRIVE_SPEED_40, TURN_SPEED_15, DRIVE_TO);

        // lower collector (but with flower bar still up)
        robot.flowerServo.setPosition(robot.FLOWER_SERVO_BAR_UP);

        // Do we have an additional pause before parking?
        if( waitBeforePL > 0 ) {
            sleep( waitBeforePL * 500 );
        }

       // Drive to parking area via waypoint so we can strafe into position safely
        driveToPosition(-52.2, -6.2, 0.0, DRIVE_SPEED_70, TURN_SPEED_15, DRIVE_THRU);
        driveToPosition(-46.7, -31.2, +90.0, DRIVE_SPEED_70, TURN_SPEED_60, DRIVE_THRU);
        driveToPosition(-51.6, -56.2, +90.0, DRIVE_SPEED_40, TURN_SPEED_20, DRIVE_TO);

        // ensure motors are turned off even if we run out of time
        robot.driveTrainMotorsZero();
        sleep(1000);
    } // OnlyPark

} /* AutonomousBlue2nd */
