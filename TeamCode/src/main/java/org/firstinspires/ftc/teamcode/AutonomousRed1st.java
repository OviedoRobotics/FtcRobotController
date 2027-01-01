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
//         testOdometryDrive();
//         testFindFieldCenter(1); // red 1st
           // AUTONOMOUS ROUTINE:  The following methods are our main autonomous
           switch( shoot1st_program ) {
               case 1 :
                  break;
               case 2:
                  SoloTwoTip();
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
    /* Shoot 1st Autonomous Routine #2 (shoot on both hives for a solo 2-tip)                     */
    /*--------------------------------------------------------------------------------------------*/
    private void SoloTwoTip() {
        double targetAngleDegrees1 = -12.0;   // shoot 1st hive pollen preload angle
        double targetAngleDegrees2 = -161.5;   // shoot 1st hive pollen preload angle
        double shooterVelocity1 = 1390.0;     // shoot 1st pollen turret velocity
        double shooterVelocity2 = 1390.0;     // shoot 1st pollen turret velocity

        // Start the autonomous timer so we know how much time is remaining when we park
        autonomousTimer.reset();

        // drive forward 3" so not touching the wall when we fire up the shooter (vibration!)
        driveToPosition(59.0, -17.1, 180.0, DRIVE_SPEED_40, TURN_SPEED_15, DRIVE_TO);

        // Turn on shooter to ramp up to speed
        robot.shooterMotorsSetVelocity( shooterVelocity1 );
        robot.setTurretAngleP(targetAngleDegrees1);

        // lower collector (it blocks the limelight view)
        robot.flowerServo.setPosition(robot.FLOWER_SERVO_BAR_UP);

        // give the flywheel 3sec to spin up
        sleep( 3000 );

        // Do we have an additional pause before shooting?
        if( waitBeforePL > 0 ) {
            sleep( waitBeforePL * 500 );
        }

        // Shoot the 4 preload balls (4sec)
        robot.injectorMotorP( 0.4 );
        robot.transportMotor.setPower( robot.TRANSPORT_SHOOT);
        sleep( 4000 );
        // shut off shooter/injector
        robot.shooterMotorsSetVelocity( 0.0 );
        robot.setTurretAngleP(0.0);

        // start navigating toward side flower
        driveToPosition(41.44, -34.02, -130.54, DRIVE_SPEED_50, TURN_SPEED_20, DRIVE_THRU);

        // lower flower bar
        robot.flowerServo.setPosition(robot.FLOWER_SERVO_BAR_DOWN);

        // finish navigation to side flower, stopping just short
        driveToPosition(24.14, -50.04, -90.0, DRIVE_SPEED_30, TURN_SPEED_20, DRIVE_TO);

        // turn on collector and transporter
        robot.intakeMotor.setPower( robot.INTAKE_FWD_COLLECT );
        robot.transportMotor.setPower( robot.TRANSPORT_COLLECT);

        // perform a 1.5 sec timed-drive to ensure we fully engage the flower up to the wall
        // and to give collector time to intake
        timeDriveStraight( DRIVE_SPEED_10, 1250 );
        timeDriveStraight( -DRIVE_SPEED_10, 750 );
        timeDriveStraight( DRIVE_SPEED_10, 750 );
        timeDriveStraight( -DRIVE_SPEED_10, 750 );

        // slowly back away from the flower and turn toward rear wall
        driveToPosition(24.27, -50.0, -90.0, DRIVE_SPEED_30, TURN_SPEED_20, DRIVE_THRU);
        driveToPosition(-4.62, -52.71, -180.0, DRIVE_SPEED_30, TURN_SPEED_20, DRIVE_THRU);

        // turn off collector and transporter
        robot.intakeMotor.setPower( 0.0 );
        robot.transportMotor.setPower( 0.0 );

        // Turn on shooter to ramp up to speed
        robot.shooterMotorsSetVelocity( shooterVelocity2 );
        robot.setTurretAngleP(targetAngleDegrees2);

        // navigate to shooting position
        driveToPosition(-49.0, -27.0, -180.0, DRIVE_SPEED_30, TURN_SPEED_20, DRIVE_TO);

        // Shoot the 4 side flower pollen
        robot.injectorMotorP( 0.4 );
        robot.transportMotor.setPower( robot.TRANSPORT_SHOOT);
        sleep( 4000 );
        // shut off shooter/injector
        robot.shooterMotorsSetVelocity( 0.0 );
        robot.setTurretAngleP(0.0);

        // TODO: collect/shoot from rear flower...

        // raise flower bar for parking
        robot.flowerServo.setPosition(robot.FLOWER_SERVO_BAR_DOWN);

sleep(30000);

        // Drive to parking area via waypoint so we can strafe into position safely
        driveToPosition(52.2, -17.1, 180.0, DRIVE_SPEED_70, TURN_SPEED_15, DRIVE_THRU);
        driveToPosition(39.4, -36.1, 90.0, DRIVE_SPEED_70, TURN_SPEED_60, DRIVE_THRU);
        driveToPosition(-7.8, -57.1, 90.0, DRIVE_SPEED_70, TURN_SPEED_20, DRIVE_THRU);
        driveToPosition(-19.8, -58.1, 90.0, DRIVE_SPEED_40, TURN_SPEED_20, DRIVE_TO);

        // ensure motors are turned off even if we run out of time
        robot.driveTrainMotorsZero();
        sleep(1000);
    } // SoloTwoTip

    /*--------------------------------------------------------------------------------------------*/
    /* Shoot 1st Autonomous Routine #3 (shoot preloads and then park)                             */
    /*--------------------------------------------------------------------------------------------*/
    private void ShootPreloadAndPark() {
        double targetAngleDegrees = -12.0;   // shoot 1st hive pollen preload angle
        double shooterVelocity = 1390.0;     // shoot 1st pollen turret velocity

        // Start the autonomous timer so we know how much time is remaining when we park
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
        sleep( 4000 );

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
    } // ShootPreloadAndPark

    /*--------------------------------------------------------------------------------------------*/
    /* Shoot 1st Autonomous Routine #4 (only park)                                                */
    /*--------------------------------------------------------------------------------------------*/
    private void OnlyPark() {

        // drive forward 3" so not touching the wall when we navigate
        driveToPosition(59.0, -17.1, 180.0, DRIVE_SPEED_40, TURN_SPEED_15, DRIVE_TO);

        // lower collector (but with flower bar still up)
        robot.flowerServo.setPosition(robot.FLOWER_SERVO_BAR_UP);

        // Do we have an additional pause before parking?
        if( waitBeforePL > 0 ) {
            sleep( waitBeforePL * 500 );
        }

        // Drive to parking area via waypoint so we can strafe into position safely
        driveToPosition(52.2, -17.1, 180.0, DRIVE_SPEED_70, TURN_SPEED_15, DRIVE_THRU);
        driveToPosition(39.4, -36.1, 90.0, DRIVE_SPEED_70, TURN_SPEED_60, DRIVE_THRU);
        driveToPosition(-7.8, -57.1, 90.0, DRIVE_SPEED_70, TURN_SPEED_20, DRIVE_THRU);
        driveToPosition(-19.8, -58.1, 90.0, DRIVE_SPEED_40, TURN_SPEED_20, DRIVE_TO);

        // ensure motors are turned off even if we run out of time
        robot.driveTrainMotorsZero();
        sleep(1000);
    } // OnlyPark

} /* AutonomousRed1st */
