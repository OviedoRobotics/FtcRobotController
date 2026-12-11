package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

@TeleOp(name="Test Shooter Turrets", group="Test")
//@Disabled
public class TestShooterTurrets extends OpMode {

    // Hardware
    public DcMotorEx shooterMotorP = null;
    public Boolean   shooterMotorPon = false;

    public DcMotorEx shooterMotorN = null;
    public Boolean   shooterMotorNon = false;

    public CRServo   injectorServoP = null;
    public Boolean   injectorServoPon = false;

    public CRServo   injectorServoN = null;
    public Boolean   injectorServoNon = false;

    public Boolean   PollenSelected = true;
    public double    curTargetVelocityP = 1360.0;
    public double    curTargetVelocityN = 1520.0;

    double [] stepSizes = { 20.0, 10.0, 5.0, 1.0, 0.1 };
    int stepIndex = 1;

    @Override
    public void init() {

        // Initialize hardware
        shooterMotorP = hardwareMap.get(DcMotorEx.class,"pollenMotor");
        shooterMotorP.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        shooterMotorP.setDirection(DcMotor.Direction.FORWARD);
        shooterMotorP.setPower( 0.0 );
        shooterMotorP.setZeroPowerBehavior( DcMotor.ZeroPowerBehavior.FLOAT);
        PIDFCoefficients pollenPIDF = new PIDFCoefficients( 220, 0, 0, 12.8 );
        shooterMotorP.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pollenPIDF);

        shooterMotorN = hardwareMap.get(DcMotorEx.class,"nectarMotor");
        shooterMotorN.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        shooterMotorN.setDirection(DcMotor.Direction.FORWARD);
        shooterMotorN.setPower( 0.0 );
        shooterMotorN.setZeroPowerBehavior( DcMotor.ZeroPowerBehavior.FLOAT);
        PIDFCoefficients nectarPIDF = new PIDFCoefficients( 220, 0, 0, 12.8 );
        shooterMotorP.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, nectarPIDF);

        injectorServoP = hardwareMap.crservo.get("injectorP");         // servo port 0 Control Hub
        injectorServoP.setDirection(DcMotorSimple.Direction.REVERSE);
        injectorServoP.setPower(0.0);
        injectorServoPon = false;

        injectorServoN = hardwareMap.crservo.get("injectorN");         // servo port 1 Control Hub
        injectorServoN.setDirection(DcMotorSimple.Direction.FORWARD);
        injectorServoN.setPower(0.0);
        injectorServoNon = false;

        telemetry.addLine("Init complete");
    } // init
    
    @Override
    public void loop() {
        // get all our gamepad commands
        if( gamepad1.squareWasPressed() ) {
            if( PollenSelected ) {
                // toggle Pollen shooter
                shooterMotorPon = !shooterMotorPon;
            } else { // toggle Nectar shooter
                shooterMotorNon = !shooterMotorNon;
            }
        } // square

        if( gamepad1.triangleWasPressed() ) {
            PollenSelected = !PollenSelected;
        } // triangle

        if( gamepad1.crossWasPressed() ) {
            if( PollenSelected ) {
                // toggle Pollen injector
                if(injectorServoPon) {
                    injectorServoP.setPower(0.0);
                    injectorServoPon = false;
                } else {
                    injectorServoP.setPower(1.0);
                    injectorServoPon = true;
                }
            } else { // toggle Nectar injector
                if(injectorServoNon) {
                    injectorServoN.setPower(0.0);
                    injectorServoNon = false;
                } else {
                    injectorServoN.setPower(1.0);
                    injectorServoNon = true;
                }
            }
        } // cross

        if( gamepad1.circleWasPressed() ) {
            stepIndex = (stepIndex + 1) % stepSizes.length;
        }
        
        if( gamepad1.rightBumperWasPressed() ) {
            if( PollenSelected ) {
                curTargetVelocityP += stepSizes[stepIndex];
            } else {
                curTargetVelocityN += stepSizes[stepIndex];
            }
        }
        else if( gamepad1.leftBumperWasPressed() ) {
            if( PollenSelected ) {
                curTargetVelocityP -= stepSizes[stepIndex];
            } else {
                curTargetVelocityN -= stepSizes[stepIndex];
            }
        }
        
        // set target velocity
        if( shooterMotorPon  ) {
            shooterMotorP.setVelocity(curTargetVelocityP);
        } else {
            shooterMotorP.setVelocity( 0.0 );
        }

        if( shooterMotorNon  ) {
            shooterMotorN.setVelocity(curTargetVelocityN);
        } else {
            shooterMotorN.setVelocity( 0.0 );
        }

        double curPowerP = shooterMotorP.getPower();
        double curPowerN = shooterMotorN.getPower();

        double curVelocityP = shooterMotorP.getVelocity();
        double curVelocityN = shooterMotorN.getVelocity();
        double errorVelP = curVelocityP - curTargetVelocityP;
        double errorVelN = curVelocityN - curTargetVelocityN;

        telemetry.addData("Active Turret","%s (triangle)", ((PollenSelected)? "Pollen":"Nectar"));
        if( PollenSelected ) {
            telemetry.addData("Injector","%s (X)", ((injectorServoPon)? "ON":"Off"));
        } else {
            telemetry.addData("Injector","%s (X)", ((injectorServoNon)? "ON":"Off"));
        }
        telemetry.addData("ShooterPower","%.2f (square)", ((PollenSelected)? curPowerP:curPowerN) );
        telemetry.addData("Shooter Velocity", "%.2f (target)", ((PollenSelected)? curTargetVelocityP:curTargetVelocityN ));
        telemetry.addData("Shooter Velocity","%.2f (actual)", ((PollenSelected)? curVelocityP:curVelocityN) );
        telemetry.addData("Shooter Velocity Error", "%.2f", ((PollenSelected)? errorVelP:errorVelN) );
        telemetry.addLine("--------------------------");
        telemetry.addLine("Change Velocity = Left/Right Bumpers");
        telemetry.addData("Step Size", "%.4f (O button)", stepSizes[stepIndex]);
     } // loop
    
} // TestShooterTurrets
