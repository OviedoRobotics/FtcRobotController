package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.AxesOrder;
import org.firstinspires.ftc.robotcore.external.navigation.AxesReference;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Orientation;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.VoltageUnit;

import static com.qualcomm.hardware.rev.RevHubOrientationOnRobot.LogoFacingDirection;
import static com.qualcomm.hardware.rev.RevHubOrientationOnRobot.UsbFacingDirection;
import static java.lang.Thread.sleep;

import java.util.List;
import java.util.concurrent.TimeUnit;

/*
 * Hardware class for 2026-2027 BIOBUZZ season
 */
public class HardwareBuzzBot
{
    //====== REV CONTROL/EXPANSION HUBS =====
    LynxModule controlHub;
    LynxModule expansionHub;
	
	// Battery voltage monitoring (since shooter is brutal on batteries)
    public  double controlHubV        = 0.0;
    long    controlHubVLastUpdateTime = 0;
    boolean batteryLevelMonitoring    = false; // PRACTICE ONLY! DISABLE FOR COMPETITION! (slow I2C reads!)
    boolean ledBatteryWarningOverride = false; // lock out other LED pattern updates.
    private static final double LOW_BATTERY_THRESHOLD = 10.5;
    
    //====== INERTIAL MEASUREMENT UNIT (IMU) =====
    protected IMU imu          = null;
    public double headingAngle = 0.0;
    public double tiltAngle    = 0.0;

    //====== GOBILDA PINPOINT ODOMETRY COMPUTER ======
    GoBildaPinpointDriver odom;

    //====== LIMELIGHT SMART CAMERA ======
    public  Limelight3A limelight;

    // Configure this limelight slot for AprilTag 36h11, IDs 30-45, with corner output enabled
    public final int    APRILTAG_PIPELINE = 0;
                                                      // RED AUDIENCE-SIDE HIVE:
    public int          redAudienceVisible   = 0;     // - Count of AprilTags 30-33 visible
    public int          redAudienceScorable  = 0;     // - Count of AprilTags in correct pose
    public boolean      redAudienceUp        = false; // - Flag indicating hive is up and scorable
                                                      // RED SCORING-SIDE HIVE:
    public int          redScoringVisible    = 0;     // - Count of AprilTags 34-37 visible
    public int          redScoringScorable   = 0;     // - Count of AprilTags in correct pose
    public boolean      redScoringUp         = false; // - Flag indicating hive is up and scorable
                                                      // BLUE AUDIENCE-SIDE HIVE:
    public int          blueAudienceVisible  = 0;     // - Count of AprilTags 38-41 visible
    public int          blueAudienceScorable = 0;     // - Count of AprilTags in correct pose
    public boolean      blueAudienceUp       = false; // - Flag indicating hive is up and scorable
                                                      // BLUE SCORING-SIDE HIVE:
    public int          blueScoringVisible   = 0;     // - Count of AprilTags 42-45 visible
    public int          blueScoringScorable  = 0;     // - Count of AprilTags in correct pose
    public boolean      blueScoringUp        = false; // - Flag indicating hive is up and scorable
    
    // NOTE: strictly speaking only the four boolean variables need to be defined here; the other
    // counters could have local scope within limelightHiveStatusUpdate().  We made them public
    // so we can display them in our telemetry for debugging purposes.    

    //====== MECANUM DRIVETRAIN MOTORS (RUN_USING_ENCODER) =====
    protected DcMotorEx frontLeftMotor     = null;
    public int          frontLeftMotorTgt  = 0;       // RUN_TO_POSITION target encoder count
    public int          frontLeftMotorPos  = 0;       // current encoder count
    public double       frontLeftMotorVel  = 0.0;     // encoder counts per second
    public double       frontLeftMotorAmps = 0.0;     // current power draw (Amps)

    protected DcMotorEx frontRightMotor    = null;
    public int          frontRightMotorTgt = 0;       // RUN_TO_POSITION target encoder count
    public int          frontRightMotorPos = 0;       // current encoder count
    public double       frontRightMotorVel = 0.0;     // encoder counts per second
    public double       frontRightMotorAmps= 0.0;     // current power draw (Amps)

    protected DcMotorEx rearLeftMotor      = null;
    public int          rearLeftMotorTgt   = 0;       // RUN_TO_POSITION target encoder count
    public int          rearLeftMotorPos   = 0;       // current encoder count
    public double       rearLeftMotorVel   = 0.0;     // encoder counts per second
    public double       rearLeftMotorAmps  = 0.0;     // current power draw (Amps)

    protected DcMotorEx rearRightMotor     = null;
    public int          rearRightMotorTgt  = 0;       // RUN_TO_POSITION target encoder count
    public int          rearRightMotorPos  = 0;       // current encoder count
    public double       rearRightMotorVel  = 0.0;     // encoder counts per second
    public double       rearRightMotorAmps = 0.0;     // current power draw (Amps)

    public final static double MIN_DRIVE_POW      = 0.03;    // Minimum speed to move the robot
    public final static double MIN_TURN_POW       = 0.03;    // Minimum speed to turn the robot
    public final static double MIN_STRAFE_POW     = 0.04;    // Minimum speed to strafe the robot
    protected double COUNTS_PER_MOTOR_REV  = 28.0;    // goBilda Yellow Jacket Planetary Gear Motor Encoders
    // TODO: update COUNTS/REV for SwyftDrive motors!!
    protected double DRIVE_GEAR_REDUCTION  = 12.7;    // SwyftDrive 12.7:1 (475rpm) gear ratio
    protected double MECANUM_SLIPPAGE      = 1.01;    // one wheel revolution doesn't achieve 6" x 3.1415 of travel.
    protected double WHEEL_DIAMETER_INCHES = 3.38583; // (86mm) -- for computing circumference
    protected double COUNTS_PER_INCH       = (COUNTS_PER_MOTOR_REV * DRIVE_GEAR_REDUCTION * MECANUM_SLIPPAGE) / (WHEEL_DIAMETER_INCHES * 3.1415);
    // The math above assumes motor encoders.  For REV odometry pods, the counts per inch is different
    protected double COUNTS_PER_INCH2      = 1738.4;  // 8192 counts-per-rev / (1.5" omni wheel * PI)

    // Absolute Position of Robot on the field.
    double robotGlobalXCoordinatePosition       = 0;   // inches
    double robotGlobalYCoordinatePosition       = 0;   // inches
    double robotOrientationDegrees              = 0;   // degrees

    double robotGlobalXvelocity                 = 0;   // inches/sec
    double robotGlobalYvelocity                 = 0;   // inches/sec
    double robotAngleVelocity                   = 0;   // degrees/sec

    //====== 2026 BIOBUZZ SEASON MECHANISM MOTORS (RUN_USING_ENCODER) =====
    protected DcMotorEx intakeMotor     = null;
    protected DcMotorEx transportMotor  = null;//

    public final static double INTAKE_FWD_COLLECT = +0.90;  // aggressively collect
    public final static double INTAKE_FWD_PRELOAD = +0.25;  // SLOWLY collect
    public final static double INTAKE_REV_REJECT  = -0.60;  // gently reject overcollect so don't send flying
    public final static double INTAKE_AUTO_REJECT = -0.95;  // make extra sure we reject overcollect in auto

    protected DcMotorEx shooterMotorP   = null;  // upper
    protected DcMotorEx shooterMotorN   = null;  // lower
    public    Boolean   shooterMotorPon = false;
    public    Boolean   shooterMotorNon = false;
    public    double    shooterMotorPVel = 0.0;  // encoder counts per second
    public    double    shooterMotorNVel = 0.0;  // encoder counts per second
    public    double    shooterTargetVel = 0.0;  // encoder counts per second
    public    double    shooterMotorPAmps= 0.0;  // mA
    public    double    shooterMotorNAmps= 0.0;  // mA

    public    CRServo   injectorServoP = null;
    public    CRServo   injectorServoN = null;
    public    Boolean   injectorServoPon = false;
    public    Boolean   injectorServoNon = false;

    public    double      shooterMotorsSet   = 0.0;
    public    boolean     shooterMotorsReady = false; // Have we reached the target velocity?
    public    ElapsedTime shooterMotorsTimer = new ElapsedTime();
    public    double      shooterMotorsTime  = 0.0;   // how long it took to reach "ready" (msec)

    // Time [sec] from the moment the shoot button is pressed until ball leaves the flywheel.
    // (measured using high-frame-rate cellphone video)
    private static final double TSHOOT_SECONDS = 0.25;  

    // 3 iterations is more than enough for convergence (runs in microseconds)
    private static final int VELOCITY_COMPENSATION_ITERATIONS = 3;

    //====== TURRET 5-turn SERVOS =====
    public Servo turretP = null;

    public AnalogInput turretServoPos1 = null;
    public AnalogInput turretServoPos2 = null;

    public double     turretServoSet    = 0.0;  // 5-turn servo commanded setpoint
    public double     turretServoGet    = 0.0;  // 5-turn servo queried setpoint
    public double     turretServoPos    = 0.0;  // 5-turn servo position (analog feedback)
    public boolean    turretInPos       = false; // Has turret moved to the commanded servo position? 
    public boolean    turretServoIsBusy = false; // are we still moving toward position?
    public boolean    turretRangeLimited = false; // are we unable to achieve the angle autoaim wants?

    public double     turretManualOffsetP = 0.0; // for when auto-aim gets off (before we recalibrate)

    // NOTE: Although the turret can spin +/-180deg, the cable blocks the shooter hood exit
    public final static double TURRET_SERVO_P90  = 0.000;   // +90 deg
    public final static double TURRET_SERVO_P90_DEG = -81.36;
    public final static double TURRET_SERVO_INIT = 0.500;   //   0 deg
    public final static double TURRET_SERVO_N90  = 1.000;   // -90 deg
    public final static double TURRET_SERVO_N90_DEG = 88.65;
    public final static double TURRET_P_OFFSET = 0.000; // POLLEN offset to point straight forward

    public double TURRET_CTS_PER_DEG = (TURRET_SERVO_N90 - TURRET_SERVO_P90)/170.0; // 0.001647

    //====== goBilda Prism LED CONTROLLER (controlled via I2C cable) =====
/*
    GoBildaPrismDriver prism = null;
    // Create individual objects (called Animations) for each LED using SOLID pattern (no blink/animation)
    // and populate with default/starting colors
    //    LED 0 = Spinventory LEFT   contents (white=empty; purple/green=ball)
    //    LED 1 = Spinventory CENTER contents (white=empty; purple/gree    // NOTE: Although the turret can spin to +180deg, the cable blocks the shooter hood exit
    //    // once you reach +55deg, so that's our effect MAX turret angle on the right side.
    //    public final static double TURRET_SERVO_MAX2 = 0.93;  // +180 deg (turret max)
    //    public final static double TURRET_SERVO_P90  = 0.668; // +90 deg (R1)
    ////  public final static double TURRET_SERVO_P90  = 0.650; //         (R2)
    //    public final static double TURRET_SERVO_MAX  = 0.64;  // +53 deg
    //    public final static double TURRET_SERVO_INIT = 0.49;  //   0 deg
    //    public final static double TURRET_SERVO_N90  = 0.265; // -90 deg (R1)
    ////  public final static double TURRET_SERVO_N90  = 0.345; //         (R2)
    //    public final static double TURRET_SERVO_MIN  = 0.06;  // -180deg
    //    public final static double TURRET_CTS_PER_DEG_R1 = (0.668 - 0.265)/180.0; // =(+90 - -90)/180
    //    public final static double TURRET_CTS_PER_DEG_R2 = (0.650 - 0.345)/180.0; // =(+90 - -90)/180
    //
    //    public final static double TURRET_R1_OFFSET = -0.005; // ROBOT1 offset to align with reference
    //    public final static double TURRET_R2_OFFSET = -0.000; // ROBOT2 offset to align with reference
    //
    //    //===== These get populated after IMU init, when we know if we're ROBOT1 or ROBOT2
    //    public double TURRET_CTS_PER_DEG;    // = (TURRET_SERVO_P90 - TURRET_SERVO_N90)/180.0;n=ball)
    //    LED 2 = Spinventory RIGHT  contents (white=empty; purple/green=ball)
    //    LEDs 3-5 = Shoot Status (yellow=not-ready; blue=ready)
    PrismAnimations.Solid ledLeftBall   = new PrismAnimations.Solid(Color.WHITE,10,  0, 0);
    PrismAnimations.Solid ledCenterBall = new PrismAnimations.Solid(Color.WHITE,10,  1, 1);
    PrismAnimations.Solid ledRightBall  = new PrismAnimations.Solid(Color.WHITE,10,  2, 2);
    PrismAnimations.Solid ledShootReady = new PrismAnimations.Solid(Color.RED,  30,  3, 5);
    PrismAnimations.Solid ledLowBattery = new PrismAnimations.Solid(Color.ORANGE,  100,  0, 5);
    public boolean        shootReadyPrev = false;  // Track changes in ShootReady status so
    public boolean        shootReadyNow  = false;  // we know when to update the LED colors
    public boolean        goodFieldPosition = false; // Are we too close to shoot into the goal?
*/
    /* local OpMode members. */
    protected HardwareMap hwMap = null;
    private final ElapsedTime period  = new ElapsedTime();

    /* Constructor */
    public HardwareBuzzBot(){
    }

    /* Initialize standard Hardware interfaces */
    public void init(HardwareMap ahwMap, boolean isAutonomous ) throws InterruptedException {
        // Save reference to Hardware map
        hwMap = ahwMap;

        // Configure REV control/expansion hubs for bulk reads (faster!)
        for (LynxModule module : hwMap.getAll(LynxModule.class)) {
            if(module.isParent()) {
                controlHub = module;
            } else {
                expansionHub = module;
            }
            module.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }

        // Initialize REV Control Hub IMU
        // NOTE: call this first so it defines whether we're ROBOT1 or ROBOT2
        initIMU( isAutonomous );

        //--------------------------------------------------------------------------------------------
        // Locate the odometry controller in our hardware settings
        odom = hwMap.get(GoBildaPinpointDriver.class,"odom");  // Expansion Hub I2C port 1
        odom.setOffsets(-68.72, -164.44, DistanceUnit.MM);     // odometry pod x,y offsets relative center of robot
        odom.setEncoderResolution( GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD ); // 4bar pods
        odom.setEncoderDirections(GoBildaPinpointDriver.EncoderDirection.FORWARD,
                                  GoBildaPinpointDriver.EncoderDirection.REVERSED);
        if( isAutonomous ) {
            odom.resetPosAndIMU();
        }

        //--------------------------------------------------------------------------------------------
        // Locate the limelight3a camera in our hardware settings
        // NOTE: Control Hub is assigned eth0 address 172.29.0.1 by limelight DHCP server
        limelight = hwMap.get(Limelight3A.class, "limelight");

        //--------------------------------------------------------------------------------------------
        // Define and Initialize drivetrain motors
        frontLeftMotor  = hwMap.get(DcMotorEx.class,"FrontLeft");  // Control Hub port 0 (FORWARD)
        frontRightMotor = hwMap.get(DcMotorEx.class,"FrontRight"); // Expansion Hub port 2 (reverse)
        rearLeftMotor   = hwMap.get(DcMotorEx.class,"RearLeft");   // Control Hub port 1 (FORWARD)
        rearRightMotor  = hwMap.get(DcMotorEx.class,"RearRight");  // Expansion Hub port 3 (reverse)

        frontLeftMotor.setDirection(DcMotor.Direction.FORWARD);
        frontRightMotor.setDirection(DcMotor.Direction.REVERSE);
        rearLeftMotor.setDirection(DcMotor.Direction.FORWARD);
        rearRightMotor.setDirection(DcMotor.Direction.REVERSE);

        // Set all drivetrain motors to zero power
        driveTrainMotorsZero();

        // Set all drivetrain motors to run WITH encoders.
        frontLeftMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        frontRightMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        rearLeftMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        rearRightMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);

        frontLeftMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        frontRightMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        rearLeftMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        rearRightMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        //Set all drivetrain motors to brake when at zero power
        frontLeftMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        frontRightMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rearLeftMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rearRightMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        //--------------------------------------------------------------------------------------------
        // Define and Initialize intake motor
        intakeMotor = hwMap.get(DcMotorEx.class,"IntakeMotor"); // Expansion Hub port 1 (reverse)
        intakeMotor.setDirection( DcMotor.Direction.REVERSE );
        intakeMotor.setPower( 0.0 );
        intakeMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        intakeMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        intakeMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        // Define and Initialize transporter motor
        transportMotor = hwMap.get(DcMotorEx.class,"Transport"); // ControlHub port 2 (reverse)
        transportMotor.setDirection( DcMotor.Direction.REVERSE );
        transportMotor.setPower( 0.0 );
        transportMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        transportMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        transportMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        //--------------------------------------------------------------------------------------------
        // Define and Initialize the two 6000rpm shooter motors
        // NOTE ON SPEED CONTROL:
        // - RUN_WITHOUT_ENCODER is open-loop control where setPower() directly sets voltage
        //   (proportional to raw speed). This ignores encoder data for regulation, so speed
        //   varies with load and/or battery voltage level.
        // - RUN_USING_ENCODER is closed-loop velocity control using a built-in PID loop.
        //   Here, setPower() requests a velocity (in encoder ticks per second, scaled by
        //   max speed), and the motor controller adjusts power to maintain it. The encoder
        //   provides consistent speed under varying conditions.

        // NOTE ON PIDF CONTROL:  The PID coefficients (11/12/26) were tuned using the calibration program. 
        // Proportional (P) is increased to 200+ as a result of the large shooter mass.
        // The feed-forward value of 13 is used to maintain speed control under
        // load (meaning when the ball enters the shooter and slows down the flywheel)

        shooterMotorP = hwMap.get(DcMotorEx.class,"pollenMotor");  // Expansion Hub port 0
        shooterMotorP.setDirection(DcMotor.Direction.FORWARD);
        shooterMotorP.setPower( 0.0 );
        shooterMotorP.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        shooterMotorP.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        shooterMotorP.setZeroPowerBehavior( DcMotor.ZeroPowerBehavior.FLOAT);
        PIDFCoefficients pollenPIDF = new PIDFCoefficients( 220, 0, 0, 12.8 );
        shooterMotorP.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pollenPIDF);

        shooterMotorN = hwMap.get(DcMotorEx.class,"nectarMotor"); // Control Hub port 3
        shooterMotorN.setDirection(DcMotor.Direction.FORWARD);
        shooterMotorN.setPower( 0.0 );
        shooterMotorN.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        shooterMotorN.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        shooterMotorN.setZeroPowerBehavior( DcMotor.ZeroPowerBehavior.FLOAT);
        PIDFCoefficients nectarPIDF = new PIDFCoefficients( 220, 0, 0, 12.8 );
        shooterMotorP.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, nectarPIDF);

        //--------------------------------------------------------------------------------------------
        // Initialize the servos that rotate the turrets
        // 0 = turretP
        // 1 =
        // 2 = turretN
        // 3 =
        turretP = hwMap.servo.get("turretP");                    // servo port 0 (Control Hub)
        turretServoPos1 = hwMap.tryGet(AnalogInput.class, "turretServoPos1");
        turretServoPos2 = hwMap.tryGet(AnalogInput.class, "turretServoPos2");

        //--------------------------------------------------------------------------------------------
        // Initialize the servos that inject the balls
        injectorServoP = hwMap.crservo.get("injectorP");         // servo port 4 Control Hub
        injectorServoP.setDirection(DcMotorSimple.Direction.REVERSE);
        injectorServoP.setPower(0.0);
        injectorServoPon = false;

        injectorServoN = hwMap.crservo.get("injectorN");         // servo port 5 Control Hub
        injectorServoN.setDirection(DcMotorSimple.Direction.FORWARD);
        injectorServoN.setPower(0.0);
        injectorServoNon = false;

        // Ensure all servos are in the initialize position (YES for auto; NO for teleop)
        if( isAutonomous ) {
           resetEncoders();
        }

    } /* init */

    /*--------------------------------------------------------------------------------------------*/
    // Resets odometry starting position and angle to the specified starting orientation
    // Needed to either start at zero for Teleop if we haven't run Autonomous first, or to
    // transfer any offset from autonomous to teleop if the frame of reference differs.
    public void resetGlobalCoordinatePosition( double posX, double posY, double posAngleDegree ){
//      robot.odom.resetPosAndIMU();   // don't need full recalibration; just reset our position in case of any movement
        setPinpointFieldPosition( posX, posY); // in case we don't run autonomous first!
        odom.setHeading(posAngleDegree, AngleUnit.DEGREES);
        robotGlobalXCoordinatePosition = posX;  // This will get overwritten the first time
        robotGlobalYCoordinatePosition = posY;  // we call robot.odom.update()!
        robotOrientationDegrees        = posAngleDegree;
    } // resetGlobalCoordinatePosition

    /*--------------------------------------------------------------------------------------------*/
    public void resetEncoders() throws InterruptedException {
        // initialize/calibrate the pinpoint odometry computer
        odom.resetPosAndIMU();
        imu.resetYaw();
        turretServoSetPosition( TURRET_SERVO_INIT );
    } // resetEncoders

    /*--------------------------------------------------------------------------------------------*/
    public void initIMU( boolean isAutonomous )
    {
        // Determine if we're running on ROBOT1 (7592-C) or ROBOT2 (7592-D) based on IMU name
        // (we use tryGet() instead of the standard get() to avoid an exception when not found)
        imu = hwMap.tryGet(IMU.class, "imu");   // control hub I2C port 1
        // Define and initialize REV Expansion Hub IMU (common for both ROBOT1 and ROBOT2)
        LogoFacingDirection logoDirection = LogoFacingDirection.RIGHT;
        UsbFacingDirection  usbDirection  = UsbFacingDirection.FORWARD;
        RevHubOrientationOnRobot orientationOnRobot = new RevHubOrientationOnRobot(logoDirection, usbDirection);
        imu.initialize(new IMU.Parameters(orientationOnRobot));
        if( isAutonomous ) {
            imu.resetYaw();
        }

    } // initIMU()

    /*--------------------------------------------------------------------------------------------*/
    public double headingIMU()
    {
        Orientation angles = imu.getRobotOrientation(AxesReference.INTRINSIC, AxesOrder.ZYX, AngleUnit.DEGREES);
        headingAngle = angles.firstAngle;
        tiltAngle = angles.secondAngle;
        return -headingAngle;  // degrees (+90 is CW; -90 is CCW)
    } // headingIMU

    /*--------------------------------------------------------------------------------------------*/
    public void readBulkData() {
        // For MANUAL mode, we must clear the BulkCache once per control cycle
        expansionHub.clearBulkCache();
        controlHub.clearBulkCache();

        // Is this during driver practice, where we need to monitor battery health every 5 sec?
        if( batteryLevelMonitoring ) {
            long currentNanoTime = System.nanoTime();
            long elapsedNanoTime = currentNanoTime - controlHubVLastUpdateTime;
            boolean timeForNewBatteryReading = (elapsedNanoTime > TimeUnit.SECONDS.toNanos(5));
            // Must wait until shooter is OFF to get a true battery voltage level reading
            if( timeForNewBatteryReading && !shooterMotorPon) {
                // Update our control hub voltage information
                controlHubV = controlHub.getInputVoltage(VoltageUnit.VOLTS);
                controlHubVLastUpdateTime = currentNanoTime;
            } // time to check
        } // are we monitoring

        // Get a fresh set of values for this cycle
        //   getCurrentPosition() / getTargetPosition() / getTargetPositionTolerance()
        //   getPower() / getVelocity() / getCurrent()
        shooterMotorPVel = shooterMotorP.getVelocity();
//      shooterMotorNVel = shooterMotorN.getVelocity();
        boolean shooterMotorPReady = (Math.abs(shooterMotorPVel - shooterTargetVel) < 25)? true:false;
//      boolean shooterMotorNReady = (Math.abs(shooterMotorNVel - shooterTargetVel) < 25)? true:false;
        shooterMotorsReady = shooterMotorPReady;
        if( shooterMotorsReady && (shooterMotorsTime == 0) ) {
            shooterMotorsTime = shooterMotorsTimer.milliseconds();
        }
        // NOTE: motor mA data is NOT part of the bulk-read, so increases cycle time!
//      shooterMotorPAmps = shooterMotorP.getCurrent(MILLIAMPS);
//      shooterMotorNAmps = shooterMotorP.getCurrent(MILLIAMPS);

        // Where has the turret been commanded to?
//        turretServoGet = turretServo.getPosition();
        // Where is the turret currently located?  (average the two feedback values)
        turretServoPos = getTurretPosition();
//        turretInPos = (Math.abs(turretServoPos - turretServoSet) < 0.011)? true:false;
//        if(turretServoIsBusy && turretInPos ) {
//            turretServoIsBusy = false;
//        }
    } // readBulkData

    /*--------------------------------------------------------------------------------------------*/
    public void shooterMotorsSetPower( double shooterPower )
    {
        shooterMotorP.setPower( shooterPower );
//      shooterMotorN.setPower( shooterPower );
        shooterMotorsSet = shooterPower;
        shooterTargetVel = computeShooterVelocity(shooterPower);
        // reset our "ready" flag and start a timer
        shooterMotorPon = (shooterPower > 0.40)? true:false;
        shooterMotorsReady = false;
        shooterMotorsTime = 0.0;  // lets us only capture time ONCE, when shooter reaches ready
        shooterMotorsTimer.reset();
    } // shooterMotorsSetPower

    /*--------------------------------------------------------------------------------------------*/
    public void shooterMotorsSetVelocity( double shooterVelocity )
    {
        shooterMotorP.setVelocity( shooterVelocity );
    } // shooterMotorsSetVelocity

    /*--------------------------------------------------------------------------------------------*/
    public void limelightPipelineSwitch( int pipeline_number )
    {
        limelight.pipelineSwitch( pipeline_number );
    } // limelightPipelineSwitch

    /*--------------------------------------------------------------------------------------------*/
    public void limelightStart()
    {
        // Start polling for data (skipping this has getLatestResult() return null results)
        limelight.start();
    } // limelightStart

    /*--------------------------------------------------------------------------------------------*/
    public void limelightStop()
    {
        // Start polling for data (skipping this has getLatestResult() return null results)
        limelight.stop();
    } // limelightStop

    /*--------------------------------------------------------------------------------------------*/
    public void limelightHiveStatusUpdate()
    {
        // Reset all our counters.  If all AprilTags drop out of view, resetting ensures we don't
        // operate off stale data.  We must re-detect AprilTags every cycle to maintain "scorable".
        redAudienceVisible  = 0;  redAudienceScorable  = 0;  redAudienceUp  = false;
        redScoringVisible   = 0;  redScoringScorable   = 0;  redScoringUp   = false;
        blueAudienceVisible = 0;  blueAudienceScorable = 0;  blueAudienceUp = false;
        blueScoringVisible  = 0;  blueScoringScorable  = 0;  blueScoringUp  = false;

        // Get a new set of data from the limelight
        LLResult llResult = limelight.getLatestResult();
        if( llResult == null ) return;
        
        // Categorize the AprilTags detected into:
        // A) CLUSTER GROUP: 30-33=redAudience; 34-37=redScoring; 38-41=blueAudience;  42-45=blueScoring 
        // B) SCORABLE: Is each AprilTag detected in that cluseter "scorable" (ftcPose.roll between -90 to +90)?

        List<LLResultTypes.FiducialResult> fiducialResults = llResult.getFiducialResults();
        for (LLResultTypes.FiducialResult fr : fiducialResults) {
            // Ignore AprilTags that aren't associated with the red/blue hives
            int id = fr.getFiducialId();
            if( (id < 30) || (id > 45) ) continue;
            // We know that if the roll angle of the AprilTag is between -90deg and +90deg than
            // we're seeing it "rightside up" and that hive cell is scorable.  Alternatively, if
            // the ftcPose.roll value is outside that range then the AprilTag is upside down and
            // we're detecting that hive cell from the opposite side (upside down and not scorable).
            double rollAngle = fr.getTargetPoseCameraSpace().getOrientation().getRoll();
            boolean rightSideUp = ((rollAngle >= -90) && (rollAngle <= +90));
            // Assign to the appropriate AprilTag cluster.  The visible count is another indication
            // of whether the hive cell is scorable.  When the cell is tipped down, the AprilTags on
            // the bottom of the cell can be obscured by the top of the hive base.
            switch( id ) {
                case 34: case 35: case 36: case 37:
                   redAudienceVisible++;
                   redAudienceScorable += (rightSideUp)? 1:0;
                   break;
                case 30: case 31: case 32: case 33:
                   redScoringVisible++;
                   redScoringScorable += (rightSideUp)? 1:0;
                   break;
                case 38: case 39: case 40: case 41:
                   blueAudienceVisible++;
                   blueAudienceScorable += (rightSideUp)? 1:0;
                   break;
                case 42: case 43: case 44: case 45:
                   blueScoringVisible++;
                   blueScoringScorable += (rightSideUp)? 1:0;
                   break;
                default:
                   break;
            } // switch
        } // for
        
        // Decide whether to declare each of the 4 hive cells "up & scorable".
        // Since an AprilTag in the cluster must be visible before we assess it
        // for being scorable, we only need to look at the scorable count.  The
        // "visible" counters are only there for telemetry debugging.
        redAudienceUp  = (redAudienceScorable  >= 3);  // need 3 of 4 (>=75% confidence)
        redScoringUp   = (redScoringScorable   >= 3);
        blueAudienceUp = (blueAudienceScorable >= 3);
        blueScoringUp  = (blueScoringScorable  >= 3);
        
    } // limelightHiveStatusUpdate

    /*--------------------------------------------------------------------------------------------*/
    public void driveTrainMotors( double frontLeft, double frontRight, double rearLeft, double rearRight )
    {
        frontLeftMotor.setPower( frontLeft );
        frontRightMotor.setPower( frontRight );
        rearLeftMotor.setPower( rearLeft );
        rearRightMotor.setPower( rearRight );
    } // driveTrainMotors

    /*--------------------------------------------------------------------------------------------*/
    public void driveTrainMotorsZero()
    {
        frontLeftMotor.setPower( 0.0 );
        frontRightMotor.setPower( 0.0 );
        rearLeftMotor.setPower( 0.0 );
        rearRightMotor.setPower( 0.0 );
    } // driveTrainMotorsZero

    /*--------------------------------------------------------------------------------------------*/
    public void stopMotion() {
        // Stop all motion;
        frontLeftMotor.setPower(0);
        frontRightMotor.setPower(0);
        rearLeftMotor.setPower(0);
        rearRightMotor.setPower(0);
    }

    /*--------------------------------------------------------------------------------------------*/
    /* setRunToPosition()                                                                         */
    /* - driveY -   true = Drive forward/back; false = Strafe right/left                          */
    /* - distance - how far to move (inches).  Positive is FWD/RIGHT                              */
    public void setRunToPosition( boolean driveY, double distance )
    {
        // Compute how many encoder counts achieves the specified distance
        int moveCounts = (int)(distance * COUNTS_PER_INCH);

        // These motors move the same for front/back or right/left driving
        frontLeftMotorTgt  = frontLeftMotorPos  +  moveCounts;
        frontRightMotorTgt = frontRightMotorPos + (moveCounts * ((driveY)? 1:-1));
        rearLeftMotorTgt   = rearLeftMotorPos   + (moveCounts * ((driveY)? 1:-1));
        rearRightMotorTgt  = rearRightMotorPos  +  moveCounts;

        // Configure target encoder count
        frontLeftMotor.setTargetPosition(  frontLeftMotorTgt  );
        frontRightMotor.setTargetPosition( frontRightMotorTgt );
        rearLeftMotor.setTargetPosition(   rearLeftMotorTgt   );
        rearRightMotor.setTargetPosition(  rearRightMotorTgt  );

        // Enable RUN_TO_POSITION mode
        frontLeftMotor.setMode(  DcMotor.RunMode.RUN_TO_POSITION );
        frontRightMotor.setMode( DcMotor.RunMode.RUN_TO_POSITION );
        rearLeftMotor.setMode(   DcMotor.RunMode.RUN_TO_POSITION );
        rearRightMotor.setMode(  DcMotor.RunMode.RUN_TO_POSITION );
    } // setRunToPosition

    /*--------------------------------------------------------------------------------------------*/
    public void turretServoSetPosition( double targetPosition )
    {
        turretP.setPosition(targetPosition);
        // Store this setting so we can track progress of the turret motion
        turretServoSet    = targetPosition;
        turretServoIsBusy = true;
    } // turretServoSetPosition

    /*--------------------------------------------------------------------------------------------*/

    /*--------------------------------------------------------------------------------------------*/
    // Due to the complexity of 5-turn servos and two robots (4 total position sensors) we don't
    // attempt to convert the servo position from a 0..1 value to an actual 0..360deg value.  All
    // we need to know is that whatever position commanded (0..1) has been achieved according to
    // the analog feedback, and we can do that in the 0..1 domain
    // INPUT:  analog1?  (do we want to know the current feedback based on servo1 or servo2 sensor?
    public double getTurretPosition()
    {   // NOTE: the analog position feedback for the 5-turn AndyMark servos differs from Axon 3.3V
        final double MAX_ANALOG_VOLTAGE   = 2.352; // Volts: maximum analog feedback (for 0.0)
        final double MIN_ANALOG_VOLTAGE   = 0.251; // Volts: minimum analog feedback (for 0.979) 1.656V = 0.5
        //.251V=0.979=-180deg
        //2.352V=0.00=+180deg
        double measuredVoltage, scaledVoltage, positionFeedback;  // NOTE: 0.267 = -90   0.667 = +90
        // Which feedback does the user want?
            measuredVoltage = (turretServoPos2 == null)? 0.0 : turretServoPos2.getVoltage();
        // Convert min..max voltage into a 0..1 scale
        scaledVoltage = (measuredVoltage - MIN_ANALOG_VOLTAGE)/(MAX_ANALOG_VOLTAGE - MIN_ANALOG_VOLTAGE);
        // Ensure we remain within the 0.0 to 1.0 range
        scaledVoltage = Math.max(0.0, Math.min(1.0, scaledVoltage));
        // Invert, since voltage goes down as the 0...1 servo position setting goes up
        positionFeedback = 1.0 - scaledVoltage;
        //return positionFeedback;
        return measuredVoltage;
    } // getTurretPosition

    /**
     * @return true if the position was set successfully, false if range limited.
     */
    public boolean setTurretAngleP(double targetAngleDegrees )
    {
        // do we need to apply a manual offset to the auto-aim angle?
        targetAngleDegrees += turretManualOffsetP;

        // convert degrees into servo position setting centered around the init position.
        final double targetAngleCounts = -(targetAngleDegrees * TURRET_CTS_PER_DEG) + TURRET_SERVO_INIT;
        double setAngleCounts = targetAngleCounts;
        // make sure it's within our safe range
        setAngleCounts = Math.min(setAngleCounts, TURRET_SERVO_N90); // We should never be below TURRET_SERVO_N90
        setAngleCounts = Math.max(setAngleCounts, TURRET_SERVO_P90); // We should never exceed TURRET_SERVO_P90

        // set both turret servos
        turretServoSetPosition( setAngleCounts );

        // Are we limited from achieving the desired turret angle?
        turretRangeLimited = (Math.abs(targetAngleCounts - setAngleCounts) > 0.0001d);
        return turretRangeLimited;
    } // setTurretAngleP

    /*--------------------------------------------------------------------------------------------*/
    public void updatePinpointFieldPosition() {
        // Request an update from the Pinpoint odometry computer (single I2C read)
        odom.update();
        // Parse for x/y/angle position data
        Pose2D pos = odom.getPosition();  // x,y pos in inch; heading in degrees
        robotGlobalXCoordinatePosition = pos.getX(DistanceUnit.INCH);
        robotGlobalYCoordinatePosition = pos.getY(DistanceUnit.INCH);
        robotOrientationDegrees        = pos.getHeading(AngleUnit.DEGREES);
        // Parse for velocities (inches/sec, degrees/sec)
        robotGlobalXvelocity = odom.getVelX(DistanceUnit.INCH);
        robotGlobalYvelocity = odom.getVelY(DistanceUnit.INCH);
        robotAngleVelocity   = odom.getHeadingVelocity(UnnormalizedAngleUnit.DEGREES);
        // Currently unused:
        // - Status         = odom.getDeviceStatus()
        // - Reference Rate = odom.getFrequency()
    } // updatePinpointFieldPosition

    /*--------------------------------------------------------------------------------------------*/
    // This function lets us update the Pinpoint odometry X,Y location 
    public void setPinpointFieldPosition( double X, double Y ) {
        odom.setPosX(X, DistanceUnit.INCH);
        odom.setPosY(Y, DistanceUnit.INCH);
        robotGlobalXCoordinatePosition = X;
        robotGlobalYCoordinatePosition = Y;

        turretManualOffsetP = 0.0; // we've updated; reset manual offset to zero
    } // setPinpointFieldPosition

    /*--------------------------------------------------------------------------------------------*/
    /**
     * Empirical flight time of the ball in the air (seconds) versus distance to goal.
     * Replace this placeholder with your own curve fit from stationary-shot testing.
     * Example values:
     *   - ~40 inches (close) → ~0.35 s
     *   - ~80 inches (mid)   → ~0.45 s
     *   - ~120 inches (far)  → ~0.55 s
     */
    private double getFlightTime(double distanceInches) {
        // TODO: Replace with your own polynomial / lookup from video analysis.
        // This linear approximation is a reasonable starting point.
        return 0.25 + 0.0025 * distanceInches;   // tune coefficients as needed
        // Alternative simple constant (if you prefer):
        // return 0.45;
    }

    /*--------------------------------------------------------------------------------------------*/
    public double getShootDistance(Alliance alliance) {
        double currentX = robotGlobalXCoordinatePosition;
        double currentY = robotGlobalYCoordinatePosition;
        // Positions for targets based on values from ftc2025DECODE.fmap
        double targetX = (alliance == Alliance.BLUE)? +60.0 : +60.0;  // 6ft = 72"
        double targetY = (alliance == Alliance.BLUE)? +60.0 : -60.0;  // 6ft = 72"
        // Compute distance to target point inside the goal
        double deltaX = targetX - currentX;
        double deltaY = targetY - currentY;
        double distance = Math.sqrt( Math.pow(deltaX,2) + Math.pow(deltaY,2) );
        return distance;
    } // getShootDistance

    /*--------------------------------------------------------------------------------------------*/
    // Convert distance from goal (inches) into a power setting for our shooter motors.
    // Four our shooter and field layout, the value should be between 0.45 and 0.59
    public double computeShooterPower(double x) {
        // power = 0.051 + (-2.53E-03)x + 3.9E-05x^2 + -1.21E-07x^3
        double shooterPower = 0.51 + -2.53E-3 * x + 3.9E-5 * Math.pow(x,2) + -1.21E-7 * Math.pow(x,3);
        shooterPower = Math.max(shooterPower, 0.45); // We should never be below 0.45
        shooterPower = Math.min(shooterPower, 0.60); // We should never exceed 0.60
        return shooterPower;
    } // computeShooterPower

    // Compute the expected shooter motor velocity [ticks/sec] for the specified power setting
    private double computeShooterVelocity(double shooterMotorsSet) {
        // velocity = -43396x^3 + 69296x^2 - 34252x + 6395.3
        double x = shooterMotorsSet;
        double velocity = 6395.3 + (-34252 * x) + (69296 * Math.pow(x,2)) + (-43396 * Math.pow(x,3));
        velocity = Math.max(velocity, 1040); // We should never be below 1040
        velocity = Math.min(velocity, 1400); // We should never exceed 1400
        return velocity;
    } // computeShooterVelocity

    /*--------------------------------------------------------------------------------------------*/
    public double getShootAngleDeg(Alliance alliance) {
        double targetX = calculateShootTargetX(alliance);
        double targetY = calculateShootTargetY(alliance);
        // Compute distance to target point inside the goal
        double deltaX = targetX - robotGlobalXCoordinatePosition;
        double deltaY = targetY - robotGlobalYCoordinatePosition;
        // Compute the angle assuming the robot is facing forward at 0 degrees
        double targetFromStraight = Math.toDegrees( Math.atan2(deltaY,deltaX) );
        // Adjust for the current robot orientation
        double shootAngle = targetFromStraight - robotOrientationDegrees;
        return shootAngle;
    } // getShootAngleDeg

    /*--------------------------------------------------------------------------------------------*/
    private double calculateShootTargetX(Alliance alliance) {
        boolean nearSide = (alliance == Alliance.BLUE) ?
                robotGlobalYCoordinatePosition >= 0 : robotGlobalYCoordinatePosition <= 0;

        // Near Shooting Zone
        if(robotGlobalXCoordinatePosition > 42) {
            if(nearSide) {
                return (alliance == Alliance.BLUE)? +60.0 : +60.0;
            } else {
                return (alliance == Alliance.BLUE) ? +60.0 : +60.0;
            }
        }
        // Mid Shooting Zone
        if(robotGlobalXCoordinatePosition > -10) {
            if(nearSide) {
                return (alliance == Alliance.BLUE)? +60.0 : +60.0;
            } else {
                return (alliance == Alliance.BLUE) ? +60.0 : +60.0;
            }
        }
        // Far Shooting Zone
        if(nearSide) {
            return (alliance == Alliance.BLUE)? +60.0 : +60.0;
        } else {
            return (alliance == Alliance.BLUE) ? +60.0 : +60.0;
        }
    }// calculateShootTargetX

    /*--------------------------------------------------------------------------------------------*/
    private double calculateShootTargetY(Alliance alliance) {
        boolean nearSide = (alliance == Alliance.BLUE) ?
                robotGlobalYCoordinatePosition >= 0 : robotGlobalYCoordinatePosition <= 0;

        // Near Shooting Zone
        if(robotGlobalXCoordinatePosition > 42) {
            if(nearSide) {
                return (alliance == Alliance.BLUE)? +60.0 : -58.0;
            } else {
                return (alliance == Alliance.BLUE)? +60.0 : -58.0;
            }
        }
        // Mid Shooting Zone
        if(robotGlobalXCoordinatePosition > -10) {
            if(nearSide) {
                return (alliance == Alliance.BLUE)? +60.0 : -58.0;
            } else {
                return (alliance == Alliance.BLUE)? +60.0 : -58.0;
            }
        }
        // Far Shooting Zone
        if(nearSide) {
            return (alliance == Alliance.BLUE)? +60.0 : -58.0;
        } else {
            return (alliance == Alliance.BLUE)? +60.0 : -58.0;
        }
    } // calculateShootTargetY

    /*--------------------------------------------------------------------------------------------*/
/*
    void processTurretAutoAim() {

        Alliance alliance = (blueAlliance) ? Alliance.BLUE : Alliance.RED;

        // ----------------------------------------------------------------------------
        // 1. Predict where the robot (and shooter) will be when the ball actually exits
        // ----------------------------------------------------------------------------
        double X_pred = robotGlobalXCoordinatePosition + robotGlobalXvelocity * TSHOOT_SECONDS;
        double Y_pred = robotGlobalYCoordinatePosition + robotGlobalYvelocity * TSHOOT_SECONDS;
        double Angle_pred = robotOrientationDegrees + robotAngleVelocity * TSHOOT_SECONDS;

        // ----------------------------------------------------------------------------
        // 2. Initial flight-time guess (using predicted position)
        // ----------------------------------------------------------------------------
        double initialDistance = getDistanceToTarget(X_pred, Y_pred, alliance);
        double T_flight = getFlightTime(initialDistance);

        // Launch-point velocity in global frame.
        // (We use the robot-center velocity directly. If your shooter exit is offset
        // from the odometry center, you can add the rotational term here:
        //    double omegaRad = Math.toRadians(robotAngleVelocity);
        //    double rX_global = ... (rotate your shooter offset by current heading)
        //    Vx_lp += -omegaRad * rY_global;
        //    Vy_lp += +omegaRad * rX_global;
        // For most turret designs the effect is small, so we keep it simple.)
        double Vx_lp = robotGlobalXvelocity;
        double Vy_lp = robotGlobalYvelocity;

        // ----------------------------------------------------------------------------
        // 3. Iterate to find the virtual goal position (velocity compensation)
        // ----------------------------------------------------------------------------
        double virtualGx = 0.0;
        double virtualGy = 0.0;
        double D_virtual = initialDistance;

        for (int i = 0; i < VELOCITY_COMPENSATION_ITERATIONS; i++) {
            double targetX = (alliance == Alliance.BLUE) ? 60.0 : 60.0;
            double targetY = (alliance == Alliance.BLUE) ? 60.0 : -60.0;

            // Virtual goal = real goal - (launch velocity × flight time)
            virtualGx = targetX - Vx_lp * T_flight;
            virtualGy = targetY - Vy_lp * T_flight;

            // New distance from predicted robot position to the virtual goal
            double deltaX = virtualGx - X_pred;
            double deltaY = virtualGy - Y_pred;
            D_virtual = Math.sqrt(deltaX * deltaX + deltaY * deltaY);

            // Update flight-time estimate with the new virtual distance
            T_flight = getFlightTime(D_virtual);
        }

        // ----------------------------------------------------------------------------
        // 4. Use the EXACT same stationary polynomial on the virtual distance
        //    (this is the magic - no new curve fit needed!)
        // ----------------------------------------------------------------------------
        double shooterPower = computeShooterPower(D_virtual);

        // ----------------------------------------------------------------------------
        // 5. Compute turret angle to the virtual goal from the predicted robot heading
        // ----------------------------------------------------------------------------
        double virtualDeltaX = virtualGx - X_pred;
        double virtualDeltaY = virtualGy - Y_pred;
        double targetFromStraight = Math.toDegrees(Math.atan2(virtualDeltaY, virtualDeltaX));
        double odoShootAngleDeg = targetFromStraight - Angle_pred;

        // ----------------------------------------------------------------------------
        // 6. Command the hardware (exactly like before)
        // ----------------------------------------------------------------------------
        setTurretAngle(odoShootAngleDeg);
        shooterMotorsSetPower(shooterPower);
    } // processTurretAutoAim
*/

    /*--------------------------------------------------------------------------------------------*/
    public double computeAxonPos( double measuredVoltage )
    {
        final double MAX_ANALOG_VOLTAGE = 3.3;    // 3.3V maximum analog feedback output
        double Vscale  = 1.18;
        double Poffset = -0.077;
        double measuredPos = ((measuredVoltage * Vscale) / MAX_ANALOG_VOLTAGE) + Poffset;
        return measuredPos;
    } // computeAxonPos

    /* ========== ONLY USED FOR CONTINUOUS ROTATION MODE SPINDEXING! ==========

    public double computeSpindexerError(double targetDeg, double actualDeg) {
        // Shortest angular error considering wrap-around at 360°
        double diff = targetDeg - actualDeg;
        // Normalize to -180..+180
        while (diff > 180) diff -= 360;
        while (diff <= -180) diff += 360;
        return diff;
    } // getSpindexerError

    double spindexerProportionalControl(double errorDeg) {
        final double MIN_POWER_TO_ROTATE = 0.08; // 8% servo power
        double rawPower;
        if (Math.abs(errorDeg) <= 1.5 )  {
            return 0.0;  // we're within our 3deg tolerance; stop
        }
        // If we're far away, scale with a higher proportional control
        if( Math.abs(errorDeg) >= 60.0 )
            rawPower = errorDeg * 0.008;   // 120deg error = 0.97 power
        else
            rawPower = errorDeg * 0.004;   // 60deg error = 0.24 power
        // Ensure minimum power to overcome stiction
        if( Math.abs(rawPower) < MIN_POWER_TO_ROTATE ) {
            rawPower = Math.signum(rawPower) * MIN_POWER_TO_ROTATE;
        }
        return Range.clip(rawPower, -0.97, 0.97 );
    } // spindexerProportionalControl

    public void processSpindexerControl() {
        // read current angle (0 to 360)
        double currentDegrees = getSpindexerAngle();
        // compute angular error from our target
        double error = computeSpindexerError(currentSpindexerTarget.degrees, currentDegrees);
        // convert the angular error to a proportional servo power
        spindexerPowerSetting = spindexerProportionalControl(error);
        spinServoCR.setPower( spindexerPowerSetting );
    } // processSpindexerControl


    /*--------------------------------------------------------------------------------------------*/

    /***
     *
     * waitForTick implements a periodic delay. However, this acts like a metronome with a regular
     * periodic tick.  This is used to compensate for varying processing times for each cycle.
     * The function looks at the elapsed cycle time, and sleeps for the remaining time interval.
     *
     * @param periodMs  Length of wait cycle in mSec.
     */
    public void waitForTick(long periodMs) {

        long  remaining = periodMs - (long)period.milliseconds();

        // sleep for the remaining portion of the regular cycle period.
        if (remaining > 0) {
            try {
                sleep(remaining);
            } catch (InterruptedException e) {
                Thread.currentThread().interrupt();
            }
        }

        // Reset the cycle clock for the next pass.
        period.reset();
    } /* waitForTick() */

} /* HardwareBuzzBot */
