package frc.robot.subsystems;

import static edu.wpi.first.units.Units.Volts;
import static frc.robot.Constants.ShooterConstants.*;
import static frc.robot.RangerHelpers.*;

import java.util.regex.Matcher;

import com.ctre.phoenix6.configs.*;
import com.ctre.phoenix6.controls.*;
import com.ctre.phoenix6.hardware.*;
import com.ctre.phoenix6.signals.*;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.filter.Debouncer;
import edu.wpi.first.math.filter.Debouncer.DebounceType;
import edu.wpi.first.util.sendable.SendableBuilder;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.*;
import frc.robot.RobotContainer;
import frc.robot.fuelPerSecond;
import lombok.Getter;
import lombok.Setter;

/** Shooter Subsystem. */
public class Shooter extends SubsystemBase {
  private final TalonFX m_FlywheelLeftLeader;
  private final TalonFX m_FlywheelRightFollower;


  @Getter @Setter private boolean shooting = false;
  private boolean shootingDebounced = false;

  @Getter private boolean reversing = false;
  
  private final TalonFX m_Turret;
  private final CANcoder m_TurretCANcoder;

  private fuelPerSecond fps = new fuelPerSecond();

  private final CANrange m_MagazineSensor = new CANrange(kCANRangeID);
  private final CANrangeConfiguration magazineSensorConfig = new CANrangeConfiguration();

  private final Debouncer shootingDebouncer = new Debouncer(3, DebounceType.kRising);
  private final Debouncer magazineSensorDebouncer = new Debouncer(3, DebounceType.kFalling);
  private final Debouncer fuelPerSecondDebouncer = new Debouncer(.01);
  // private final Debouncer currentDebouncer = new Debouncer(0.167, DebounceType.kBoth);

  private final TalonFX m_Magazine;

  private double targetDist =0;

  private double turretSetpoint = 0;

  private double targetTheta = 0;

  private double distanceTrim = 0;
  private double angularTrim = 0;

  private boolean isShootingByCANrange = false;
  // private boolean isShootingByCurrent = false;  
  
  private enum flywheelStates {
    IDLE,
    SHOOT
  };

  private flywheelStates currentState = flywheelStates.IDLE;
  // create a Motion Magic request, voltage output


  //private final PositionVoltage m_HoodVoltage = new PositionVoltage(0).withSlot(0);

  //private @Getter double m_FlywheelOutputDutyCycle = 0;
  private @Getter long m_TurretAngle = 0; // Use Radians, 0 is from the front of the robot

  private final VelocityVoltage flyWheelVelocityVoltage = new VelocityVoltage(10);
  private final VelocityVoltage magazineVelocityVoltage = new VelocityVoltage(0);
  private final PositionVoltage turretOut = new PositionVoltage(0);

  /** Shooter Subsystem. */
  public Shooter() {
    m_FlywheelLeftLeader = new TalonFX(kFlywheelLeftMotorID);
    m_FlywheelRightFollower = new TalonFX(kFlywheelRightMotorID);
    m_Turret = new TalonFX(kTurretMotorID);
    m_TurretCANcoder = new CANcoder(kTurretCANcoderID);
    m_Magazine = new TalonFX(kMagazineMotorID);

    TalonFXConfiguration flywheelConfig = new TalonFXConfiguration();
    flywheelConfig.Slot0.kS = kFlywheelkS;
    flywheelConfig.Slot0.kV = kFlywheelkV;
    flywheelConfig.Slot0.kP = kFlywheelkP;//.000175;  
    flywheelConfig.Slot0.kI = kFlywheelkI;
    flywheelConfig.Slot0.kD = kFlywheelkD;
    flywheelConfig.Slot0.kA = kFlywheelkA;
    flywheelConfig.Voltage
        .withPeakForwardVoltage(Volts.of(kFlywheelPeakVoltage))
        .withPeakReverseVoltage(Volts.of(-1 * kFlywheelPeakVoltage));
    flywheelConfig.MotorOutput.NeutralMode = NeutralModeValue.Coast;
    setupTalonFx(m_FlywheelLeftLeader, flywheelConfig);
    m_FlywheelRightFollower.setControl(new Follower(m_FlywheelLeftLeader.getDeviceID(), MotorAlignmentValue.Aligned));

    TalonFXConfiguration turretConfig = new TalonFXConfiguration();
    turretConfig.Slot0.kS = kTurretkS;
    turretConfig.Slot0.kV = kTurretkV;
    turretConfig.Slot0.kA = kTurretkA;
    turretConfig.Slot0.kP = kTurretkP;
    turretConfig.Slot0.kI = kTurretkI;
    turretConfig.Slot0.kD = kTurretkD;
    turretConfig.Voltage
        .withPeakForwardVoltage(Volts.of(kTurretPeakVoltage))
        .withPeakReverseVoltage(Volts.of(-1 * kTurretPeakVoltage));
    turretConfig.Feedback.FeedbackSensorSource = FeedbackSensorSourceValue.RemoteCANcoder;
    turretConfig.Feedback.FeedbackRemoteSensorID = kTurretCANcoderID;
    //turretConfig.Feedback.SensorToMechanismRatio =-1;
    turretConfig.MotorOutput.Inverted = InvertedValue.Clockwise_Positive;
    var motionMagicConfigs = turretConfig.MotionMagic;
    motionMagicConfigs.MotionMagicCruiseVelocity = kTurretMMCruiseVelocity; 
    motionMagicConfigs.MotionMagicAcceleration = kTurretMMAcceleration; 
    motionMagicConfigs.MotionMagicJerk = kTurretMMJerk;
    //CANcoderConfigurator turretCANcoderConfigurator = m_TurretCANcoder.getConfigurator();
    m_TurretCANcoder.getConfigurator().apply(kTurretCANcoderMagnetSensorConfigs);
    //retryConfigApply(() -> turretCANcoderConfigurator.apply(kTurretCANcoderMagnetSensorConfigs)); 
    setupTalonFx(m_Turret, turretConfig);

    SoftwareLimitSwitchConfigs turretSwitchConfigs = new SoftwareLimitSwitchConfigs();
    turretSwitchConfigs.ForwardSoftLimitThreshold = kTurretSwitchForwardLimit;
    turretSwitchConfigs.ReverseSoftLimitThreshold = kTurretSwitchReverseLimit;
    turretSwitchConfigs.ForwardSoftLimitEnable = true;
    turretSwitchConfigs.ReverseSoftLimitEnable = true;
    m_Turret.getConfigurator().apply(turretSwitchConfigs);
    
    m_Turret.getConfigurator().apply(motionMagicConfigs);

    m_TurretCANcoder.getConfigurator().apply(kTurretCANcoderMagnetSensorConfigs);
    

    TalonFXConfiguration magazineConfig = new TalonFXConfiguration();
    magazineConfig.Slot0.kS = kMagazinekS;
    magazineConfig.Slot0.kV = kMagazinekV;
    magazineConfig.Slot0.kA = kMagazinekA;
    magazineConfig.Slot0.kP = kMagazinekP;  
    magazineConfig.Slot0.kI = kMagazinekI;
    magazineConfig.Slot0.kD = kMagazinekD;
    magazineConfig.Voltage
        .withPeakForwardVoltage(Volts.of(kMagazinePeakVoltage))
        .withPeakReverseVoltage(Volts.of(-1 * kMagazinePeakVoltage));
    magazineConfig.MotorOutput.Inverted = InvertedValue.Clockwise_Positive;
    retryConfigApply(() -> m_Magazine.getConfigurator().apply(magazineConfig));

    magazineSensorConfig.ProximityParams.ProximityThreshold =.13;
    magazineSensorConfig.ProximityParams.MinSignalStrengthForValidMeasurement = 2000;
    magazineSensorConfig.ToFParams.UpdateMode = UpdateModeValue.ShortRange100Hz;
    m_MagazineSensor.getConfigurator().apply(magazineSensorConfig);
  }

  @Override
  public void periodic() {
    SmartDashboard.putData(this);

    targetTheta = (RobotContainer.getDrivetrain().getTargetTheta());
    targetDist = RobotContainer.getDrivetrain().getTargetDist();

    
    
    setTurretAngle(targetTheta,shooting);

    shootingDebounced = shootingDebouncer.calculate(shooting);
    isShootingByCANrange = magazineSensorDebouncer.calculate(m_MagazineSensor.getIsDetected().getValue());

    fps.update(shooting,fuelPerSecondDebouncer.calculate(m_MagazineSensor.getIsDetected().getValue()));
    // isShootingByCurrent = currentDebouncer.calculate(Math.abs(m_Magazine.getStatorCurrent().getValueAsDouble()) > kMagazineJamThreshold);

    m_Turret.setControl(turretOut.withPosition(MathUtil.clamp(turretSetpoint,kTurretSwitchReverseLimit,kTurretSwitchForwardLimit))
    //.withFeedForward(getTurretFFCorrection() + getTurretGyroFFCorrection())
    .withVelocity(getTurretTrackingRate()));
    m_FlywheelLeftLeader.setControl(flyWheelVelocityVoltage.withSlot(0));
    m_Magazine.setControl(magazineVelocityVoltage.withSlot(0));
  }
  
  private double lastTargetTheta = 0;
  private double getTurretFFCorrection(){
    double omegaFF = MathUtil.angleModulus(targetTheta - lastTargetTheta) / .02;
    lastTargetTheta = targetTheta;
    return MathUtil.clamp(kTurretCorrectionkV * omegaFF + kTurretCorrectionkS * Math.signum(omegaFF),-2,2);
  }
  /**
   * Gets the feedforward correction for the turret due to the angular momentum of the flywheels
   * @return Feedfoward in volts
   */
  private double getTurretGyroFFCorrection(){
    return MathUtil.clamp(kTurretGyroCorrection * getTurretVelocity() * getFlywheelRPS(),-4,4);
  }

/**
 * gets turret rps
 * @return turret rps
 */
  private double getTurretVelocity(){
    return m_Turret.getVelocity().getValueAsDouble();
  }

  public boolean sanityCheck(){
    return m_Turret.isConnected() 
    && m_FlywheelLeftLeader.isConnected() 
    && m_FlywheelRightFollower.isConnected()
    && m_Magazine.isConnected()
    && m_TurretCANcoder.isConnected();
  }

  @Override
  public void initSendable(SendableBuilder builder) {
    super.initSendable(builder);

    builder.addDoubleProperty("Distance trim", 
    ()->distanceTrim, null);
    builder.addDoubleProperty("Angular trim",
    ()->angularTrim
    ,null);

    builder.addDoubleProperty("Shooter actual setpoint", ()->flyWheelVelocityVoltage.Velocity,null);

    // builder.addDoubleProperty("tangent offset",
    // this::getTurretTangentOffset,
    // null);

    // builder.addDoubleProperty("Feedforward correct",
    // this::getTurretFFCorrection,
    // null
    // );
    // builder.addDoubleProperty("Flywheel rps",
    //   this::getFlywheelRPS,
    //   null
    // );
    builder.addDoubleProperty("distance rps",
    ()->getVeloRPS(getExitVelo()),
    null);
    // builder.addDoubleProperty("Commanded flywheel rps",
    //   ()->flyWheelVelocityVoltage.Velocity
    //   ,null);
    builder.addDoubleProperty("turret angle",
      this::getTurretAngle,
      null);

    builder.addDoubleProperty("Fuel Per Second",
    ()->fps.getRate(),
    null);

    builder.addDoubleProperty("average rate",
    ()->fps.getAverage(),
     null);
    // builder.addDoubleProperty("Turret Encoder Output",
    //   ()->m_TurretCANcoder.getAbsolutePosition().getValueAsDouble(),
    //   null);
    builder.addDoubleProperty("turret error",
      ()->m_Turret.getClosedLoopError().getValueAsDouble(),
      null);
    // builder.addDoubleProperty("turret setpoint",
    //   ()->turretSetpoint,
    //   null);
    // builder.addDoubleProperty("Shooter hub theta",
    //   ()-> targetTheta,
    //   null);
    // builder.addDoubleProperty("Distance",()->targetDist,
    // null);
     builder.addDoubleProperty("flywheel direct output",
     ()->m_FlywheelLeftLeader.get(),
     null);
     builder.addDoubleProperty("flywheel error", 
     ()->m_FlywheelLeftLeader.getClosedLoopError().getValueAsDouble(),
      null);
     builder.addBooleanProperty("ready to shoot",
     this::readyToShoot,
     null);
    //  builder.addDoubleProperty("magazine output",
    //  ()->m_Magazine.get(),
    //  null);
    // builder.addDoubleProperty("magazine rps",
    // this::getMagazineRPS, null);
    // builder.addDoubleProperty("magazine current",
    //  ()->m_Magazine.getStatorCurrent().getValueAsDouble(),
    //   null);

    // builder.addBooleanProperty("CANrange detection (w/o debouncer)",
    //   () -> m_MagazineSensor.getIsDetected().getValue(),
    //   null);
    // builder.addDoubleProperty("CANrange signal strength",
    //   () -> m_MagazineSensor.getSignalStrength().getValue(),
    //   null);
    // builder.addDoubleProperty("CANrange distance measurement",
    //   () -> m_MagazineSensor.getDistance().getValueAsDouble(),
    //   null);
    // builder.addBooleanProperty("Is shooting (CANrange)",
    //   () -> isShootingByCANrange(),
    //   null);
    // builder.addBooleanProperty("Is shooting (Magazine current)",
    //   () -> isShootingByCurrent(),
    //   null);

  } 

/**
 * gets the needed exit velocity of the ball to reach the goal
 * @return velocity in m/s
 */
private double getExitVelo(){
      return MathUtil.clamp(-RobotContainer.getDrivetrain().getPolarVelocity().getX() * 2.5,-.5,10)
      + targetDist * 2 //1.88 Needs to be tuned //2
      +5.4;//5.425;//5.35
}
/**
 * gets the angle needed to add to the turret setpoint to account for tangential velocity around the target
 * @return the angle needed to add ccw positive, radians
 */
public double getTurretTangentOffset(){
  double vT = RobotContainer.getDrivetrain().getPolarVelocity().getY();
  double vBallH = getExitVelo() * Math.cos(Math.PI / 3);
  return kTurretLeadGain * Math.asin(MathUtil.clamp(vT / vBallH, -1, 1));
}
/**
 * turns the needed exit velocity in m/s to rps for motor control, added multiplier to account for slip
 * @param velo
 * @return
 */
private double getVeloRPS(double velo){
  return MathUtil.clamp((velo)/(Math.PI*kFlywheelRadius) * kFlywheelRPMMult,-80,90); // Max increased from 90
}
/**
 * gets the current 
 *  angle, 0 rad is straight forwards towards the intake [-pi,pi]
 * @return current turret angle, radians
 */


public double getTurretAngle(){
    
    double rawAngle = m_Turret.getPosition().getValueAsDouble() * 2 * Math.PI;
    double shiftedAngle = rawAngle + Math.PI/2;
    double wrapped = MathUtil.angleModulus(shiftedAngle);

    return wrapped;
}

public void trimRight(){
  angularTrim -=.01;
}
public void trimLeft(){
  angularTrim +=.01;
}
public void resetAngularTrim(){
  angularTrim =0;
}

public void trimFurther(){
  distanceTrim +=.1;
}
public void trimCloser(){
  distanceTrim -=.1;
}
public void resetDistanceTrim(){
  distanceTrim =0;
}

/**
 * sets the turret setpoint
 * @param angle in radians [-pi,pi]
 * @param tangentAdjust whether or not to include tangential velocity adjustments
 */
public void setTurretAngle(double angle,boolean tangentAdjust){
  //turretSetpoint = (angle + (tanjentAdjust ? getTurretTangentOffset() : 0)) /(2*Math.PI);
  // 1. Offset for turret encoder zero (pi/2 left)
    double desiredAngle =angle - Math.PI / 2;
    // 2. Wrap math cleanly (optional)
    desiredAngle = MathUtil.angleModulus(desiredAngle + (tangentAdjust ? getTurretTangentOffset() : 0));
    turretSetpoint = desiredAngle / (2*Math.PI) + angularTrim;
}

/**
 * gets flywheel rps
 * @return velocity of flywheel in rps
 */
  public double getFlywheelRPS(){
    return m_FlywheelLeftLeader.getVelocity().getValueAsDouble();
  }

  public Command idleFlywheel(){
    //return new InstantCommand(()->m_FlywheelOutputDutyCycle = kFlywheelIdleSpeed,this);
    return Commands.runOnce(() -> flyWheelVelocityVoltage.Velocity = kFlywheelIdleSpeed, this);
  }
  public Command runFlywheel(){
    return Commands.runOnce(() -> flyWheelVelocityVoltage.Velocity = getVeloRPS(getExitVelo()+distanceTrim), this);
  }

  /** Sets the flywheel and hood angle to their shot velocity and shot position. */
  public Command shoot() {
      //return runFlywheel().repeatedly().andThen(runMagazine().onlyIf(()->readyToShoot()));
      return runFlywheel().repeatedly().until(()->readyToShoot()).andThen(runMagazine()).andThen(runFlywheel().repeatedly());
  }


  /** Run magazine */
  public Command runMagazine() {
    reversing = false;
    return Commands.runOnce(() -> magazineVelocityVoltage.Velocity = 95, this);
  }

  /** Stop magazine */
  public Command stopMagazine() {
    reversing = false;
    return Commands.runOnce(() -> magazineVelocityVoltage.Velocity = 0.0, this);
  }

  public Command reverseMagazine(){
    reversing = true;
    return Commands.runOnce(()-> magazineVelocityVoltage.Velocity = -95);
  }
  
/**
 * gets flywheel rps
 * @return velocity of flywheel in rps
 */
  public double getMagazineRPS(){
    return m_Magazine.getVelocity().getValueAsDouble();
  }  

  /**
   * Checks whether the shooter has reached its target aiming state.
   *
   * @return true when the shooter is aligned and ready to fire.
   */
 public boolean readyToShoot() {
    return m_TurretCANcoder.getAbsolutePosition().isNear(turretSetpoint,kTurretPositionTolerance) &&
    m_FlywheelLeftLeader.getVelocity().isNear(flyWheelVelocityVoltage.Velocity ,kFlywheelRPSTolerance)
    && m_FlywheelLeftLeader.getVelocity().getValueAsDouble()>20;
  }

  // Flip these if a test shows the turret turning the wrong way
private static final double kStrafeSign = 1.0;
private static final double kSpinSign   = -1.0;
private static final double kMinTrackingDist = 0.5; // m, avoids divide-by-zero up close

/**
 * Rate the turret must turn to stay pointed at the target.
 * @return turret velocity in rotations per second
 */
private double getTurretTrackingRate() {
  var drivetrain = RobotContainer.getDrivetrain();

  // Strafe part: sideways speed around the target / distance
  double vTangential = drivetrain.getPolarVelocity().getY();       // m/s
  double dist = Math.max(targetDist, kMinTrackingDist);           // m
  double strafeRate = kStrafeSign * vTangential / dist;           // rad/s

  // Spin part: undo the robot's rotation
  double omega = drivetrain.getState().Speeds.omegaRadiansPerSecond; // rad/s
  double spinRate = kSpinSign * omega;                            // rad/s

  return (strafeRate + spinRate) / (2 * Math.PI);                 // rot/s
}

  /**
   * Returns if the shooter is shooting based on the CANrange. If the shooter is on and this is false, there is a jam.
   * 
   * @return true when fuel is detected by the CANrange.
   */
  public boolean isShootingByCANrange() {
    return isShootingByCANrange;
  }

  public boolean isJammed() {
    return shootingDebounced && !isShootingByCANrange;
  }
}