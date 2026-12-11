package frc.robot.subsystems.drive;


import com.revrobotics.PersistMode;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.FeedbackSensor;
import com.revrobotics.spark.SparkAnalogSensor;
import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.spark.SparkFlex;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkBase.ControlType;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.units.Units;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import frc.robot.constants.DriveConstants.TurnMotorConstants;

import com.revrobotics.spark.config.SparkFlexConfig;

/**
 * Closed loop runs in the flex on the vortex's internal encoder. The thrifty is only used to seed it,
 * because the thrifty has a ~10 deg blind band near the top of its range (see TurnMotorConstants).
 *
 * Seeding happens while the robot is disabled and the module is still, only when the thrifty reading is
 * outside the blind band, and again if the flex resets. If a module was never seeded by the time the
 * robot enables, it gets seeded anyway with a warning (worst case ~10 deg off until the next disable).
 */
public class TurnMotor {
    private static final double kSeedMaxVelocityRadPerSec = 0.1;
    //two analog samples in a row have to agree this closely, which throws out the single-sample spikes at the wrap
    private static final double kSeedMaxJumpRad = Math.toRadians(1);

    private SparkFlex m_motor;
    private SparkClosedLoopController m_closedLoopController;
    private SparkAnalogSensor m_absoluteEncoder;
    private RelativeEncoder m_motorEncoder;
    private String m_name;
    private Rotation2d m_offset;

    private boolean m_seeded = false;
    private double m_lastAnalogRad = Double.NaN;

    public TurnMotor (String name, int motorID, boolean inverted, Rotation2d offset) {
        m_motor = new SparkFlex(motorID, MotorType.kBrushless);
        m_closedLoopController = m_motor.getClosedLoopController();
        m_absoluteEncoder = m_motor.getAnalog();
        m_motorEncoder = m_motor.getEncoder();
        m_name = name;
        m_offset = offset;

        SparkFlexConfig motorConfig = new SparkFlexConfig();

        motorConfig
            .idleMode(IdleMode.kBrake)
            .smartCurrentLimit(TurnMotorConstants.kCurrentLimit);
        motorConfig.analogSensor
            //phases the thrifty to the motor. the sweep showed both count up together with this false
            .inverted(inverted)
            .positionConversionFactor(TurnMotorConstants.kPositionConversionFactor.in(Units.Radians))
            .velocityConversionFactor(TurnMotorConstants.kVelocityConversionFactor.in(Units.RadiansPerSecond));
        motorConfig.encoder
            .positionConversionFactor(TurnMotorConstants.kMotorPositionConversionFactor)
            .velocityConversionFactor(TurnMotorConstants.kMotorVelocityConversionFactor);
        motorConfig.closedLoop
            .feedbackSensor(FeedbackSensor.kPrimaryEncoder)
            .pid(
                TurnMotorConstants.PID.kP,
                TurnMotorConstants.PID.kI,
                TurnMotorConstants.PID.kD
            )
            .outputRange(-1, 1)
            //the internal encoder counts past 2pi forever, wrapping makes the flex take the short way around
            .positionWrappingEnabled(true)
            .positionWrappingInputRange(-Math.PI, Math.PI);

        m_motor.configure(motorConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
        m_motor.clearFaults();
    }

    /** Module angle relative to the robot, from the vortex encoder. */
    public Rotation2d getAngle(){
        return Rotation2d.fromRadians(MathUtil.angleModulus(m_motorEncoder.getPosition()));
    }

    /** Takes an angle relative to the robot. */
    public void setAngle(Rotation2d targetAngle){
        m_closedLoopController.setSetpoint(targetAngle.getRadians(), ControlType.kPosition);
    }

    public Rotation2d getTargetAngle(){
        return Rotation2d.fromRadians(m_closedLoopController.getSetpoint());
    }

    /** Thrifty angle relative to the robot (offset applied). Only trustworthy outside the blind band. */
    public Rotation2d getAbsoluteAngle(){
        return Rotation2d.fromRadians(m_absoluteEncoder.getPosition()).minus(m_offset);
    }

    public boolean isSeeded(){
        return m_seeded;
    }

    private boolean analogInGoodRange(){
        double volts = m_absoluteEncoder.getVoltage();
        return volts > TurnMotorConstants.kAnalogSeedMinVolts && volts < TurnMotorConstants.kAnalogSeedMaxVolts;
    }

    private void seedFromAbsolute(){
        m_motorEncoder.setPosition(getAbsoluteAngle().getRadians());
        m_seeded = true;
    }

    /** Call every loop. Decides when the thrifty is safe to copy into the vortex encoder. */
    private void updateSeed(){
        double analog = m_absoluteEncoder.getPosition();
        boolean steady = !Double.isNaN(m_lastAnalogRad)
            && Math.abs(MathUtil.angleModulus(analog - m_lastAnalogRad)) < kSeedMaxJumpRad;
        m_lastAnalogRad = analog;

        if (m_motor.getStickyWarnings().hasReset) {
            //flex rebooted (brownout etc), its encoder went back to 0
            m_motor.clearFaults();
            m_seeded = false;
            DriverStation.reportWarning(m_name + " turn flex reset, reseeding from thrifty", false);
        }

        boolean still = Math.abs(m_motorEncoder.getVelocity()) < kSeedMaxVelocityRadPerSec;
        boolean canSeed = steady && still && analogInGoodRange();

        if (DriverStation.isDisabled() || !m_seeded) {
            if (canSeed) {
                seedFromAbsolute();
            } else if (!m_seeded && DriverStation.isEnabled()) {
                //enabled with no good reading yet, a reading in the blind band is still better than 0
                DriverStation.reportWarning(m_name + " seeded from thrifty inside its blind band, may be ~10 deg off until next disable", false);
                seedFromAbsolute();
            }
        }
    }

    //live tuning only: don't reset or persist, so a power cycle falls back to the constants
    public void setPID(double p, double i, double d){
        SparkFlexConfig pidConfig = new SparkFlexConfig();
        pidConfig.closedLoop.pid(p, i, d);
        m_motor.configure(pidConfig, ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters);
    }

    public double getP(){
        return m_motor.configAccessor.closedLoop.getP();
    }

    public double getI(){
        return m_motor.configAccessor.closedLoop.getI();
    }

    public double getD(){
        return m_motor.configAccessor.closedLoop.getD();
    }

    public double getAppliedOutput(){
        return m_motor.getAppliedOutput();
    }

    public double getOutputCurrent(){
        return m_motor.getOutputCurrent();
    }

    public double encoderVoltageCheck() {
        return m_absoluteEncoder.getVoltage();
    }

    public void periodic() {
        updateSeed();

        SmartDashboard.putNumber(m_name + " Voltage" , encoderVoltageCheck());
        SmartDashboard.putNumber(m_name + "RawAngle", m_absoluteEncoder.getPosition());
        SmartDashboard.putNumber(m_name + "Angle", getAngle().getRadians());
        SmartDashboard.putNumber(m_name + "Degrees", getAngle().getDegrees());
        SmartDashboard.putNumber(m_name + "SetpointRad", m_closedLoopController.getSetpoint());
        //vortex vs thrifty. should sit near 0 except when the thrifty is in its blind band
        SmartDashboard.putNumber(m_name + "AbsMinusVortexDeg", getAbsoluteAngle().minus(getAngle()).getDegrees());
        SmartDashboard.putBoolean(m_name + "Seeded", m_seeded);
    }
}
