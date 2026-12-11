package frc.robot.constants;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.units.Units;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.units.measure.LinearVelocity;

public class DriveConstants {
    //drive is open loop, so this has to be the real wheel speed at 100% duty: vortex free speed through the
    //gearbox, ~6.9 m/s. it was 0.5, which made every m/s and rad/s command ~14x faster than asked
    //(and desaturate clamped any spin over ~75 deg/s to full duty)
    public static final LinearVelocity kMaxVel = Units.MetersPerSecond.of(
        6784.0 / 60 / DriveMotorConstants.kGearRatio * DriveMotorConstants.kWheelDiameter.in(Units.Meters) * Math.PI);
    public static final AngularVelocity kMaxRotVel = Units.RadiansPerSecond.of(2*Math.PI); //360 deg/s

    public static final class GyroscopeConstants {
        public static final int kCanID = 10;
    }

    public static final class TurnMotorConstants{
        public static final int kCurrentLimit = 60; //matches the CTRE swerve template steer stator limit

        //thrifty output runs 0 to its supply (~5.167V), one module turn. the flex can't read past ~5.0V,
        //so the top ~10 deg of every turn is a blind band where the analog reads wrong
        public static final double kAnalogFullScaleVolts = 5.167;
        //only trust the analog for seeding between these. above the max is the blind band, below the min
        //is the wrap and the 0V reading the flex gives right after it boots
        public static final double kAnalogSeedMinVolts = 0.02; //low end reads fine, this just skips the exact 0V right after the flex boots
        public static final double kAnalogSeedMaxVolts = 4.9;

        //analog volts -> module radians. analog native velocity is V/s, so the same factor gives rad/s
        public static final Angle kPositionConversionFactor = Units.Radians.of(2*Math.PI/kAnalogFullScaleVolts);
        public static final AngularVelocity kVelocityConversionFactor = Units.RadiansPerSecond.of(2*Math.PI/kAnalogFullScaleVolts);

        //MK5i steering is 26:1 (the encoder sweep measured the vortex vs thrifty travel at 1.000)
        public static final double kGearRatio = 26.0;
        //vortex rotations -> module radians. closed loop runs on this, seeded from the thrifty
        public static final double kMotorPositionConversionFactor = 2*Math.PI/kGearRatio;
        //vortex native velocity is RPM
        public static final double kMotorVelocityConversionFactor = kMotorPositionConversionFactor/60;

        public static final class PID {
            //duty per module radian, on the vortex encoder now. 2 = 0.35 duty at 10 deg of error.
            //the vortex encoder has no ADC noise, so this can go higher than the analog loop could; tune with TurnTuning
            public static final double kP = 2;
            public static final double kI = 0;
            //rev kD is duty per (rad per 1ms loop), so 1 is light damping: 0.01 duty at 10 rad/s
            public static final double kD = 1;
        }
    }

    public static final class DriveMotorConstants{
        public static final int kCurrentLimit = 40;

        public static final Distance kWheelDiameter = Units.Inches.of(4);
        public static final double kGearRatio = 5.27; //MK5i R3, same assumption as main. TODO verify (old 0.05678 implied 5.62)

        //motor rotations -> meters of wheel travel
        public static final Distance kPositionConversionFactor = kWheelDiameter.times(Math.PI).div(kGearRatio);
        //native velocity is RPM, so it's the position factor per minute
        public static final LinearVelocity kVelocityConversionFactor =
            Units.MetersPerSecond.of(kPositionConversionFactor.in(Units.Meters) / 60);

        public static final class PID {
            public static final double kP = 0.1;
            public static final double kI = 0;
            public static final double kD = 0;
        }
    }


    public static final class FrontLeftModule {
        public static final int kDriveCANID = 5;
        public static final boolean kDriveInverted = false;

        public static final int kTurnCANID = 6;
        public static final boolean kTurnInverted = false;

        //zeroed 12/10 with a straightedge, bevels out. reads 180 at straight to keep the drive inversions valid
        public static final Rotation2d kOffset = Rotation2d.fromRadians(3.4524);
    }
    public static final class FrontRightModule {
        public static final int kDriveCANID = 3;
        public static final boolean kDriveInverted = false;

        public static final int kTurnCANID = 4;
        public static final boolean kTurnInverted = false;

        public static final Rotation2d kOffset = Rotation2d.fromRadians(1.8072);
    }

    public static final class BackLeftModule {
        public static final int kDriveCANID = 7;
        public static final boolean kDriveInverted = true;

        public static final int kTurnCANID = 8;
        public static final boolean kTurnInverted = false;

        public static final Rotation2d kOffset = Rotation2d.fromRadians(4.1649);
    }

    public static final class BackRightModule {
        public static final int kDriveCANID = 9;
        public static final boolean kDriveInverted = true;

        public static final int kTurnCANID = 2;
        public static final boolean kTurnInverted = false;

        public static final Rotation2d kOffset = Rotation2d.fromRadians(3.0752);
    }

    public static final class kBodyMeasures{
        public static final Distance kWheelBase = Units.Inches.of(21.25);
    }

    public static final SwerveDriveKinematics kKinematics = new SwerveDriveKinematics(
      new Translation2d(
        kBodyMeasures.kWheelBase.div(2), 
        kBodyMeasures.kWheelBase.div(2)),//fl
      new Translation2d(
          kBodyMeasures.kWheelBase.div(2), 
          kBodyMeasures.kWheelBase.div(2).times(-1)),//fr
      new Translation2d(
          kBodyMeasures.kWheelBase.div(2).times(-1), 
          kBodyMeasures.kWheelBase.div(2)),//bl
      new Translation2d(
          kBodyMeasures.kWheelBase.div(2).times(-1),
          kBodyMeasures.kWheelBase.div(2).times(-1)));//br
}
