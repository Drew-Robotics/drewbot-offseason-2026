package frc.robot.controller;

import edu.wpi.first.math.geometry.Rotation2d;

public class DriverController extends Controller{
    private Rotation2d m_driveRot = Rotation2d.fromRadians(0);

    public DriverController (int port) {
        super(port);
    }

    //robot +x is forward, +y is left, rotation is ccw-positive; the xbox sticks report
    //y negative when pushed forward and x positive when pushed right, so both get negated
    public double getDriveX() {
        return applyDeadband(-getLeftY());
    }

    public double getDriveY() {
        return applyDeadband(-getLeftX());
    }

    public double getDriveRotVel() {
        return applyDeadband(-getRightX());
    }

    public double getDriveRot() {
        if(Math.abs(getRightX())>0.1 | Math.abs(getRightY())>0.1) { //only update target rotation if the joystick is being pushed
            m_driveRot = Rotation2d.fromRadians(Math.atan2(-getRightX(), -getRightY()));
        }
        return m_driveRot.getRadians();
    }

    public boolean getYButton() {
        return y().getAsBoolean();
    }

    public boolean getXButton() {
        return x().getAsBoolean();
    }

    public boolean getBButton() {
        return b().getAsBoolean();
    }
}
