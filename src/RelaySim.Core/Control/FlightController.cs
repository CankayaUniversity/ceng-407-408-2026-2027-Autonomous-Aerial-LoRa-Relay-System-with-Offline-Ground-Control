using RelaySim.Core.Math;
using RelaySim.Core.Physics;

namespace RelaySim.Core.Control;

/// <summary>PID gains and limits for the cascaded flight controller.</summary>
public sealed class FlightControllerGains
{
    // Outer loop: position error → velocity command (P only, with speed limits)
    public double PositionKpHorizontal { get; set; } = 0.9;
    public double PositionKpVertical { get; set; } = 1.2;
    public double MaxHorizontalSpeed { get; set; } = 10.0; // m/s
    public double MaxClimbSpeed { get; set; } = 3.0;       // m/s
    public double MaxDescentSpeed { get; set; } = 2.0;     // m/s

    // Velocity loop: velocity error → acceleration command (PID)
    public double VelocityKp { get; set; } = 2.2;
    public double VelocityKi { get; set; } = 0.6;
    public double VelocityKd { get; set; } = 0.05;
    public double VelocityKpVertical { get; set; } = 4.0;
    public double VelocityKiVertical { get; set; } = 1.5;
    public double MaxTiltDeg { get; set; } = 30.0;

    // Attitude loop: attitude error → angular acceleration (PID, rate feedback as D)
    public double AttitudeKp { get; set; } = 120.0;
    public double AttitudeKi { get; set; } = 10.0;
    public double AttitudeKd { get; set; } = 16.0;
    public double YawKp { get; set; } = 25.0;
    public double YawKd { get; set; } = 8.0;
}

/// <summary>
/// Dual cascaded controller: a position/velocity PID produces a desired thrust vector, which
/// defines the attitude set-point for an attitude PID that produces body torques. The motor
/// mixer converts collective thrust + torques into motor speed commands.
/// </summary>
public sealed class FlightController
{
    private readonly QuadrotorDynamics _dyn;
    public FlightControllerGains Gains { get; }

    private readonly Pid _vx, _vy, _vz;
    private readonly Pid _roll, _pitch, _yaw;

    public Vec3 Target { get; set; }
    public double TargetYaw { get; set; }

    /// <summary>Last desired attitude (for telemetry/visualisation).</summary>
    public Quat DesiredAttitude { get; private set; } = Quat.Identity;
    public Vec3 VelocityCommand { get; private set; }

    public FlightController(QuadrotorDynamics dyn, FlightControllerGains? gains = null)
    {
        _dyn = dyn;
        Gains = gains ?? new FlightControllerGains();
        var g = Gains;
        _vx = new Pid(g.VelocityKp, g.VelocityKi, g.VelocityKd) { IntegralLimit = 3, DerivativeFilterTau = 0.05 };
        _vy = new Pid(g.VelocityKp, g.VelocityKi, g.VelocityKd) { IntegralLimit = 3, DerivativeFilterTau = 0.05 };
        _vz = new Pid(g.VelocityKpVertical, g.VelocityKiVertical, 0) { IntegralLimit = 3 };
        _roll = new Pid(g.AttitudeKp, g.AttitudeKi, g.AttitudeKd) { IntegralLimit = 0.3 };
        _pitch = new Pid(g.AttitudeKp, g.AttitudeKi, g.AttitudeKd) { IntegralLimit = 0.3 };
        _yaw = new Pid(g.YawKp, 0, g.YawKd);
    }

    public void Reset()
    {
        _vx.Reset(); _vy.Reset(); _vz.Reset();
        _roll.Reset(); _pitch.Reset(); _yaw.Reset();
    }

    public Motor4 Update(in RigidBodyState s, double dt)
    {
        var p = _dyn.Params;
        var g = Gains;

        // ---- Position → velocity command
        Vec3 ep = Target - s.Position;
        var vH = new Vec3(ep.X * g.PositionKpHorizontal, ep.Y * g.PositionKpHorizontal, 0).ClampLength(g.MaxHorizontalSpeed);
        double vZ = System.Math.Clamp(ep.Z * g.PositionKpVertical, -g.MaxDescentSpeed, g.MaxClimbSpeed);
        VelocityCommand = new Vec3(vH.X, vH.Y, vZ);

        // ---- Velocity → acceleration command
        Vec3 ev = VelocityCommand - s.Velocity;
        var aCmd = new Vec3(_vx.Update(ev.X, dt), _vy.Update(ev.Y, dt), _vz.Update(ev.Z, dt));

        // Tilt limit: horizontal acceleration bounded by tan(maxTilt)·(g + a_z)
        double vertical = System.Math.Max(0.2 * p.Gravity, p.Gravity + aCmd.Z);
        double maxHoriz = System.Math.Tan(g.MaxTiltDeg * System.Math.PI / 180) * vertical;
        var aH = new Vec3(aCmd.X, aCmd.Y, 0).ClampLength(maxHoriz);
        Vec3 f = p.Mass * new Vec3(aH.X, aH.Y, vertical); // desired force (world), includes gravity compensation

        // ---- Desired attitude from thrust direction + yaw
        Vec3 zDes = f.Normalized();
        var xC = new Vec3(System.Math.Cos(TargetYaw), System.Math.Sin(TargetYaw), 0);
        Vec3 yDes = Vec3.Cross(zDes, xC).Normalized();
        Vec3 xDes = Vec3.Cross(yDes, zDes);
        DesiredAttitude = Quat.FromAxes(xDes, yDes, zDes);

        // Collective thrust = projection of desired force on the current body z axis
        Vec3 zBody = s.Attitude.Rotate(Vec3.UnitZ);
        double thrust = System.Math.Clamp(Vec3.Dot(f, zBody), 0, p.MaxTotalThrust);

        // ---- Attitude error (body frame, small-angle from error quaternion)
        Quat qErr = s.Attitude.Conjugate() * DesiredAttitude;
        if (qErr.W < 0) qErr = qErr * -1; // shortest path
        var eAtt = new Vec3(2 * qErr.X, 2 * qErr.Y, 2 * qErr.Z);
        Vec3 w = s.AngularVelocity;

        var angAcc = new Vec3(
            _roll.Update(eAtt.X, -w.X, dt),
            _pitch.Update(eAtt.Y, -w.Y, dt),
            _yaw.Update(eAtt.Z, -w.Z, dt));

        // τ = I·α + ω × Iω (feed-forward gyroscopic compensation)
        Vec3 torque = Vec3.Mul(p.Inertia, angAcc) + Vec3.Cross(w, Vec3.Mul(p.Inertia, w)) + p.AngularDamping * w;
        return _dyn.Mix(thrust, torque);
    }
}
