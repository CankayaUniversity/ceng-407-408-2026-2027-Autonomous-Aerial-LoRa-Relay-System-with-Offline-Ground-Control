using RelaySim.Core.Math;

namespace RelaySim.Core.Physics;

/// <summary>Four motor values, ordered: 0 front-left, 1 rear-left, 2 rear-right, 3 front-right.</summary>
public readonly record struct Motor4(double M0, double M1, double M2, double M3)
{
    public static readonly Motor4 Zero = new(0, 0, 0, 0);
    public static Motor4 All(double v) => new(v, v, v, v);
    public static Motor4 operator +(Motor4 a, Motor4 b) => new(a.M0 + b.M0, a.M1 + b.M1, a.M2 + b.M2, a.M3 + b.M3);
    public static Motor4 operator *(Motor4 a, double s) => new(a.M0 * s, a.M1 * s, a.M2 * s, a.M3 * s);
    public double this[int i] => i switch { 0 => M0, 1 => M1, 2 => M2, 3 => M3, _ => throw new IndexOutOfRangeException() };
}

/// <summary>
/// 6-DOF rigid-body state. Position and velocity in the world ENU frame;
/// attitude as body→world quaternion; angular velocity in the body frame.
/// </summary>
public readonly record struct RigidBodyState(Vec3 Position, Vec3 Velocity, Quat Attitude, Vec3 AngularVelocity, Motor4 MotorSpeeds)
{
    public static RigidBodyState AtRest(Vec3 position, double yaw = 0) =>
        new(position, Vec3.Zero, Quat.FromEuler(0, 0, yaw), Vec3.Zero, Motor4.Zero);

    /// <summary>state + derivative · dt (used by RK4 stages).</summary>
    public RigidBodyState Advance(in StateDerivative d, double dt) => new(
        Position + d.Velocity * dt,
        Velocity + d.Acceleration * dt,
        Attitude + d.AttitudeRate * dt,
        AngularVelocity + d.AngularAcceleration * dt,
        MotorSpeeds + d.MotorAcceleration * dt);
}

public readonly record struct StateDerivative(Vec3 Velocity, Vec3 Acceleration, Quat AttitudeRate, Vec3 AngularAcceleration, Motor4 MotorAcceleration)
{
    public static StateDerivative operator +(StateDerivative a, StateDerivative b) => new(
        a.Velocity + b.Velocity, a.Acceleration + b.Acceleration, a.AttitudeRate + b.AttitudeRate,
        a.AngularAcceleration + b.AngularAcceleration, a.MotorAcceleration + b.MotorAcceleration);

    public static StateDerivative operator *(StateDerivative a, double s) => new(
        a.Velocity * s, a.Acceleration * s, a.AttitudeRate * s, a.AngularAcceleration * s, a.MotorAcceleration * s);
}
