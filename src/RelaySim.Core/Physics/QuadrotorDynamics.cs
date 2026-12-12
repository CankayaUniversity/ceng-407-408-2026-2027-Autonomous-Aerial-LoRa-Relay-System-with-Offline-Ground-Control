using RelaySim.Core.Math;

namespace RelaySim.Core.Physics;

/// <summary>
/// Newton-Euler equations of motion for an X-configuration quadrotor (standard multirotor
/// model, Mahony, Kumar &amp; Corke [20]).
///   m·v̇ = R·[0,0,T] − m·g·ẑ + F_drag(v − v_wind)
///   I·ω̇ = τ − ω × (I·ω) − c_ω·ω
///   q̇ = ½ q ⊗ ω
///   Ω̇_i = (Ω_cmd,i − Ω_i) / τ_motor
/// </summary>
public sealed class QuadrotorDynamics
{
    private readonly QuadrotorParams _p;

    // Rotor positions in the body frame (x forward, y left) and yaw-torque signs.
    private readonly (double X, double Y, double Spin)[] _rotors;

    public QuadrotorDynamics(QuadrotorParams p)
    {
        _p = p;
        double d = p.ArmLength / System.Math.Sqrt(2);
        _rotors =
        [
            (+d, +d, +1), // 0 front-left  (CCW reaction → +z torque)
            (-d, +d, -1), // 1 rear-left
            (-d, -d, +1), // 2 rear-right
            (+d, -d, -1), // 3 front-right
        ];
    }

    public QuadrotorParams Params => _p;

    /// <summary>Body-frame thrust (N) and torque (N·m) produced by the given motor speeds.</summary>
    public (double Thrust, Vec3 Torque) RotorWrench(Motor4 speeds)
    {
        double thrust = 0, tx = 0, ty = 0, tz = 0;
        for (int i = 0; i < 4; i++)
        {
            double w = speeds[i];
            double f = _p.ThrustCoefficient * w * w;
            thrust += f;
            tx += _rotors[i].Y * f;          // roll  (τ = r × F, F along +z body)
            ty += -_rotors[i].X * f;         // pitch
            tz += _rotors[i].Spin * _p.TorqueCoefficient * w * w;
        }
        return (thrust, new Vec3(tx, ty, tz));
    }

    public StateDerivative Derivative(in RigidBodyState s, Motor4 motorCommand, Vec3 wind)
    {
        var (thrust, torque) = RotorWrench(s.MotorSpeeds);

        // Translational
        Vec3 thrustWorld = s.Attitude.Rotate(new Vec3(0, 0, thrust));
        Vec3 vRel = s.Velocity - wind;
        Vec3 drag = -0.5 * _p.AirDensity * _p.DragCoefficientArea * vRel.Length * vRel;
        Vec3 accel = (thrustWorld + drag) / _p.Mass + new Vec3(0, 0, -_p.Gravity);

        // Rotational
        Vec3 w = s.AngularVelocity;
        Vec3 iw = Vec3.Mul(_p.Inertia, w);
        Vec3 angAcc = Vec3.Div(torque - Vec3.Cross(w, iw) - _p.AngularDamping * w, _p.Inertia);

        // Motors (first-order lag)
        double tau = _p.MotorTimeConstant;
        var motorAcc = new Motor4(
            (motorCommand.M0 - s.MotorSpeeds.M0) / tau,
            (motorCommand.M1 - s.MotorSpeeds.M1) / tau,
            (motorCommand.M2 - s.MotorSpeeds.M2) / tau,
            (motorCommand.M3 - s.MotorSpeeds.M3) / tau);

        return new StateDerivative(s.Velocity, accel, s.Attitude.Derivative(w), angAcc, motorAcc);
    }

    /// <summary>
    /// Inverse of <see cref="RotorWrench"/>: motor speed commands that produce the requested
    /// collective thrust and body torque, clamped to the motor limits.
    /// </summary>
    public Motor4 Mix(double thrust, Vec3 torque)
    {
        double kF = _p.ThrustCoefficient, kM = _p.TorqueCoefficient;
        double d = _p.ArmLength / System.Math.Sqrt(2);
        // Solve for per-rotor force f_i:
        //   Σf = T ; d(f0+f1−f2−f3) = τx ; d(−f0+f1+f2−f3) = τy ; (kM/kF)(f0−f1+f2−f3) = τz
        double a = thrust / 4.0;
        double b = torque.X / (4.0 * d);
        double c = torque.Y / (4.0 * d);
        double e = torque.Z / (4.0 * kM / kF);
        double[] f =
        [
            a + b - c + e,
            a + b + c - e,
            a - b + c + e,
            a - b - c - e,
        ];
        double maxF = kF * _p.MotorMaxSpeed * _p.MotorMaxSpeed;
        double minF = kF * _p.MotorMinSpeed * _p.MotorMinSpeed;
        var w = new double[4];
        for (int i = 0; i < 4; i++)
            w[i] = System.Math.Sqrt(System.Math.Clamp(f[i], minF, maxF) / kF);
        return new Motor4(w[0], w[1], w[2], w[3]);
    }
}
