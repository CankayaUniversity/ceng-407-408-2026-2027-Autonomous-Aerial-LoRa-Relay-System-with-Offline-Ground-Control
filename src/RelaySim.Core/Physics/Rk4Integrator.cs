using RelaySim.Core.Math;

namespace RelaySim.Core.Physics;

/// <summary>
/// Classic fixed-step 4th-order Runge-Kutta integrator. Motor commands and wind are held
/// constant over one step (zero-order hold). The attitude quaternion is re-normalised after
/// every step, and a simple ground contact keeps the vehicle above terrain.
/// </summary>
public static class Rk4Integrator
{
    public static RigidBodyState Step(QuadrotorDynamics dyn, in RigidBodyState s, Motor4 cmd, Vec3 wind, double dt, double groundHeight = double.NegativeInfinity)
    {
        var k1 = dyn.Derivative(s, cmd, wind);
        var k2 = dyn.Derivative(s.Advance(k1, dt / 2), cmd, wind);
        var k3 = dyn.Derivative(s.Advance(k2, dt / 2), cmd, wind);
        var k4 = dyn.Derivative(s.Advance(k3, dt), cmd, wind);
        var sum = (k1 + k2 * 2 + k3 * 2 + k4) * (1.0 / 6.0);
        var next = s.Advance(sum, dt);
        next = next with { Attitude = next.Attitude.Normalized() };

        if (next.Position.Z < groundHeight)
        {
            // Resting contact: stop downward motion, damp sliding and spinning.
            var v = next.Velocity;
            next = next with
            {
                Position = next.Position with { Z = groundHeight },
                Velocity = new Vec3(v.X * 0.5, v.Y * 0.5, System.Math.Max(0, v.Z)),
                AngularVelocity = next.AngularVelocity * 0.5,
            };
        }
        return next;
    }
}
