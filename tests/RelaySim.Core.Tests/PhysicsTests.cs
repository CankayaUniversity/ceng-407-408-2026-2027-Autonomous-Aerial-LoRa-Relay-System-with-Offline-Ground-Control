using RelaySim.Core.Control;
using RelaySim.Core.Math;
using RelaySim.Core.Physics;

namespace RelaySim.Core.Tests;

public class PhysicsTests
{
    private const double Dt = 0.002;

    [Fact]
    public void FreeFall_MatchesAnalyticSolution()
    {
        var p = new QuadrotorParams { DragCoefficientArea = 0 };
        var dyn = new QuadrotorDynamics(p);
        var s = RigidBodyState.AtRest(new Vec3(0, 0, 100));
        for (int i = 0; i < 1000; i++) // 2 s
            s = Rk4Integrator.Step(dyn, s, Motor4.Zero, Vec3.Zero, Dt);
        double expected = 100 - 0.5 * p.Gravity * 2 * 2;
        Assert.Equal(expected, s.Position.Z, 6);
        Assert.Equal(-p.Gravity * 2, s.Velocity.Z, 6);
    }

    [Fact]
    public void HoverThrust_KeepsVehicleStationary()
    {
        var p = new QuadrotorParams();
        var dyn = new QuadrotorDynamics(p);
        var hover = Motor4.All(p.HoverMotorSpeed);
        var s = RigidBodyState.AtRest(new Vec3(0, 0, 10)) with { MotorSpeeds = hover };
        for (int i = 0; i < 2500; i++) // 5 s
            s = Rk4Integrator.Step(dyn, s, hover, Vec3.Zero, Dt);
        Assert.True(Vec3.Distance(s.Position, new Vec3(0, 0, 10)) < 1e-6);
        Assert.True(s.AngularVelocity.Length < 1e-9);
    }

    [Fact]
    public void TorqueFreeSpin_PreservesQuaternionNormAndRotationalEnergy()
    {
        var p = new QuadrotorParams { AngularDamping = 0 };
        var dyn = new QuadrotorDynamics(p);
        var s = RigidBodyState.AtRest(Vec3.Zero) with { AngularVelocity = new Vec3(0.3, 1.0, 2.0) };
        double Energy(Vec3 w) => 0.5 * Vec3.Dot(w, Vec3.Mul(p.Inertia, w));
        double e0 = Energy(s.AngularVelocity);
        for (int i = 0; i < 5000; i++) // 10 s, motors off, no gravity effect on rotation
            s = Rk4Integrator.Step(dyn, s, Motor4.Zero, Vec3.Zero, Dt);
        Assert.Equal(1.0, s.Attitude.Norm, 9);
        Assert.Equal(e0, Energy(s.AngularVelocity), 6);
    }

    [Fact]
    public void Mixer_IsInverseOfRotorWrench()
    {
        var p = new QuadrotorParams();
        var dyn = new QuadrotorDynamics(p);
        double thrust = p.Mass * p.Gravity;
        var torque = new Vec3(0.05, -0.03, 0.01);
        var (t2, tau2) = dyn.RotorWrench(dyn.Mix(thrust, torque));
        Assert.Equal(thrust, t2, 6);
        Assert.True((tau2 - torque).Length < 1e-6);
    }

    [Fact]
    public void Quaternion_EulerRoundTrip()
    {
        var q = Quat.FromEuler(0.2, -0.3, 1.1);
        var (r, pi, y) = q.ToEuler();
        Assert.Equal(0.2, r, 9);
        Assert.Equal(-0.3, pi, 9);
        Assert.Equal(1.1, y, 9);
    }

    [Fact]
    public void GeoReference_RoundTrip()
    {
        var geo = new GeoReference(39.8150, 32.7320, 900);
        var enu = new Vec3(350, -120, 40);
        var (lat, lon, alt) = geo.ToGeo(enu);
        var back = geo.ToEnu(lat, lon, alt);
        Assert.True((back - enu).Length < 1e-6);
    }

    private static (RigidBodyState S, ArrivalMonitor M) Fly(Vec3 target, double seconds, WindModel? wind = null)
    {
        var p = new QuadrotorParams();
        var dyn = new QuadrotorDynamics(p);
        var fc = new FlightController(dyn) { Target = target };
        var mon = new ArrivalMonitor();
        var s = RigidBodyState.AtRest(new Vec3(0, 0, 0));
        mon.SetTarget(0);
        int n = (int)(seconds / Dt);
        for (int i = 0; i < n; i++)
        {
            double t = i * Dt;
            var w = wind?.Step(Dt) ?? Vec3.Zero;
            var cmd = fc.Update(s, Dt);
            s = Rk4Integrator.Step(dyn, s, cmd, w, Dt, groundHeight: 0);
            mon.Update(t + Dt, s, target);
        }
        return (s, mon);
    }

    [Fact]
    public void Controller_Reaches100mTargetAndHovers_NoWind()
    {
        var target = new Vec3(80, 60, 30);
        var (s, m) = Fly(target, 40);
        Assert.True(m.Arrived, $"not arrived, distance {m.DistanceToTarget:F2}");
        Assert.True(m.TimeToTarget < 30, $"time to target {m.TimeToTarget:F1}s");
        Assert.True(m.HoverStable, $"hover rms {m.HoverRms:F2}");
        Assert.True(Vec3.Distance(s.Position, target) < 0.3);
    }

    [Theory]
    [InlineData(5.0, 1.0)]
    [InlineData(8.0, 1.5)]
    public void Controller_HoversWithinOneMetre_InWind(double meanWind, double gust)
    {
        var wind = new WindModel(42) { MeanSpeed = meanWind, DirectionFromDeg = 250, GustSigma = gust };
        var target = new Vec3(50, -40, 25);
        var (_, m) = Fly(target, 50, wind);
        Assert.True(m.Arrived);
        Assert.True(m.HoverRms < 1.0, $"hover rms {m.HoverRms:F2} m");
    }
}
