using System.Windows.Media.Media3D;
using RelaySim.Core.Math;
using RelaySim.Core.Sim;

namespace RelaySim.App.Rendering;

/// <summary>
/// Smooth render pose for the UAV. The physics thread advances in bursts (Windows sleeps in
/// ~15.6 ms quanta), so consecutive render frames see the same snapshot and then a jump, which
/// shows as stutter against the smoothly moving chase camera. This keeps a short history of
/// snapshots and draws the pose at a render clock ~30 ms behind the newest snapshot,
/// interpolating position linearly and attitude by quaternion slerp. The node vehicles are
/// interpolated the same way, so the UAV riding on vehicle A stays on its roof. Display only:
/// the physics, RF model, logs and UDP output are unaffected.
/// </summary>
public sealed class PoseInterpolator
{
    private const double Delay = 0.03;   // s behind the newest physics state (≈ 2 Windows sleep quanta)
    private readonly record struct Entry(double T, Point3D P, Quaternion Q, Vec3 A, Vec3 HA, Vec3 B, Vec3 HB);
    private readonly List<Entry> _buf = new();
    private double _renderT = double.NaN;

    public Point3D Position { get; private set; }
    public Quaternion Attitude { get; private set; } = Quaternion.Identity;
    public Vec3 NodeA { get; private set; }
    public Vec3 NodeB { get; private set; }
    /// <summary>Horizontal unit vectors the vehicles face.</summary>
    public Vec3 HeadingA { get; private set; } = Vec3.UnitX;
    public Vec3 HeadingB { get; private set; } = Vec3.UnitX;

    public void Update(SimSnapshot s, double frameDt)
    {
        var st = s.State;
        var p = new Point3D(st.Position.X, st.Position.Y, st.Position.Z);
        var q = new Quaternion(st.Attitude.X, st.Attitude.Y, st.Attitude.Z, st.Attitude.W);
        var e = new Entry(s.SimTime, p, q, s.NodeA?.Position ?? NodeA, s.NodeA?.Heading ?? HeadingA,
                          s.NodeB?.Position ?? NodeB, s.NodeB?.Heading ?? HeadingB);

        if (_buf.Count > 0 && s.SimTime < _buf[^1].T) { _buf.Clear(); _renderT = double.NaN; } // reset
        if (_buf.Count == 0 || s.SimTime > _buf[^1].T) _buf.Add(e);
        else _buf[^1] = e; // paused: commands may still move the state
        while (_buf.Count > 64) _buf.RemoveAt(0);

        if (!s.Running || _buf.Count < 2)
        {
            _renderT = s.SimTime;
            Apply(e, e, 1);
            return;
        }

        // Render clock: advance with real time, gently pulled towards (newest − Delay).
        double target = s.SimTime - Delay;
        if (double.IsNaN(_renderT) || System.Math.Abs(_renderT - target) > 0.25) _renderT = target;
        else _renderT += frameDt + (target - _renderT) * 0.08;
        _renderT = System.Math.Clamp(_renderT, _buf[0].T, s.SimTime);

        int i = _buf.FindIndex(x => x.T >= _renderT);
        if (i <= 0) { var only = _buf[System.Math.Max(i, 0)]; Apply(only, only, 1); return; }
        var a = _buf[i - 1]; var b = _buf[i];
        double k = (b.T - a.T) > 1e-9 ? (_renderT - a.T) / (b.T - a.T) : 1;
        Apply(a, b, k);
    }

    private void Apply(Entry a, Entry b, double k)
    {
        Position = a.P + (b.P - a.P) * k;
        Attitude = k >= 1 ? b.Q : Quaternion.Slerp(a.Q, b.Q, k);
        NodeA = a.A + (b.A - a.A) * k;
        NodeB = a.B + (b.B - a.B) * k;
        HeadingA = Blend(a.HA, b.HA, k);
        HeadingB = Blend(a.HB, b.HB, k);
    }

    private static Vec3 Blend(Vec3 a, Vec3 b, double k)
    {
        var v = a + (b - a) * k;
        return v.Length > 1e-6 ? v / v.Length : b;
    }
}
