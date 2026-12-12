using RelaySim.Core.Math;
using RelaySim.Core.Physics;

namespace RelaySim.Core.Control;

/// <summary>
/// Tracks arrival at the target and hover stability (FR6 outputs).
/// Arrived: distance to target &lt; <see cref="ArrivalRadius"/>.
/// Hover stable: over the last <see cref="HoverWindow"/> seconds, position-error RMS &lt;
/// <see cref="HoverRmsLimit"/> and tilt RMS &lt; <see cref="HoverTiltLimitDeg"/>.
/// </summary>
public sealed class ArrivalMonitor
{
    public double ArrivalRadius { get; set; } = 1.0;
    public double HoverWindow { get; set; } = 5.0;
    public double HoverRmsLimit { get; set; } = 1.0;
    public double HoverTiltLimitDeg { get; set; } = 5.0;

    private readonly Queue<(double T, double Err2, double TiltDeg)> _window = new();
    private double _sumErr2, _sumTilt2;

    public double? TargetSetTime { get; private set; }
    public double? ArrivalTime { get; private set; }
    public bool Arrived => ArrivalTime.HasValue;
    public bool HoverStable { get; private set; }
    public double HoverRms { get; private set; } = double.NaN;
    public double TiltRmsDeg { get; private set; } = double.NaN;
    public double DistanceToTarget { get; private set; } = double.NaN;

    /// <summary>Time to reach the target, s (null until arrived).</summary>
    public double? TimeToTarget => ArrivalTime - TargetSetTime;

    public void SetTarget(double t)
    {
        TargetSetTime = t;
        ArrivalTime = null;
        HoverStable = false;
        HoverRms = double.NaN;
        _window.Clear();
        _sumErr2 = 0;
        _sumTilt2 = 0;
    }

    public void Update(double t, in RigidBodyState s, Vec3 target)
    {
        if (TargetSetTime is null) return;
        double d = Vec3.Distance(s.Position, target);
        DistanceToTarget = d;
        if (!Arrived && d < ArrivalRadius)
            ArrivalTime = t;

        if (!Arrived) return;

        double tilt = s.Attitude.TiltAngle() * 180 / System.Math.PI;
        _window.Enqueue((t, d * d, tilt));
        _sumErr2 += d * d;
        _sumTilt2 += tilt * tilt;
        while (_window.Count > 0 && t - _window.Peek().T > HoverWindow)
        {
            var old = _window.Dequeue();
            _sumErr2 -= old.Err2;
            _sumTilt2 -= old.TiltDeg * old.TiltDeg;
        }

        HoverRms = System.Math.Sqrt(System.Math.Max(0, _sumErr2) / _window.Count);
        bool fullWindow = t - ArrivalTime!.Value >= HoverWindow;
        TiltRmsDeg = System.Math.Sqrt(System.Math.Max(0, _sumTilt2) / _window.Count);
        HoverStable = fullWindow && HoverRms < HoverRmsLimit && TiltRmsDeg < HoverTiltLimitDeg;
    }
}
