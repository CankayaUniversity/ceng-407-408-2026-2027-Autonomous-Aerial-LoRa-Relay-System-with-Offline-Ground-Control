using RelaySim.Core.Math;

namespace RelaySim.Core.Physics;

/// <summary>
/// Wind = constant mean vector + gust modelled per axis as a first-order Gauss-Markov
/// process: g(k+1) = g(k)·e^(−dt/τ) + σ·√(1 − e^(−2dt/τ))·N(0,1). Seeded for repeatability.
/// </summary>
public sealed class WindModel
{
    private readonly GaussianRandom _rng;
    private Vec3 _gust = Vec3.Zero;

    /// <summary>Mean wind speed, m/s.</summary>
    public double MeanSpeed { get; set; }
    /// <summary>Direction the wind blows FROM, degrees clockwise from North (meteorological).</summary>
    public double DirectionFromDeg { get; set; }
    /// <summary>Gust standard deviation per horizontal axis, m/s (vertical uses half).</summary>
    public double GustSigma { get; set; }
    /// <summary>Gust correlation time, s.</summary>
    public double GustTimeConstant { get; set; } = 2.0;

    public int Seed { get; }

    public WindModel(int seed = 1234)
    {
        Seed = seed;
        _rng = new GaussianRandom(seed);
    }

    public void Reset()
    {
        _rng.Reset();
        _gust = Vec3.Zero;
    }

    public Vec3 Mean
    {
        get
        {
            // Wind FROM direction θ blows TOWARD θ+180°. ENU: x = East = sin, y = North = cos.
            double toRad = (DirectionFromDeg + 180.0) * System.Math.PI / 180.0;
            return new Vec3(MeanSpeed * System.Math.Sin(toRad), MeanSpeed * System.Math.Cos(toRad), 0);
        }
    }

    public Vec3 Current => Mean + _gust;

    public Vec3 Step(double dt)
    {
        if (GustSigma > 0)
        {
            double a = System.Math.Exp(-dt / GustTimeConstant);
            double b = GustSigma * System.Math.Sqrt(1 - a * a);
            _gust = new Vec3(
                _gust.X * a + b * Gauss(),
                _gust.Y * a + b * Gauss(),
                _gust.Z * a + 0.5 * b * Gauss());
        }
        else
        {
            _gust = Vec3.Zero;
        }
        return Current;
    }

    private double Gauss() => _rng.Next();
}
