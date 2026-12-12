namespace RelaySim.Core.Math;

/// <summary>Seeded standard-normal generator (Box-Muller).</summary>
public sealed class GaussianRandom
{
    private Random _rng;
    public int Seed { get; }

    public GaussianRandom(int seed)
    {
        Seed = seed;
        _rng = new Random(seed);
    }

    public void Reset() => _rng = new Random(Seed);

    public double Next()
    {
        double u1 = 1.0 - _rng.NextDouble();
        double u2 = _rng.NextDouble();
        return System.Math.Sqrt(-2.0 * System.Math.Log(u1)) * System.Math.Cos(2 * System.Math.PI * u2);
    }

    public double NextUniform() => _rng.NextDouble();
}
