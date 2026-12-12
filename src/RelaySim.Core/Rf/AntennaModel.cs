using RelaySim.Core.Math;

namespace RelaySim.Core.Rf;

/// <summary>
/// Half-wave dipole radiation pattern. Gain depends on the angle ψ between the antenna axis
/// and the direction to the other node: F(ψ) = cos(π/2·cosψ) / sinψ.
/// Ground nodes use a vertical axis; the relay antenna axis follows the UAV body z axis, so
/// roll/pitch of the simulated UAV changes its gain toward each node (FR6 → FR7 coupling).
/// </summary>
public static class AntennaModel
{
    public const double MinGainDbi = -20.0;

    public static double GainDbi(Vec3 antennaAxis, Vec3 directionToOther, double peakGainDbi)
    {
        var a = antennaAxis.Normalized();
        var u = directionToOther.Normalized();
        double cosPsi = System.Math.Clamp(Vec3.Dot(a, u), -1.0, 1.0);
        double sinPsi = System.Math.Sqrt(1 - cosPsi * cosPsi);
        if (sinPsi < 1e-6) return MinGainDbi;
        double f = System.Math.Cos(System.Math.PI / 2 * cosPsi) / sinPsi;
        double g = peakGainDbi + 20 * System.Math.Log10(System.Math.Max(System.Math.Abs(f), 1e-6));
        return System.Math.Max(g, MinGainDbi);
    }
}
