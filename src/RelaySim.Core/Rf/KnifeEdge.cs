using RelaySim.Core.Math;
using RelaySim.Core.World;

namespace RelaySim.Core.Rf;

/// <summary>
/// First-Fresnel-zone clearance and single knife-edge diffraction (RF model v4, SRS FR7,
/// System Architecture §5.3, ITU-R P.526):
/// <list type="number">
/// <item>Points are sampled along the link (every <see cref="DefaultStepM"/> m, plus the entry and
///   exit of every building footprint the link crosses). At each point the obstacle height is the
///   highest building roof there or the terrain, whichever is higher; h is its height above the
///   straight line between the antennas (negative when the obstacle is below the line). A building
///   beside the link counts too: for a wall or roof corner inside the first Fresnel zone, h is minus
///   its distance from the line, so a link that grazes a wall is not treated as clear.</item>
/// <item>Diffraction parameter ν = h·√(2/λ·(1/d₁ + 1/d₂)), d₁ and d₂ the distances to the two ends.
///   The most critical point is the one with the largest ν.</item>
/// <item>Excess loss J(ν) = 6.9 + 20·log₁₀(√((ν − 0.1)² + 1) + ν − 0.1) dB for ν &gt; −0.78, 0 dB otherwise.</item>
/// </list>
/// Clearance of the first Fresnel zone at a point is −h / r₁ with r₁ = √(λ·d₁·d₂/(d₁+d₂)), i.e. −ν/√2;
/// "at least 60 % clear" ⇔ ν ≤ −0.6·√2 ≈ −0.85. Only the dominant obstacle is used: reflections and
/// multiple diffracting edges are not modelled (documented limitation).
/// </summary>
public static class KnifeEdge
{
    public const double DefaultStepM = 2.0;
    public const double NuThreshold = -0.78;

    /// <param name="Nu">ν of the most critical point (roofs and terrain).</param>
    /// <param name="ClearancePct">First-Fresnel-zone clearance at the most critical point, % of r₁ (negative: the line itself is blocked).</param>
    /// <param name="DominantLossDb">J(ν) of the most critical point alone (single knife edge).</param>
    /// <param name="DiffractionLossDb">Diffraction loss over roofs and terrain: the dominant edge, plus up to two further obstacles in multi-edge mode.</param>
    /// <param name="Edges">Number of obstacles that contributed (0–3).</param>
    /// <param name="TerrainNu">ν of the most critical terrain point alone (buildings ignored).</param>
    /// <param name="TerrainLossDb">Diffraction loss of the terrain alone: what remains when the signal goes through the buildings.</param>
    /// <param name="CriticalPoint">The obstacle top at the most critical point.</param>
    /// <param name="CriticalIsBuilding">Whether that point is a building roof (otherwise terrain).</param>
    public readonly record struct Result(double Nu, double ClearancePct, double DominantLossDb, double DiffractionLossDb, int Edges,
                                         double TerrainNu, double TerrainLossDb, Vec3? CriticalPoint, bool CriticalIsBuilding)
    {
        public static Result Clear => new(double.NegativeInfinity, 999, 0, 0, 0, double.NegativeInfinity, 0, null, false);
    }

    /// <summary>Single knife-edge loss, dB (ITU-R P.526 approximation).</summary>
    public static double J(double nu)
    {
        if (nu <= NuThreshold) return 0;
        double v = nu - 0.1;
        return 6.9 + 20 * System.Math.Log10(System.Math.Sqrt(v * v + 1) + v);
    }

    /// <summary>First-Fresnel-zone clearance (fraction of r₁) that corresponds to ν.</summary>
    public static double ClearanceFromNu(double nu) => -nu / System.Math.Sqrt(2);

    /// <summary>ν at which the first Fresnel zone is exactly <paramref name="clearance"/> clear (0.6 → −0.85).</summary>
    public static double NuForClearance(double clearance) => -clearance * System.Math.Sqrt(2);

    /// <summary>First Fresnel zone radius at distances d₁, d₂ from the ends.</summary>
    public static double FresnelRadius(double wavelengthM, double d1, double d2) => System.Math.Sqrt(wavelengthM * d1 * d2 / (d1 + d2));

    public static Result Compute(CampusScene scene, Vec3 a, Vec3 b, double wavelengthM, double stepM = DefaultStepM, bool multiEdge = true)
    {
        double length = Vec3.Distance(a, b);
        double dx = b.X - a.X, dy = b.Y - a.Y;
        double horizontal = System.Math.Sqrt(dx * dx + dy * dy);
        if (length < 1 || horizontal < 0.5) return Result.Clear; // too short, or straight up: nothing in between

        // Footprint intervals (in the segment parameter t) of the buildings under the link, and the
        // corners of the buildings beside it that reach into the first Fresnel zone.
        var spans = new List<(double T0, double T1, double Roof)>();
        var extra = new List<(double T, double Cap)>();
        foreach (var bld in scene.Buildings)
        {
            double zMid = 0.5 * (bld.BaseZ + bld.TopZ); // 2-D test: run the segment at a height inside the box
            if (bld.IntersectSegment(new Vec3(a.X, a.Y, zMid), new Vec3(b.X, b.Y, zMid), out double t0, out double t1) && t1 - t0 > 1e-9)
            {
                spans.Add((t0, t1, bld.TopZ));
                const double eps = 1e-6; // roof edges: the most critical points of a building are usually its walls
                if (t0 > eps) extra.Add((t0 + eps, double.NegativeInfinity));
                if (t1 < 1 - eps) extra.Add((t1 - eps, double.NegativeInfinity));
                continue;
            }
            foreach (var (cx, cy) in bld.FootprintCorners)
            {
                double t = ((cx - a.X) * dx + (cy - a.Y) * dy) / (horizontal * horizontal);
                if (t <= 1e-3 || t >= 1 - 1e-3) continue;
                double lineZ = a.Z + (b.Z - a.Z) * t;
                if (lineZ < bld.BaseZ) continue; // link passes underneath (not on real ground)
                double lateral = System.Math.Abs((cx - a.X) * dy - (cy - a.Y) * dx) / horizontal;
                double above = System.Math.Max(0, lineZ - bld.TopZ); // link passes this far over the roof level
                double gap = System.Math.Sqrt(lateral * lateral + above * above); // distance from the link to the wall or roof corner
                if (gap < FresnelRadius(wavelengthM, t * length, (1 - t) * length))
                    extra.Add((t, lineZ - gap)); // same ν as an obstacle top this far below the line
            }
        }

        int n = System.Math.Clamp((int)System.Math.Ceiling(horizontal / stepM), 2, 4000);
        var ts = new List<(double T, double Cap)>(n + extra.Count);
        for (int i = 1; i < n; i++) ts.Add((i / (double)n, double.NegativeInfinity));
        if (extra.Count > 0)
        {
            ts.AddRange(extra);
            ts.Sort((p, q) => p.T.CompareTo(q.T));
        }

        // Profile: index 0 and m+1 are the antennas, 1…m the sampled obstacle tops.
        int m = ts.Count;
        var x = new double[m + 2];
        var top = new double[m + 2];
        var ground = new double[m + 2];
        x[0] = 0; top[0] = ground[0] = a.Z;
        x[m + 1] = length; top[m + 1] = ground[m + 1] = b.Z;
        bool anyRoof = false;
        for (int i = 1; i <= m; i++)
        {
            var (t, cap) = ts[i - 1];
            double g = scene.Terrain.HeightAt(a.X + dx * t, a.Y + dy * t), roof = cap;
            foreach (var (t0, t1, r) in spans) if (t >= t0 && t <= t1 && r > roof) roof = r;
            x[i] = t * length;
            ground[i] = g;
            top[i] = System.Math.Max(g, roof);
            anyRoof |= roof > g;
        }

        var all = Edges(x, top, wavelengthM, multiEdge);
        if (all.Main < 0) return Result.Clear;
        var terrain = anyRoof ? Edges(x, ground, wavelengthM, multiEdge) : all;
        double tm = x[all.Main] / length;
        return new Result(all.Nu, System.Math.Clamp(ClearanceFromNu(all.Nu) * 100, -999, 999), J(all.Nu), all.Loss, all.Count,
                          terrain.Nu, terrain.Loss,
                          new Vec3(a.X + dx * tm, a.Y + dy * tm, top[all.Main]), top[all.Main] > ground[all.Main]);
    }

    /// <summary>
    /// Dominant edge of a profile and its diffraction loss. With <paramref name="multiEdge"/> the
    /// Deygout construction adds one further obstacle on each side of the dominant one:
    /// L = J(ν_p) + T·(J(ν_t) + J(ν_r)), T = 1 − exp(−J(ν_p)/6). A secondary edge must be a separate
    /// obstacle: between it and the dominant edge the profile has to drop clear of the Fresnel zone
    /// of the sub-path (ν ≤ −0.78) at least once, so one wide roof or one broad hill is one edge.
    /// </summary>
    private static (int Main, double Nu, double Loss, int Count) Edges(double[] x, double[] z, double wavelengthM, bool multiEdge)
    {
        int last = x.Length - 1;
        double Nu(int s, int e, int i)
        {
            double d1 = x[i] - x[s], d2 = x[e] - x[i];
            if (d1 < 1e-6 || d2 < 1e-6) return double.NegativeInfinity; // coincident samples
            double h = z[i] - (z[s] + (z[e] - z[s]) * d1 / (d1 + d2));
            return h * System.Math.Sqrt(2 / wavelengthM * (1 / d1 + 1 / d2));
        }

        int main = -1; double nuP = double.NegativeInfinity;
        for (int i = 1; i < last; i++)
        {
            double nu = Nu(0, last, i);
            if (nu > nuP) { nuP = nu; main = i; }
        }
        if (main < 0) return (-1, double.NegativeInfinity, 0, 0);
        double jp = J(nuP);
        if (!multiEdge || jp <= 0) return (main, nuP, jp, jp > 0 ? 1 : 0);

        // Worst separate obstacle on the sub-path s…e, walking away from the dominant edge.
        double Secondary(int s, int e, int from, int step)
        {
            bool gap = false; double best = double.NegativeInfinity;
            for (int i = from; i > s && i < e; i += step)
            {
                double nu = Nu(s, e, i);
                if (nu <= NuThreshold) gap = true;
                else if (gap && nu > best) best = nu;
            }
            return best;
        }
        double jt = J(Secondary(0, main, main - 1, -1));
        double jr = J(Secondary(main, last, main + 1, +1));
        double t = 1 - System.Math.Exp(-jp / 6);
        return (main, nuP, jp + t * (jt + jr), 1 + (jt > 0 ? 1 : 0) + (jr > 0 ? 1 : 0));
    }
}
