using RelaySim.Core.Math;

namespace RelaySim.Core.Rf;

/// <summary>Axis-aligned bounding box in the world ENU frame.</summary>
public readonly record struct Aabb(Vec3 Min, Vec3 Max)
{
    public Vec3 Center => (Min + Max) * 0.5;
    public Vec3 Size => Max - Min;

    public bool Contains(Vec3 p) =>
        p.X >= Min.X && p.X <= Max.X && p.Y >= Min.Y && p.Y <= Max.Y && p.Z >= Min.Z && p.Z <= Max.Z;

    /// <summary>
    /// Ray-box intersection with the Slab Method (Williams et al. [12]). The ray is
    /// origin + t·dir. Returns true when the ray overlaps the box for some t in [tMin, tMax],
    /// with the entry/exit parameters clipped to that interval.
    /// </summary>
    public bool IntersectRay(Vec3 origin, Vec3 dir, double tMin, double tMax, out double tEnter, out double tExit)
    {
        tEnter = tMin;
        tExit = tMax;
        if (!Slab(origin.X, dir.X, Min.X, Max.X, ref tEnter, ref tExit)) return false;
        if (!Slab(origin.Y, dir.Y, Min.Y, Max.Y, ref tEnter, ref tExit)) return false;
        if (!Slab(origin.Z, dir.Z, Min.Z, Max.Z, ref tEnter, ref tExit)) return false;
        return true;
    }

    /// <summary>Segment a→b test; t is the fraction along the segment (0..1).</summary>
    public bool IntersectSegment(Vec3 a, Vec3 b, out double tEnter, out double tExit) =>
        IntersectRay(a, b - a, 0.0, 1.0, out tEnter, out tExit);

    private static bool Slab(double o, double d, double min, double max, ref double tEnter, ref double tExit)
    {
        if (System.Math.Abs(d) < 1e-12)
        {
            // Ray parallel to the slab: inside for every t or never.
            return o >= min && o <= max;
        }
        double inv = 1.0 / d;
        double t0 = (min - o) * inv;
        double t1 = (max - o) * inv;
        if (t0 > t1) (t0, t1) = (t1, t0);
        if (t0 > tEnter) tEnter = t0;
        if (t1 < tExit) tExit = t1;
        return tEnter <= tExit;
    }
}
