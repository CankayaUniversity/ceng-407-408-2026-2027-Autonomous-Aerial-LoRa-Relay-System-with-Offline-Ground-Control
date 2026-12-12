using RelaySim.Core.Math;
using RelaySim.Core.Rf;

namespace RelaySim.Core.World;

/// <summary>
/// Building as an oriented box: <see cref="Box"/> is the unrotated box (local x = length,
/// local y = width) placed at the building centre, and <see cref="RotationRad"/> turns it
/// counter-clockwise (seen from above) about the vertical axis through <see cref="Box"/>'s
/// centre. With rotation 0 it is a plain axis-aligned box.
/// </summary>
public sealed class Building
{
    public required string Name { get; init; }
    public required Aabb Box { get; init; }
    /// <summary>Counter-clockwise rotation from East of the box's local x axis, radians.</summary>
    public double RotationRad { get; init; }
    /// <summary>Optional per-building override of the obstruction loss, dB.</summary>
    public double? LossDb { get; init; }
    /// <summary>True when the height is a default/estimate rather than surveyed floors or height.</summary>
    public bool HeightEstimated { get; init; }
    /// <summary>Mean ground height under the footprint (base may be lower on a slope).</summary>
    public double? GroundZ { get; init; }
    /// <summary>Building height above the mean ground under it (the nominal height).</summary>
    public double HeightAboveGround => TopZ - (GroundZ ?? BaseZ);

    public Vec3 Center => Box.Center;
    public Vec3 Size => Box.Size;
    public double BaseZ => Box.Min.Z;
    public double TopZ => Box.Max.Z;
    public double Height => Box.Max.Z - Box.Min.Z;

    /// <summary>Compass bearing of the long (local x) axis, degrees clockwise from North.</summary>
    public double BearingDeg => ((90.0 - RotationRad * 180.0 / System.Math.PI) % 360.0 + 360.0) % 360.0;

    /// <summary>World point → frame aligned with <see cref="Box"/> (inverse rotation about the centre).</summary>
    private Vec3 ToBoxFrame(Vec3 p)
    {
        if (RotationRad == 0) return p;
        var c = Box.Center;
        double dx = p.X - c.X, dy = p.Y - c.Y;
        double cos = System.Math.Cos(-RotationRad), sin = System.Math.Sin(-RotationRad);
        return new Vec3(c.X + dx * cos - dy * sin, c.Y + dx * sin + dy * cos, p.Z);
    }

    /// <summary>Segment test against the oriented box (Slab Method in the box frame; t is preserved by the rigid transform).</summary>
    public bool IntersectSegment(Vec3 a, Vec3 b, out double tEnter, out double tExit) =>
        Box.IntersectSegment(ToBoxFrame(a), ToBoxFrame(b), out tEnter, out tExit);

    public bool Contains(Vec3 p) => Box.Contains(ToBoxFrame(p));

    private (double X, double Y)[]? _corners;
    /// <summary>Cached <see cref="Corners"/> (the footprint never changes after construction).</summary>
    public (double X, double Y)[] FootprintCorners => _corners ??= Corners();

    /// <summary>Footprint corners in the horizontal plane (counter-clockwise from above).</summary>
    public (double X, double Y)[] Corners()
    {
        double hx = Size.X / 2, hy = Size.Y / 2, cs = System.Math.Cos(RotationRad), sn = System.Math.Sin(RotationRad);
        var c = Center;
        (double, double) P(double x, double y) => (c.X + x * cs - y * sn, c.Y + x * sn + y * cs);
        return [P(-hx, -hy), P(hx, -hy), P(hx, hy), P(-hx, hy)];
    }

    /// <summary>
    /// Same building seated on sloping ground: the walls start at the lowest ground point under the
    /// footprint (so nothing floats) and the roof is <paramref name="height"/> above the mean ground.
    /// </summary>
    public static Building OnTerrain(string name, double east, double north, double length, double width, double bearingDeg,
                                     double height, Terrain terrain, bool heightEstimated = false, double? lossDb = null)
    {
        var flat = FromCenter(name, east, north, length, width, bearingDeg, 0, height);
        var hs = flat.Corners().Select(c => terrain.HeightAt(c.X, c.Y)).Append(terrain.HeightAt(east, north)).ToArray();
        double ground = hs.Average(), baseZ = terrain.Heights is null ? ground : hs.Min() - 0.3;
        var b = FromCenter(name, east, north, length, width, bearingDeg, baseZ, ground + height - baseZ, heightEstimated, lossDb);
        return new Building { Name = b.Name, Box = b.Box, RotationRad = b.RotationRad, HeightEstimated = heightEstimated, LossDb = lossDb, GroundZ = ground };
    }

    /// <summary>Footprint test in the horizontal plane, with the footprint grown by <paramref name="margin"/> m on every side.</summary>
    public bool ContainsXY(double x, double y, double margin = 0)
    {
        var q = ToBoxFrame(new Vec3(x, y, 0));
        return q.X >= Box.Min.X - margin && q.X <= Box.Max.X + margin && q.Y >= Box.Min.Y - margin && q.Y <= Box.Max.Y + margin;
    }

    /// <summary>World-axis-aligned bounds of the rotated box.</summary>
    public Aabb Bounds
    {
        get
        {
            if (RotationRad == 0) return Box;
            var c = Box.Center; var h = Box.Size * 0.5;
            double cos = System.Math.Abs(System.Math.Cos(RotationRad)), sin = System.Math.Abs(System.Math.Sin(RotationRad));
            double ex = h.X * cos + h.Y * sin, ey = h.X * sin + h.Y * cos;
            return new Aabb(new Vec3(c.X - ex, c.Y - ey, Box.Min.Z), new Vec3(c.X + ex, c.Y + ey, Box.Max.Z));
        }
    }

    /// <summary>Oriented building from a centre, length/width and compass bearing of the long axis.</summary>
    public static Building FromCenter(string name, double east, double north, double length, double width, double bearingDeg,
                                      double baseZ, double height, bool heightEstimated = false, double? lossDb = null) => new()
    {
        Name = name,
        Box = new Aabb(new Vec3(east - length / 2, north - width / 2, baseZ), new Vec3(east + length / 2, north + width / 2, baseZ + height)),
        RotationRad = (90.0 - bearingDeg) * System.Math.PI / 180.0,
        HeightEstimated = heightEstimated,
        LossDb = lossDb,
    };
}

public enum AccessiblePointKind { Ground, Rooftop, Window, Mast }

/// <summary>Ground-reachable relay candidate marked by the operator (ground, roof, window, mast ≤ ~8 m).</summary>
public sealed record AccessiblePoint(string Name, AccessiblePointKind Kind, Vec3 Position);

/// <summary>
/// Terrain as a regular height grid (bilinear interpolation) or a flat plane when no grid is
/// loaded. Heights are relative to the scene origin altitude.
/// </summary>
public sealed class Terrain
{
    public double FlatHeight { get; init; }
    public double[,]? Heights { get; init; }    // [row (north), col (east)]
    public double OriginEast { get; init; }      // ENU of grid cell (0,0)
    public double OriginNorth { get; init; }
    public double CellSize { get; init; } = 30; // SRTM 1" ≈ 30 m

    /// <summary>
    /// Ground height. A grid is treated as a triangulated surface: each cell is split into two
    /// planar triangles along the diagonal from its south-east to its north-west corner, which is
    /// exactly the low-poly mesh the 3D view draws (so objects sit on what is drawn). Outside the
    /// grid the edge heights continue.
    /// </summary>
    public double HeightAt(double east, double north)
    {
        if (Heights is null) return FlatHeight;
        int rows = Heights.GetLength(0), cols = Heights.GetLength(1);
        double fx = System.Math.Clamp((east - OriginEast) / CellSize, 0, cols - 1.000001);
        double fy = System.Math.Clamp((north - OriginNorth) / CellSize, 0, rows - 1.000001);
        int x0 = (int)fx, y0 = (int)fy;
        double tx = fx - x0, ty = fy - y0;
        double h00 = Heights[y0, x0], h01 = Heights[y0, x0 + 1];
        double h10 = Heights[y0 + 1, x0], h11 = Heights[y0 + 1, x0 + 1];
        return tx + ty <= 1
            ? h00 + (h01 - h00) * tx + (h10 - h00) * ty
            : h11 + (h10 - h11) * (1 - tx) + (h01 - h11) * (1 - ty);
    }

    /// <summary>Ground slope (rise over run) at a point, from central differences.</summary>
    public double SlopeAt(double east, double north, double d = 2.0)
    {
        if (Heights is null) return 0;
        double gx = (HeightAt(east + d, north) - HeightAt(east - d, north)) / (2 * d);
        double gy = (HeightAt(east, north + d) - HeightAt(east, north - d)) / (2 * d);
        return System.Math.Sqrt(gx * gx + gy * gy);
    }
}

/// <summary>Static environment used by both the RF model and the 3D view.</summary>
public sealed class CampusScene
{
    public required string Name { get; init; }
    public required GeoReference Geo { get; init; }
    public required IReadOnlyList<Building> Buildings { get; init; }
    public required Terrain Terrain { get; init; }
    public required Vec3 NodeA { get; set; }
    public required Vec3 NodeB { get; set; }
    /// <summary>Roof height of the node vehicles, m above ground. Nodes A and B are vehicles; the UAV rides on vehicle A.</summary>
    public double VehicleRoofM { get; init; } = 2.1;

    /// <summary>Horizontal unit vector from A towards B (the vehicles are drawn facing each other).</summary>
    public Vec3 HeadingAtoB
    {
        get
        {
            var d = new Vec3(NodeB.X - NodeA.X, NodeB.Y - NodeA.Y, 0);
            return d.Length > 1e-6 ? d / d.Length : new Vec3(1, 0, 0);
        }
    }

    private Vec3? _headingA, _headingB;

    /// <summary>Horizontal unit vector vehicle A faces (travel direction while driving); towards B until set.</summary>
    public Vec3 HeadingA { get => _headingA ?? HeadingAtoB; set => _headingA = value; }

    /// <summary>Horizontal unit vector vehicle B faces; towards A until set.</summary>
    public Vec3 HeadingB { get => _headingB ?? HeadingAtoB * -1; set => _headingB = value; }

    /// <summary>
    /// UAV launch point: the rear of vehicle A's roof, so it always follows Node A. Skids rest on
    /// the roof (body centre 0.14 m above it).
    /// </summary>
    public Vec3 Home
    {
        get
        {
            var p = NodeA - HeadingA * 1.3;
            return new Vec3(p.X, p.Y, Terrain.HeightAt(p.X, p.Y) + VehicleRoofM + 0.14);
        }
    }
    public Vec3? DefaultTarget { get; init; }
    public IReadOnlyList<AccessiblePoint> AccessiblePoints { get; init; } = [];
    /// <summary>Half-extent of the rendered/searched area around the origin, m.</summary>
    public double Extent { get; init; } = 400;

    /// <summary>Buildings whose box is crossed by the segment a→b.</summary>
    public IEnumerable<Building> Obstructions(Vec3 a, Vec3 b)
    {
        foreach (var bld in Buildings)
            if (bld.IntersectSegment(a, b, out double t0, out double t1) && t1 - t0 > 1e-9)
                yield return bld;
    }

    /// <summary>True if terrain rises above the segment at any of the sampled points.</summary>
    public bool TerrainBlocks(Vec3 a, Vec3 b, int samples = 0)
    {
        if (Terrain.Heights is null) return false; // flat ground cannot block an above-ground segment
        if (samples <= 0) samples = System.Math.Max(32, (int)(Vec3.Distance(a, b) / 5)); // ≤ 5 m apart on a 20 m grid
        for (int i = 1; i < samples; i++)
        {
            var p = a + (b - a) * (i / (double)samples);
            if (p.Z < Terrain.HeightAt(p.X, p.Y)) return true;
        }
        return false;
    }

    /// <summary>Highest ground point along the horizontal projection of a→b (sampled every ≤ 5 m).</summary>
    public double MaxTerrainAlong(Vec3 a, Vec3 b)
    {
        if (Terrain.Heights is null) return Terrain.FlatHeight;
        int n = System.Math.Max(2, (int)(System.Math.Sqrt((b.X - a.X) * (b.X - a.X) + (b.Y - a.Y) * (b.Y - a.Y)) / 5));
        double max = double.NegativeInfinity;
        for (int i = 0; i <= n; i++)
        {
            double t = i / (double)n;
            max = System.Math.Max(max, Terrain.HeightAt(a.X + (b.X - a.X) * t, a.Y + (b.Y - a.Y) * t));
        }
        return max;
    }

    public bool LineOfSight(Vec3 a, Vec3 b) => !Obstructions(a, b).Any() && !TerrainBlocks(a, b);
}
