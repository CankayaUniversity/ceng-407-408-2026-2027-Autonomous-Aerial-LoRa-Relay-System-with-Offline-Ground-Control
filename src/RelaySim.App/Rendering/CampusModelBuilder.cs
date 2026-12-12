using System.Windows;
using System.Windows.Media;
using System.Windows.Media.Media3D;
using RelaySim.Core.Math;
using RelaySim.Core.World;

namespace RelaySim.App.Rendering;

/// <summary>
/// Builds the static campus model: low-poly terrain (one flat-shaded colour per triangle,
/// exactly the triangulation the simulation uses for ground height), paved aprons and walkways
/// draped over it, buildings with window facades, parapets and rooftop units, and trees.
/// Walkways and trees are decorative (placed procedurally, not from survey data) and are not
/// part of the RF model; only the building boxes obstruct links.
/// </summary>
public static class CampusModelBuilder
{
    public static Model3DGroup Build(CampusScene scene)
    {
        var group = new Model3DGroup();
        var terrain = scene.Terrain;

        // --- ground: low-poly terrain
        group.Children.Add(TerrainModel(scene));

        // --- paved aprons around buildings and walkways between neighbouring buildings, draped on the terrain
        var paving = new MeshBuilderLite();
        foreach (var b in scene.Buildings)
            AddDraped(paving, Footprint(b, 5.0), terrain, 0.12, 4);
        var walks = Walkways(scene);
        foreach (var (a, e) in walks) AddStrip(paving, a, e, 4.0, terrain, 4);
        group.Children.Add(paving.ToModel(Textures.Tiled(Textures.Paving())));

        // --- buildings
        var facades = Enumerable.Range(0, Textures.FacadeSchemes.Length).Select(_ => new MeshBuilderLite()).ToArray();
        var roofs = new MeshBuilderLite();
        var parapets = new MeshBuilderLite();
        var units = new MeshBuilderLite();
        foreach (var b in scene.Buildings) AddBuilding(b, facades[Scheme(b.Name)], roofs, parapets, units);
        for (int i = 0; i < facades.Length; i++)
            if (facades[i].VertexCount > 0)
                group.Children.Add(facades[i].ToModel(Textures.Tiled(Textures.Facade(i))));
        group.Children.Add(roofs.ToModel(Textures.Tiled(Textures.RoofGravel())));
        group.Children.Add(parapets.ToModel(Textures.Solid(Color.FromRgb(205, 207, 210))));
        group.Children.Add(units.ToModel(Textures.Solid(Color.FromRgb(168, 174, 180), specular: 20)));

        // --- trees
        AddTrees(scene, walks, group);

        group.Freeze();
        return group;
    }

    private static Point3D Z(Point p, double z) => new(p.X, p.Y, z);

    /// <summary>Stable per-building facade scheme.</summary>
    private static int Scheme(string name)
    {
        int h = 17;
        foreach (char ch in name) h = unchecked(h * 31 + ch);
        return (h & 0x7fffffff) % Textures.FacadeSchemes.Length;
    }

    /// <summary>Footprint corners (counter-clockwise from above), optionally grown by <paramref name="pad"/>.</summary>
    public static Point[] Footprint(Building b, double pad = 0)
    {
        double hx = b.Size.X / 2 + pad, hy = b.Size.Y / 2 + pad;
        double cs = System.Math.Cos(b.RotationRad), sn = System.Math.Sin(b.RotationRad);
        var c = b.Center;
        Point P(double x, double y) => new(c.X + x * cs - y * sn, c.Y + x * sn + y * cs);
        return [P(-hx, -hy), P(hx, -hy), P(hx, hy), P(-hx, hy)];
    }

    private static void AddBuilding(Building b, MeshBuilderLite facade, MeshBuilderLite roof, MeshBuilderLite parapet, MeshBuilderLite units)
    {
        var c = Footprint(b);
        double zb = b.BaseZ, zt = b.TopZ, h = b.Height;
        double vBottom = h / Textures.FloorHeightM;

        for (int i = 0; i < 4; i++)
        {
            var p = c[i]; var q = c[(i + 1) % 4];
            double len = (q - p).Length;
            // Whole number of window bays per wall so windows do not get cut at the corners.
            double bays = System.Math.Max(1, System.Math.Round(len / Textures.BayWidthM));
            facade.AddQuad(Z(p, zb), Z(q, zb), Z(q, zt), Z(p, zt),
                new Point(0, vBottom), new Point(bays, vBottom), new Point(bays, 0), new Point(0, 0));
        }
        roof.AddQuad(Z(c[0], zt), Z(c[1], zt), Z(c[2], zt), Z(c[3], zt),
            new Point(c[0].X / 8, -c[0].Y / 8), new Point(c[1].X / 8, -c[1].Y / 8), new Point(c[2].X / 8, -c[2].Y / 8), new Point(c[3].X / 8, -c[3].Y / 8));

        // Parapet: 0.9 m upstand, 0.35 m thick, along the roof edge.
        double ph = System.Math.Min(0.9, h * 0.15), t = 0.35;
        var inner = Footprint(b, -t);
        for (int i = 0; i < 4; i++)
        {
            int j = (i + 1) % 4;
            parapet.AddQuad(Z(c[i], zt), Z(c[j], zt), Z(c[j], zt + ph), Z(c[i], zt + ph));             // outer face
            parapet.AddQuad(Z(inner[j], zt), Z(inner[i], zt), Z(inner[i], zt + ph), Z(inner[j], zt + ph)); // inner face
            parapet.AddQuad(Z(c[i], zt + ph), Z(c[j], zt + ph), Z(inner[j], zt + ph), Z(inner[i], zt + ph)); // cap
        }

        // Rooftop plant (HVAC units, stair/lift housing) on larger roofs; deterministic per building.
        double area = b.Size.X * b.Size.Y;
        if (area < 250 || h < 6) return;
        var rnd = new Random(Scheme(b.Name) * 7919 + (int)area);
        int n = System.Math.Clamp((int)(area / 900) + 1, 1, 4);
        for (int k = 0; k < n; k++)
        {
            double lx = (rnd.NextDouble() - 0.5) * (b.Size.X - 8), ly = (rnd.NextDouble() - 0.5) * (b.Size.Y - 7);
            double cs = System.Math.Cos(b.RotationRad), sn = System.Math.Sin(b.RotationRad);
            var center = new Point3D(b.Center.X + lx * cs - ly * sn, b.Center.Y + lx * sn + ly * cs, 0);
            bool housing = k == 0 && area > 600;
            double hx = housing ? 2.6 : 1.4 + rnd.NextDouble(), hy = housing ? 2.0 : 0.9 + 0.5 * rnd.NextDouble(), hz = housing ? 1.4 : 0.7;
            units.AddBox(new Point3D(center.X, center.Y, zt + hz), hx, hy, hz, b.RotationRad);
        }
    }

    /// <summary>Paved strip a→b of the given width, draped on the terrain.</summary>
    private static void AddStrip(MeshBuilderLite m, Point a, Point b, double width, Terrain terrain, double tile)
    {
        var d = b - a;
        if (d.Length < 1e-6) return;
        d.Normalize();
        var n = new Vector(-d.Y, d.X) * (width / 2);
        AddDraped(m, [a - n, b - n, b + n, a + n], terrain, 0.16, tile);
    }

    /// <summary>
    /// Ground-hugging quad (corners counter-clockwise from above): subdivided into cells of at most
    /// <paramref name="maxCell"/> m so it follows the terrain, lifted by <paramref name="lift"/> m.
    /// </summary>
    private static void AddDraped(MeshBuilderLite m, Point[] c, Terrain terrain, double lift, double tile, double maxCell = 5)
    {
        int nu = terrain.Heights is null ? 1 : System.Math.Max(1, (int)System.Math.Ceiling((c[1] - c[0]).Length / maxCell));
        int nv = terrain.Heights is null ? 1 : System.Math.Max(1, (int)System.Math.Ceiling((c[3] - c[0]).Length / maxCell));
        Point3D At(int i, int j)
        {
            double u = i / (double)nu, v = j / (double)nv;
            var p = c[0] + (c[1] - c[0]) * u + (c[3] - c[0]) * v;
            return new Point3D(p.X, p.Y, terrain.HeightAt(p.X, p.Y) + lift);
        }
        for (int i = 0; i < nu; i++)
            for (int j = 0; j < nv; j++)
                m.AddGroundQuad(At(i, j), At(i + 1, j), At(i + 1, j + 1), At(i, j + 1), tile);
    }

    /// <summary>
    /// Low-poly terrain: the height grid's own triangles (same split as <see cref="Terrain.HeightAt"/>),
    /// each with one flat colour from the height/slope palette plus a little per-face variation.
    /// The grid is extended with coarse cells out to the horizon (edge heights continue).
    /// </summary>
    private static Model3DGroup TerrainModel(CampusScene scene)
    {
        var t = scene.Terrain;
        double big = scene.Extent * 6;
        List<double> xs, ys;
        if (t.Heights is { } hgt)
        {
            int rows = hgt.GetLength(0), cols = hgt.GetLength(1);
            xs = Lines(Enumerable.Range(0, cols).Select(i => t.OriginEast + i * t.CellSize).ToList(), big);
            ys = Lines(Enumerable.Range(0, rows).Select(j => t.OriginNorth + j * t.CellSize).ToList(), big);
        }
        else
        {
            var inner = Enumerable.Range(0, (int)(2 * scene.Extent / 40) + 1).Select(i => -scene.Extent + i * 40.0).ToList();
            xs = Lines(inner, big); ys = Lines(inner, big);
        }
        double lo = double.MaxValue, hi = double.MinValue;
        foreach (var x in xs) foreach (var y in ys) { double h = t.HeightAt(x, y); lo = System.Math.Min(lo, h); hi = System.Math.Max(hi, h); }
        double range = System.Math.Max(hi - lo, 1);

        // Colour per face from height and slope, darkened by a baked hillshade (sun from the
        // south-west, like the scene light) so facets read even in the straight-down 2D view.
        // Quantised into a few dozen flat colours: one mesh each, crisp low-poly faces.
        var buckets = new Dictionary<Color, MeshBuilderLite>();
        var sun = new Vector3D(-0.45, -0.6, 0.66); sun.Normalize();
        (double R, double G, double B)[] stops = [(62, 108, 56), (88, 132, 62), (128, 146, 78), (160, 152, 98), (176, 160, 118)];
        var rock = (R: 136.0, G: 122.0, B: 104.0);
        void Tri(Point3D a, Point3D b, Point3D c, int seed)
        {
            var n = Vector3D.CrossProduct(b - a, c - a); n.Normalize();
            double jitter = ((uint)(seed * 2654435761u) >> 16 & 0xff) / 255.0 - 0.5;
            double hRel = System.Math.Clamp(((a.Z + b.Z + c.Z) / 3 - lo) / range + jitter * 0.06, 0, 1);
            double slope = System.Math.Sqrt(System.Math.Max(0, 1 - n.Z * n.Z)) / System.Math.Max(n.Z, 0.05); // rise over run
            double hq = System.Math.Round(hRel * 9) / 9 * (stops.Length - 1);
            int k = System.Math.Min((int)hq, stops.Length - 2); double f = hq - k;
            double rk = System.Math.Round(System.Math.Clamp((slope - 0.18) / 0.25, 0, 1) * 3) / 3;
            double shade = System.Math.Round((0.80 + 0.32 * System.Math.Clamp(Vector3D.DotProduct(n, sun) / sun.Z, 0, 1.4) / 1.4) * 12) / 12;
            double Ch(double lo0, double hi0, double r) => System.Math.Clamp(((lo0 + (hi0 - lo0) * f) * (1 - rk) + r * rk) * shade, 0, 255);
            var col = Color.FromRgb((byte)Ch(stops[k].R, stops[k + 1].R, rock.R), (byte)Ch(stops[k].G, stops[k + 1].G, rock.G), (byte)Ch(stops[k].B, stops[k + 1].B, rock.B));
            if (!buckets.TryGetValue(col, out var m)) buckets[col] = m = new MeshBuilderLite();
            m.AddTriangle(a, b, c, default, default, default);
        }
        for (int i = 0; i + 1 < xs.Count; i++)
            for (int j = 0; j + 1 < ys.Count; j++)
            {
                Point3D P(int a, int b) => new(xs[a], ys[b], t.HeightAt(xs[a], ys[b]));
                var p00 = P(i, j); var p01 = P(i + 1, j); var p10 = P(i, j + 1); var p11 = P(i + 1, j + 1);
                Tri(p00, p01, p10, i * 7919 + j * 104729);
                Tri(p11, p10, p01, i * 7919 + j * 104729 + 1);
            }
        var group = new Model3DGroup();
        foreach (var (col, m) in buckets) group.Children.Add(m.ToModel(Textures.Solid(col)));
        group.Freeze();
        return group;
    }

    /// <summary>Grid lines: the fine ones plus coarse ones out to ±<paramref name="big"/>.</summary>
    private static List<double> Lines(List<double> fine, double big)
    {
        var res = new List<double>();
        for (double v = -big; v < fine[0] - 1; v += System.Math.Max((fine[0] + big) / 6, 1)) res.Add(v);
        res.AddRange(fine);
        double step = System.Math.Max((big - fine[^1]) / 6, 1);
        for (double v = fine[^1] + step; v <= big + 1e-6; v += step) res.Add(v);
        return res;
    }

    /// <summary>Minimum spanning tree over building centres (edges ≤ 220 m) as walkways.</summary>
    private static List<(Point, Point)> Walkways(CampusScene scene)
    {
        var pts = scene.Buildings.Select(b => new Point(b.Center.X, b.Center.Y)).ToList();
        var result = new List<(Point, Point)>();
        if (pts.Count < 2) return result;
        var inTree = new bool[pts.Count];
        var best = Enumerable.Repeat(double.MaxValue, pts.Count).ToArray();
        var from = new int[pts.Count];
        best[0] = 0;
        for (int it = 0; it < pts.Count; it++)
        {
            int u = -1;
            for (int i = 0; i < pts.Count; i++) if (!inTree[i] && (u < 0 || best[i] < best[u])) u = i;
            inTree[u] = true;
            if (it > 0 && best[u] <= 220) result.Add((pts[from[u]], pts[u]));
            for (int v = 0; v < pts.Count; v++)
            {
                double d = (pts[u] - pts[v]).Length;
                if (!inTree[v] && d < best[v]) { best[v] = d; from[v] = u; }
            }
        }
        return result;
    }

    private static double DistToSegment(Point p, Point a, Point b)
    {
        var ab = b - a; var ap = p - a;
        double t = System.Math.Clamp((ap * ab) / System.Math.Max(ab.LengthSquared, 1e-9), 0, 1);
        return (p - (a + ab * t)).Length;
    }

    private static void AddTrees(CampusScene scene, List<(Point, Point)> walks, Model3DGroup group)
    {
        if (scene.Buildings.Count == 0) return;
        var rnd = new Random(4242);
        double minX = scene.Buildings.Min(b => b.Bounds.Min.X) - 60, maxX = scene.Buildings.Max(b => b.Bounds.Max.X) + 60;
        double minY = scene.Buildings.Min(b => b.Bounds.Min.Y) - 60, maxY = scene.Buildings.Max(b => b.Bounds.Max.Y) + 60;
        minX = System.Math.Max(minX, -scene.Extent + 5); maxX = System.Math.Min(maxX, scene.Extent - 5);
        minY = System.Math.Max(minY, -scene.Extent + 5); maxY = System.Math.Min(maxY, scene.Extent - 5);

        var keepClear = new List<Vec3> { scene.NodeA, scene.NodeB, scene.Home };
        keepClear.AddRange(scene.AccessiblePoints.Select(p => p.Position));
        var grown = scene.Buildings.Select(b => Building.FromCenter(b.Name, b.Center.X, b.Center.Y, b.Size.X + 14, b.Size.Y + 14, b.BearingDeg, 0, 1000)).ToList();

        var trunks = new MeshBuilderLite();
        var canopies = new[] { new MeshBuilderLite(), new MeshBuilderLite(), new MeshBuilderLite() };
        const double step = 13;
        int count = 0;
        for (double x = minX; x <= maxX; x += step)
            for (double y = minY; y <= maxY; y += step)
            {
                var p = new Point(x + (rnd.NextDouble() - 0.5) * 9, y + (rnd.NextDouble() - 0.5) * 9);
                double keep = rnd.NextDouble();
                var p3 = new Vec3(p.X, p.Y, 1);
                if (grown.Any(g => g.Contains(p3))) continue;
                double nearest = scene.Buildings.Min(b => System.Math.Max(0, (new Vector(p.X - b.Center.X, p.Y - b.Center.Y)).Length - 0.5 * System.Math.Max(b.Size.X, b.Size.Y)));
                if (keep > (nearest < 45 ? 0.55 : 0.12)) continue;
                if (walks.Any(w => DistToSegment(p, w.Item1, w.Item2) < 4.5)) continue;
                if (keepClear.Any(k => (new Vector(k.X - p.X, k.Y - p.Y)).Length < 14)) continue;

                double z0 = scene.Terrain.HeightAt(p.X, p.Y) - 0.2;
                double s = 0.75 + 0.5 * rnd.NextDouble();
                double trunkH = 2.2 * s, r = 2.6 * s, rz = 3.0 * s;
                trunks.AddCylinder(new Point3D(p.X, p.Y, z0), new Point3D(p.X, p.Y, z0 + trunkH + 0.8), 0.22 * s, 5, caps: false);
                canopies[rnd.Next(3)].AddEllipsoid(new Point3D(p.X, p.Y, z0 + trunkH + rz * 0.9), r, rz, 8, 5);
                if (++count >= 1400) goto done;
            }
        done:
        group.Children.Add(trunks.ToModel(Textures.Solid(Color.FromRgb(92, 70, 52))));
        Color[] greens = [Color.FromRgb(58, 104, 48), Color.FromRgb(74, 120, 54), Color.FromRgb(48, 88, 46)];
        for (int i = 0; i < 3; i++) group.Children.Add(canopies[i].ToModel(Textures.Solid(greens[i])));
    }
}
