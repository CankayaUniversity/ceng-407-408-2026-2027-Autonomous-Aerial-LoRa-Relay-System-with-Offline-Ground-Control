using System.Windows;
using System.Windows.Media;
using System.Windows.Media.Media3D;

namespace RelaySim.App.Rendering;

/// <summary>
/// Minimal mesh accumulator with flat-shaded quads, boxes, cylinders and ellipsoids. Many
/// objects sharing a material go into one mesh, which keeps WPF 3D fast (few draw calls).
/// </summary>
public sealed class MeshBuilderLite
{
    private readonly Point3DCollection _pos = new();
    private readonly Vector3DCollection _nrm = new();
    private readonly PointCollection _uv = new();
    private readonly Int32Collection _idx = new();

    public int VertexCount => _pos.Count;

    /// <summary>Quad p0..p3 counter-clockwise as seen from the front side.</summary>
    public void AddQuad(Point3D p0, Point3D p1, Point3D p2, Point3D p3, Point uv0, Point uv1, Point uv2, Point uv3)
    {
        var n = Vector3D.CrossProduct(p1 - p0, p2 - p0);
        if (n.LengthSquared < 1e-18) return;
        n.Normalize();
        int b = _pos.Count;
        _pos.Add(p0); _pos.Add(p1); _pos.Add(p2); _pos.Add(p3);
        for (int i = 0; i < 4; i++) _nrm.Add(n);
        _uv.Add(uv0); _uv.Add(uv1); _uv.Add(uv2); _uv.Add(uv3);
        _idx.Add(b); _idx.Add(b + 1); _idx.Add(b + 2);
        _idx.Add(b); _idx.Add(b + 2); _idx.Add(b + 3);
    }

    /// <summary>Flat-shaded triangle (own vertices and face normal: gives the faceted low-poly look).</summary>
    public void AddTriangle(Point3D p0, Point3D p1, Point3D p2, Point uv0, Point uv1, Point uv2)
    {
        var n = Vector3D.CrossProduct(p1 - p0, p2 - p0);
        if (n.LengthSquared < 1e-18) return;
        n.Normalize();
        int b = _pos.Count;
        _pos.Add(p0); _pos.Add(p1); _pos.Add(p2);
        _nrm.Add(n); _nrm.Add(n); _nrm.Add(n);
        _uv.Add(uv0); _uv.Add(uv1); _uv.Add(uv2);
        _idx.Add(b); _idx.Add(b + 1); _idx.Add(b + 2);
    }

    public void AddQuad(Point3D p0, Point3D p1, Point3D p2, Point3D p3) =>
        AddQuad(p0, p1, p2, p3, new Point(0, 0), new Point(1, 0), new Point(1, 1), new Point(0, 1));

    /// <summary>Horizontal quad (front side up) with texture coordinates from world x/y divided by <paramref name="tile"/>.</summary>
    public void AddGroundQuad(Point3D p0, Point3D p1, Point3D p2, Point3D p3, double tile) =>
        AddQuad(p0, p1, p2, p3, Uv(p0, tile), Uv(p1, tile), Uv(p2, tile), Uv(p3, tile));

    private static Point Uv(Point3D p, double tile) => new(p.X / tile, -p.Y / tile);

    /// <summary>Oriented box: centre, half sizes along its local axes, rotation about z (rad).</summary>
    public void AddBox(Point3D c, double hx, double hy, double hz, double rot = 0, bool bottom = false)
    {
        double cs = System.Math.Cos(rot), sn = System.Math.Sin(rot);
        Point3D P(double x, double y, double z) => new(c.X + x * cs - y * sn, c.Y + x * sn + y * cs, c.Z + z);
        var b0 = P(-hx, -hy, -hz); var b1 = P(hx, -hy, -hz); var b2 = P(hx, hy, -hz); var b3 = P(-hx, hy, -hz);
        var t0 = P(-hx, -hy, hz); var t1 = P(hx, -hy, hz); var t2 = P(hx, hy, hz); var t3 = P(-hx, hy, hz);
        AddQuad(t0, t1, t2, t3);
        AddQuad(b0, b1, t1, t0); AddQuad(b1, b2, t2, t1); AddQuad(b2, b3, t3, t2); AddQuad(b3, b0, t0, t3);
        if (bottom) AddQuad(b3, b2, b1, b0);
    }

    /// <summary>Cylinder between two points (smooth sides, capped).</summary>
    public void AddCylinder(Point3D a, Point3D b, double radius, int sides = 8, bool caps = true)
    {
        var axis = b - a;
        if (axis.LengthSquared < 1e-18) return;
        axis.Normalize();
        var u = System.Math.Abs(axis.Z) < 0.9 ? Vector3D.CrossProduct(axis, new Vector3D(0, 0, 1)) : Vector3D.CrossProduct(axis, new Vector3D(1, 0, 0));
        u.Normalize();
        var v = Vector3D.CrossProduct(axis, u);
        int baseIdx = _pos.Count;
        for (int i = 0; i <= sides; i++)
        {
            double ang = 2 * System.Math.PI * i / sides;
            var n = u * System.Math.Cos(ang) + v * System.Math.Sin(ang);
            _pos.Add(a + n * radius); _nrm.Add(n); _uv.Add(new Point(i / (double)sides, 1));
            _pos.Add(b + n * radius); _nrm.Add(n); _uv.Add(new Point(i / (double)sides, 0));
        }
        for (int i = 0; i < sides; i++)
        {
            int k = baseIdx + i * 2;
            _idx.Add(k); _idx.Add(k + 2); _idx.Add(k + 1);
            _idx.Add(k + 1); _idx.Add(k + 2); _idx.Add(k + 3);
        }
        if (!caps) return;
        foreach (var (p, nrm) in new[] { (b, axis), (a, -axis) })
        {
            int ci = _pos.Count;
            _pos.Add(p); _nrm.Add(nrm); _uv.Add(new Point(0.5, 0.5));
            for (int i = 0; i <= sides; i++)
            {
                double ang = 2 * System.Math.PI * i / sides;
                _pos.Add(p + (u * System.Math.Cos(ang) + v * System.Math.Sin(ang)) * radius); _nrm.Add(nrm); _uv.Add(new Point(0.5, 0.5));
            }
            for (int i = 0; i < sides; i++)
            {
                bool top = nrm == axis;
                _idx.Add(ci);
                _idx.Add(top ? ci + 1 + i : ci + 2 + i);
                _idx.Add(top ? ci + 2 + i : ci + 1 + i);
            }
        }
    }

    /// <summary>Ellipsoid (smooth normals) with radii rx = ry = r, rz.</summary>
    public void AddEllipsoid(Point3D c, double r, double rz, int slices = 8, int stacks = 5)
    {
        int baseIdx = _pos.Count;
        for (int i = 0; i <= stacks; i++)
        {
            double phi = System.Math.PI * i / stacks; // 0 = top
            double sp = System.Math.Sin(phi), cp = System.Math.Cos(phi);
            for (int j = 0; j <= slices; j++)
            {
                double th = 2 * System.Math.PI * j / slices;
                var n = new Vector3D(sp * System.Math.Cos(th), sp * System.Math.Sin(th), cp);
                _pos.Add(new Point3D(c.X + r * n.X, c.Y + r * n.Y, c.Z + rz * n.Z));
                var nn = new Vector3D(n.X / r, n.Y / r, n.Z / rz); nn.Normalize();
                _nrm.Add(nn); _uv.Add(new Point(j / (double)slices, i / (double)stacks));
            }
        }
        int row = slices + 1;
        for (int i = 0; i < stacks; i++)
            for (int j = 0; j < slices; j++)
            {
                int k = baseIdx + i * row + j;
                _idx.Add(k); _idx.Add(k + row); _idx.Add(k + 1);
                _idx.Add(k + 1); _idx.Add(k + row); _idx.Add(k + row + 1);
            }
    }

    /// <summary>Flat ring (annulus) facing +z.</summary>
    public void AddRing(Point3D c, double rIn, double rOut, int sides = 40)
    {
        for (int i = 0; i < sides; i++)
        {
            double a0 = 2 * System.Math.PI * i / sides, a1 = 2 * System.Math.PI * (i + 1) / sides;
            Point3D P(double r, double a) => new(c.X + r * System.Math.Cos(a), c.Y + r * System.Math.Sin(a), c.Z);
            AddQuad(P(rIn, a0), P(rOut, a0), P(rOut, a1), P(rIn, a1));
        }
    }

    /// <summary>Flat disc facing +z.</summary>
    public void AddDisc(Point3D c, double r, int sides = 24)
    {
        int ci = _pos.Count;
        _pos.Add(c); _nrm.Add(new Vector3D(0, 0, 1)); _uv.Add(new Point(0.5, 0.5));
        for (int i = 0; i <= sides; i++)
        {
            double a = 2 * System.Math.PI * i / sides;
            _pos.Add(new Point3D(c.X + r * System.Math.Cos(a), c.Y + r * System.Math.Sin(a), c.Z));
            _nrm.Add(new Vector3D(0, 0, 1));
            _uv.Add(new Point(0.5 + 0.5 * System.Math.Cos(a), 0.5 - 0.5 * System.Math.Sin(a)));
        }
        for (int i = 0; i < sides; i++) { _idx.Add(ci); _idx.Add(ci + 1 + i); _idx.Add(ci + 2 + i); }
    }

    public MeshGeometry3D ToMesh()
    {
        var m = new MeshGeometry3D { Positions = _pos, Normals = _nrm, TextureCoordinates = _uv, TriangleIndices = _idx };
        m.Freeze();
        return m;
    }

    public GeometryModel3D ToModel(Material material, Material? back = null)
    {
        var g = new GeometryModel3D(ToMesh(), material) { BackMaterial = back };
        g.Freeze();
        return g;
    }
}
