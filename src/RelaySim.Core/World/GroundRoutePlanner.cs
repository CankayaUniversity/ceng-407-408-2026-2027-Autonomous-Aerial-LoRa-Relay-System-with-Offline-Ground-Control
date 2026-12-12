using RelaySim.Core.Math;

namespace RelaySim.Core.World;

/// <summary>
/// Ground route for the node vehicles: a straight line when it is clear of buildings,
/// otherwise an 8-connected A* path on a grid around the building footprints, shortened by
/// string-pulling. Buildings are impassable (vehicle half-width <see cref="HardMarginM"/>);
/// cells within <see cref="ClearanceM"/> of a wall cost extra so routes keep off the walls.
/// A vehicle that starts closer to a wall than the half-width may drive out of that band.
/// </summary>
public sealed class GroundRoutePlanner
{
    private readonly CampusScene _scene;
    private readonly double _cell, _min;
    private readonly int _n;
    private readonly byte[] _grid; // 0 free, 1 near a wall (penalised), 2 within the vehicle half-width, 3 inside a building

    public double HardMarginM { get; } = 1.2;
    /// <summary>Steepest ground a vehicle drives on (rise over run); steeper cells are impassable.</summary>
    public double MaxSlope { get; } = 0.30;
    public double ClearanceM { get; } = 3.5;
    /// <summary>Margin used when shortening the path (between hard margin and clearance).</summary>
    private const double PullMarginM = 2.2;

    public GroundRoutePlanner(CampusScene scene, double cellM = 4)
    {
        _scene = scene;
        _cell = cellM;
        _min = -scene.Extent;
        _n = (int)System.Math.Ceiling(2 * scene.Extent / cellM) + 1;
        _grid = new byte[_n * _n];
        if (scene.Terrain.Heights is not null)
            for (int i = 0; i < _n; i++)
                for (int j = 0; j < _n; j++)
                    if (scene.Terrain.SlopeAt(X(i), X(j)) > MaxSlope) _grid[i * _n + j] = 3;
        foreach (var b in scene.Buildings)
        {
            var bb = b.Bounds;
            int i0 = Cell(bb.Min.X - ClearanceM - cellM), i1 = Cell(bb.Max.X + ClearanceM + cellM);
            int j0 = Cell(bb.Min.Y - ClearanceM - cellM), j1 = Cell(bb.Max.Y + ClearanceM + cellM);
            for (int i = System.Math.Max(i0, 0); i <= System.Math.Min(i1, _n - 1); i++)
                for (int j = System.Math.Max(j0, 0); j <= System.Math.Min(j1, _n - 1); j++)
                {
                    double x = X(i), y = X(j);
                    byte v = b.ContainsXY(x, y, 0) ? (byte)3 : b.ContainsXY(x, y, HardMarginM) ? (byte)2 : b.ContainsXY(x, y, ClearanceM) ? (byte)1 : (byte)0;
                    if (v > _grid[i * _n + j]) _grid[i * _n + j] = v;
                }
        }
    }

    private int Cell(double v) => (int)System.Math.Round((v - _min) / _cell);
    private double X(int i) => _min + i * _cell;

    /// <summary>A point a vehicle may drive to: inside the scene, outside every building (with the vehicle half-width), not too steep.</summary>
    public bool IsFree(double x, double y) =>
        System.Math.Abs(x) <= _scene.Extent && System.Math.Abs(y) <= _scene.Extent &&
        !_scene.Buildings.Any(b => b.ContainsXY(x, y, HardMarginM)) && _scene.Terrain.SlopeAt(x, y) <= MaxSlope;

    public bool IsSteep(double x, double y) => _scene.Terrain.SlopeAt(x, y) > MaxSlope;

    private bool SegmentFree(double x0, double y0, double x1, double y1, double margin)
    {
        double len = System.Math.Sqrt((x1 - x0) * (x1 - x0) + (y1 - y0) * (y1 - y0));
        int steps = System.Math.Max(1, (int)System.Math.Ceiling(len / 1.0));
        for (int k = 0; k <= steps; k++)
        {
            double t = (double)k / steps, x = x0 + (x1 - x0) * t, y = y0 + (y1 - y0) * t;
            if (System.Math.Abs(x) > _scene.Extent || System.Math.Abs(y) > _scene.Extent) return false;
            if (k > 0 && k < steps && _scene.Terrain.SlopeAt(x, y) > MaxSlope) return false;
            foreach (var b in _scene.Buildings)
                if (b.ContainsXY(x, y, margin)) return false;
        }
        return true;
    }

    /// <summary>
    /// Waypoints from <paramref name="from"/> (excluded) to <paramref name="to"/> (included), with
    /// Z = 0 (the vehicle keeps its own antenna height above ground). Null if the destination is
    /// inside a building/outside the scene or not reachable.
    /// </summary>
    public IReadOnlyList<Vec3>? Plan(Vec3 from, Vec3 to)
    {
        if (!IsFree(to.X, to.Y)) return null;
        if (SegmentFree(from.X, from.Y, to.X, to.Y, PullMarginM)) return [new Vec3(to.X, to.Y, 0)];

        int s = Index(from), g = Index(to);
        if (s < 0 || g < 0) return null;
        var cost = new float[_n * _n];
        var came = new int[_n * _n];
        System.Array.Fill(cost, float.PositiveInfinity);
        var closed = new bool[_n * _n];
        var open = new PriorityQueue<int, float>();
        cost[s] = 0; came[s] = -1;
        open.Enqueue(s, 0);
        int gi = g / _n, gj = g % _n;
        ReadOnlySpan<(int di, int dj, float c)> moves =
        [
            (1, 0, 1), (-1, 0, 1), (0, 1, 1), (0, -1, 1),
            (1, 1, 1.41421356f), (1, -1, 1.41421356f), (-1, 1, 1.41421356f), (-1, -1, 1.41421356f),
        ];
        bool found = false;
        while (open.TryDequeue(out int cur, out _))
        {
            if (closed[cur]) continue;
            if (cur == g) { found = true; break; }
            closed[cur] = true;
            int ci = cur / _n, cj = cur % _n;
            foreach (var (di, dj, c) in moves)
            {
                int ni = ci + di, nj = cj + dj;
                if (ni < 0 || nj < 0 || ni >= _n || nj >= _n) continue;
                int nx = ni * _n + nj;
                if (closed[nx]) continue;
                bool endpoint = nx == g || nx == s;
                if (!endpoint && (_grid[nx] == 3 || (_grid[nx] == 2 && _grid[cur] < 2))) continue; // may only drive out of the wall band
                // No corner cutting past a building cell.
                if (di != 0 && dj != 0 && (_grid[ci * _n + nj] == 3 || _grid[ni * _n + cj] == 3)) continue;
                float step = c * (_grid[nx] == 1 && !endpoint ? 4f : 1f);
                float nc = cost[cur] + step;
                if (nc >= cost[nx]) continue;
                cost[nx] = nc; came[nx] = cur;
                float h = (float)System.Math.Sqrt((ni - gi) * (ni - gi) + (nj - gj) * (nj - gj));
                open.Enqueue(nx, nc + h);
            }
        }
        if (!found) return null;

        var cells = new List<Vec3>();
        for (int c = g; c != -1; c = came[c]) cells.Add(new Vec3(X(c / _n), X(c % _n), 0));
        cells.Reverse();
        cells[0] = new Vec3(from.X, from.Y, 0);
        cells[^1] = new Vec3(to.X, to.Y, 0);

        // String-pulling: from each anchor jump to the farthest cell still in clear view.
        var route = new List<Vec3>();
        int a = 0;
        while (a < cells.Count - 1)
        {
            int best = a + 1;
            for (int j = cells.Count - 1; j > a + 1; j--)
                if (SegmentFree(cells[a].X, cells[a].Y, cells[j].X, cells[j].Y, PullMarginM)) { best = j; break; }
            route.Add(cells[best]);
            a = best;
        }
        return route;
    }

    private int Index(Vec3 p)
    {
        int i = Cell(p.X), j = Cell(p.Y);
        return i < 0 || j < 0 || i >= _n || j >= _n ? -1 : i * _n + j;
    }

    /// <summary>Total horizontal length of a route starting at <paramref name="from"/>, m.</summary>
    public static double Length(Vec3 from, IEnumerable<Vec3> route)
    {
        double len = 0; var p = from;
        foreach (var w in route) { len += System.Math.Sqrt((w.X - p.X) * (w.X - p.X) + (w.Y - p.Y) * (w.Y - p.Y)); p = w; }
        return len;
    }
}
