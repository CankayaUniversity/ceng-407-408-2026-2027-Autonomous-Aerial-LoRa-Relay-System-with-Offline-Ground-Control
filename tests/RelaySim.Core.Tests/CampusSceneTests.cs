using RelaySim.Core.Math;
using RelaySim.Core.Rf;
using RelaySim.Core.Sim;
using RelaySim.Core.World;

namespace RelaySim.Core.Tests;

public class CampusSceneTests
{
    private static string Repo([System.Runtime.CompilerServices.CallerFilePath] string here = "") =>
        Path.GetFullPath(Path.Combine(Path.GetDirectoryName(here)!, "..", ".."));

    private static CampusScene LoadCampus() => SceneLoader.Load(Path.Combine(Repo(), "scenes", "cankaya-campus.json"));

    [Fact]
    public void OrientedBox_RotatedHitAndMiss()
    {
        // 40 m × 10 m building, long axis bearing 45° (towards North-East), 12 m high, centred at origin.
        var b = Building.FromCenter("diag", 0, 0, 40, 10, 45, 0, 12);
        Assert.Equal(45, b.BearingDeg, 9);
        Assert.True(b.Contains(new Vec3(12, 12, 5)));    // on the long axis, 17 m from centre
        Assert.False(b.Contains(new Vec3(12, -12, 5)));  // same distance across the short axis
        // A segment along the North-West diagonal crosses only the 10 m width.
        Assert.True(b.IntersectSegment(new Vec3(-20, 20, 5), new Vec3(20, -20, 5), out double t0, out double t1));
        Assert.Equal(10.0 / System.Math.Sqrt(3200), t1 - t0, 6);
        // Passing the tip of the long axis just outside misses; an AABB of the same building would hit.
        var a = new Vec3(14, 20, 5); var c = new Vec3(20, 14, 5); // crosses the long axis 24 m from centre (tip at 20 m)
        Assert.False(b.IntersectSegment(a, c, out _, out _));
        Assert.True(b.Bounds.IntersectSegment(a, c, out _, out _));
    }

    [Fact]
    public void CampusCsv_LoadsAllBuildings_WithBearingAndEstimatedHeights()
    {
        var scene = LoadCampus();
        Assert.Equal(31, scene.Buildings.Count);
        var l = scene.Buildings.Single(b => b.Name.StartsWith("L Blok"));
        Assert.Equal(74.7, l.Size.X, 6);
        Assert.Equal(23.0, l.Size.Y, 6);
        Assert.Equal(72.1, l.BearingDeg, 6);
        Assert.True(l.HeightEstimated);
        Assert.Equal(10.5, l.HeightAboveGround, 6); // default 3 floors × 3.5 m until kat_sayisi is filled in
        Assert.True(l.Height >= l.HeightAboveGround, "on a slope the walls start at the lowest ground point");
        foreach (var (x, y) in l.Corners()) Assert.True(scene.Terrain.HeightAt(x, y) >= l.BaseZ, "building must not float above the slope");
        var kiosk = scene.Buildings.Single(b => b.Name == "İsimsiz yapı 7"); // 17 m² structure
        Assert.Equal(3.5, kiosk.HeightAboveGround, 6);
        // ENU from lat/lon agrees with the CSV's own metric x/y (offset by the scene origin 650/430 m).
        Assert.InRange(l.Center.X, 665.59 - 650 - 1, 665.59 - 650 + 1);
        Assert.InRange(l.Center.Y, 424.45 - 430 - 1, 424.45 - 430 + 1);
    }

    [Fact]
    public void EngineeringBlocks_DoNotOverlap()
    {
        // L, M, N blocks are parallel slabs ~28 m apart; with the bearing convention right they must not intersect.
        var scene = LoadCampus();
        var blocks = scene.Buildings.Where(b => b.Name[0] is 'L' or 'M' or 'N' && b.Name[1] == ' ').ToList();
        Assert.Equal(3, blocks.Count);
        foreach (var x in blocks)
            foreach (var y in blocks.Where(y => y != x))
                Assert.False(x.Contains(y.Center with { Z = 1 }), $"{x.Name} contains centre of {y.Name}");
    }

    [Fact]
    public void CampusScene_PointsOutsideBuildings_DirectLinkBlocked_RelayFound()
    {
        var scene = LoadCampus();
        var pts = new List<(string, Vec3)> { ("A", scene.NodeA), ("B", scene.NodeB), ("home", scene.Home) };
        pts.AddRange(scene.AccessiblePoints.Where(p => p.Kind != AccessiblePointKind.Rooftop).Select(p => (p.Name, p.Position)));
        foreach (var (name, p) in pts)
            Assert.False(scene.Buildings.Any(b => b.Contains(p)), $"{name} at {p} is inside a building");

        var cfg = SimConfig.Load(Path.Combine(Repo(), "config", "sim-params.json"));
        var model = new PropagationModel(scene, cfg.Rf);
        var direct = model.Compute(RadioEndpoint.Vertical(scene.NodeA), RadioEndpoint.Vertical(scene.NodeB));
        Assert.False(direct.LineOfSight);
        Assert.True(direct.PacketSuccess < 0.01);

        var plan = new RelayPlanner(model).Plan(scene.NodeA, scene.NodeB);
        Assert.False(plan.AerialDegraded);
        Assert.True(plan.Aerial!.WorstMarginDb >= 10);
    }

    [Fact]
    public void CampusScene_FullFlight_NeverEntersABuilding()
    {
        var scene = LoadCampus();
        var cfg = SimConfig.Load(Path.Combine(Repo(), "config", "sim-params.json"));
        using var eng = new SimulationEngine(cfg, scene) { LoggingEnabled = false };
        var target = new RelayPlanner(eng.Propagation).Plan(scene.NodeA, scene.NodeB).Aerial!.Position;
        eng.Reset(Scenario.FullFlight, target);
        eng.Start(realTime: false);
        for (int i = 0; i < 80 * cfg.Timing.PhysicsHz; i++)
        {
            eng.Step();
            var p = eng.Snapshot.State.Position;
            Assert.False(scene.Buildings.Any(b => b.Contains(p)), $"UAV inside a building at {p}");
        }
        Assert.True(eng.Snapshot.Arrived);
    }
}
