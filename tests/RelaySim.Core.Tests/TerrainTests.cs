using RelaySim.Core.Math;
using RelaySim.Core.Rf;
using RelaySim.Core.Sim;
using RelaySim.Core.World;

namespace RelaySim.Core.Tests;

/// <summary>Elevation grid (SRTM-derived campus DEM): loading, low-poly surface, seating, LOS and flight clearance.</summary>
public class TerrainTests
{
    private static string Repo([System.Runtime.CompilerServices.CallerFilePath] string here = "") =>
        Path.GetFullPath(Path.Combine(Path.GetDirectoryName(here)!, "..", ".."));

    /// <summary>East–west ridge: 0 m everywhere except a 40 m high band of grid rows around north = 0.</summary>
    private static Terrain Ridge()
    {
        var h = new double[21, 21];
        for (int c = 0; c < 21; c++) { h[9, c] = 20; h[10, c] = 40; h[11, c] = 20; }
        return new Terrain { Heights = h, CellSize = 20, OriginEast = -200, OriginNorth = -200 };
    }

    private static CampusScene Scene(Terrain t) => new()
    {
        Name = "ridge",
        Geo = new GeoReference(39.8, 32.5),
        Terrain = t,
        Buildings = [],
        NodeA = new Vec3(0, -120, 2.6),
        NodeB = new Vec3(0, 120, 2.6),
        Extent = 200,
    };

    [Fact]
    public void CampusDem_LoadsWithPlausibleRelief()
    {
        var scene = SceneLoader.Load(Path.Combine(Repo(), "scenes", "cankaya-campus.json"));
        var t = scene.Terrain;
        Assert.NotNull(t.Heights);
        Assert.Equal(71, t.Heights!.GetLength(0));
        Assert.Equal(71, t.Heights.GetLength(1));
        Assert.InRange(t.HeightAt(0, 0), -1.0, 1.0); // heights are relative to the scene origin (1006.6 m ASL)
        double min = double.MaxValue, max = double.MinValue;
        foreach (var v in t.Heights) { min = System.Math.Min(min, v); max = System.Math.Max(max, v); }
        Assert.InRange(min, -60, -25); // SRTM around the campus: ≈ 962–1056 m ASL
        Assert.InRange(max, 30, 60);
        Assert.Equal(1006.6, scene.Geo.OriginAlt, 6);
    }

    [Fact]
    public void HeightAt_IsTheTriangulatedLowPolySurface()
    {
        var h = new double[,] { { 0, 10 }, { 20, 40 } }; // [north row, east col]
        var t = new Terrain { Heights = h, CellSize = 10 };
        Assert.Equal(0, t.HeightAt(0, 0), 9);
        Assert.Equal(10, t.HeightAt(10, 0), 4); // grid edge: index clamped just inside the last cell
        Assert.Equal(20, t.HeightAt(0, 10), 4);
        Assert.Equal(40, t.HeightAt(10, 10), 4);
        // South-west triangle (0,0)-(10,0)-(0,10) is the plane z = x + 2y.
        Assert.Equal(2 + 2 * 3, t.HeightAt(2, 3), 9);
        // North-east triangle (10,10)-(0,10)-(10,0): plane through 40, 20, 10.
        Assert.Equal(40 - 20 * 0.2 - 30 * 0.1, t.HeightAt(8, 9), 9);
        // Along the shared diagonal both triangles agree (no cracks in the mesh).
        Assert.Equal(15, t.HeightAt(5, 5), 9);
        Assert.Equal(0.0, new Terrain().SlopeAt(3, 3));
    }

    [Fact]
    public void Building_OnSlope_SinksToLowestCorner_KeepsNominalHeight()
    {
        var t = new Terrain { Heights = new double[,] { { 0, 0 }, { 30, 30 } }, CellSize = 100, OriginEast = -50, OriginNorth = -50 };
        var b = Building.OnTerrain("Yamaç", 0, 0, 40, 20, 0, 10.5, t);
        foreach (var (x, y) in b.Corners()) Assert.True(t.HeightAt(x, y) >= b.BaseZ, "walls must reach the ground at every corner");
        Assert.Equal(10.5, b.HeightAboveGround, 6);
        Assert.True(b.Height > 10.5, "downhill side is taller than the nominal height");
    }

    [Fact]
    public void Ridge_BlocksLowLink_ButNotARelayAboveIt()
    {
        var scene = Scene(Ridge());
        Assert.False(scene.LineOfSight(scene.NodeA, scene.NodeB));
        var relay = new Vec3(0, 0, 60);
        Assert.True(scene.LineOfSight(scene.NodeA, relay));
        Assert.True(scene.LineOfSight(relay, scene.NodeB));

        var cfg = SimConfig.Load(Path.Combine(Repo(), "config", "sim-params.json"));
        var m = new PropagationModel(scene, cfg.Rf);
        var blocked = m.MeanPathLoss(scene.NodeA, scene.NodeB);
        Assert.False(blocked.Los);
        var clear = m.MeanPathLoss(scene.NodeA + new Vec3(0, 0, 80), scene.NodeB + new Vec3(0, 0, 80));
        Assert.True(clear.Los);
        Assert.True(blocked.PathLossDb > clear.PathLossDb + cfg.Rf.BuildingLossDb - 1);
        Assert.True(blocked.TerrainLossDb > 20, $"ridge 37 m above the line: {blocked.TerrainLossDb:F1} dB");
        Assert.Equal(0, clear.ObstacleLossDb, 6);
    }

    /// <summary>Terrain with east–west ridges (constant along east) at the given north positions and heights, 5 m grid.</summary>
    private static Terrain Ridges(params (double North, double Height)[] ridges)
    {
        const int n = 201; // −500 … +500 m
        var h = new double[n, n];
        for (int r = 0; r < n; r++)
        {
            double north = -500 + r * 5.0, z = 0;
            foreach (var (rn, rh) in ridges) z = System.Math.Max(z, rh * System.Math.Max(0, 1 - System.Math.Abs(north - rn) / 10)); // 20 m wide triangle
            for (int c = 0; c < n; c++) h[r, c] = z;
        }
        return new Terrain { Heights = h, CellSize = 5, OriginEast = -500, OriginNorth = -500 };
    }

    private static double Lambda => new RfParameters().WavelengthM;

    [Fact]
    public void KnifeEdge_MatchesItuFormulaAndReportValues()
    {
        // Typical values from the RF model v4 summary.
        Assert.Equal(0, KnifeEdge.J(-0.85), 9);                // ≥ 60 % of the zone clear
        Assert.Equal(0, KnifeEdge.J(-0.78), 9);
        Assert.InRange(KnifeEdge.J(-0.5), 1.5, 2.5);           // ≈ 2 dB
        Assert.InRange(KnifeEdge.J(0), 5.9, 6.1);              // grazing: ≈ 6 dB
        Assert.InRange(KnifeEdge.J(1), 13.8, 14.1);            // ≈ 14 dB
        Assert.InRange(KnifeEdge.J(2), 18.8, 19.3);            // ≈ 19 dB
        Assert.Equal(-0.85, KnifeEdge.NuForClearance(0.6), 2);
        // First Fresnel zone radius at mid-path, 868.1 MHz: 200 m → 4.2, 500 m → 6.6, 1 km → 9.3 m.
        Assert.Equal(4.2, KnifeEdge.FresnelRadius(Lambda, 100, 100), 1);
        Assert.Equal(6.6, KnifeEdge.FresnelRadius(Lambda, 250, 250), 1);
        Assert.Equal(9.3, KnifeEdge.FresnelRadius(Lambda, 500, 500), 1);

        // One ridge at mid-path, 15 m above the line: ν = h·√(2/λ·(1/d1 + 1/d2)), loss = J(ν).
        var a = new Vec3(0, -400, 40); var b = new Vec3(0, 400, 40);
        var r = KnifeEdge.Compute(Scene(Ridges((0, 55))), a, b, Lambda);
        Assert.Equal(1, r.Edges);
        Assert.Equal(r.DominantLossDb, r.DiffractionLossDb, 9); // one hill: multi-edge = single knife edge
        double nu = 15 * System.Math.Sqrt(2 / Lambda * (1 / 400.0 + 1 / 400.0));
        Assert.Equal(nu, r.Nu, 3);
        Assert.Equal(KnifeEdge.J(nu), r.DiffractionLossDb, 3);
        Assert.Equal(-nu / System.Math.Sqrt(2) * 100, r.ClearancePct, 1);
        Assert.False(r.CriticalIsBuilding);
    }

    [Fact]
    public void TerrainLoss_DependsOnEachHill()
    {
        var a = new Vec3(0, -400, 2.6); var b = new Vec3(0, 400, 2.6);
        double L(Terrain t) => KnifeEdge.Compute(Scene(t), a, b, Lambda).DiffractionLossDb;
        double none = L(Ridges()), grazing = L(Ridges((0, 2.6))), low = L(Ridges((0, 10))), high = L(Ridges((0, 30)));
        double twoHills = L(Ridges((-150, 30), (150, 30)));
        double nearEnd = L(Ridges((-350, 10)));
        // Flat ground with 2.6 m antennas over 800 m fills part of the Fresnel zone (ν ≈ −0.44): a few dB,
        // as the v4 model accepts (no calibration parameter for diffraction).
        Assert.InRange(none, 1.5, 3.5);
        // Line just touches the top: ν = 0 → 6 dB; the low ground on both sides of the hill adds a little.
        Assert.InRange(KnifeEdge.Compute(Scene(Ridges((0, 2.6))), a, b, Lambda, multiEdge: false).DiffractionLossDb, 5.9, 6.1);
        Assert.InRange(grazing, 6.0, 8.0);
        Assert.True(low > grazing + 5 && high > low + 5, $"deeper hill must cost more: {grazing:F1} / {low:F1} / {high:F1}");
        // Two separate hills cost more than one (Deygout); the report's single-edge model keeps only the dominant one.
        double oneOfTwo = L(Ridges((-150, 30)));
        Assert.True(twoHills > oneOfTwo + 10, $"two hills ({twoHills:F1}) must cost more than one ({oneOfTwo:F1})");
        var single = KnifeEdge.Compute(Scene(Ridges((-150, 30), (150, 30))), a, b, Lambda, multiEdge: false);
        Assert.Equal(oneOfTwo, single.DiffractionLossDb, 3);
        Assert.Equal(1, single.Edges);
        Assert.Equal(2, KnifeEdge.Compute(Scene(Ridges((-150, 30), (150, 30))), a, b, Lambda).Edges);
        Assert.True(nearEnd > low, "the same hill close to an antenna blocks more of the path than at mid-path");
        // Low hill well below a high link: Fresnel zone clear → no loss.
        Assert.Equal(0, KnifeEdge.Compute(Scene(Ridges((0, 10))), a + new Vec3(0, 0, 60), b + new Vec3(0, 0, 60), Lambda).DiffractionLossDb, 6);
    }

    [Fact]
    public void BuildingCountModel_StillAvailable()
    {
        var scene = Scene(Ridge());
        var cfg = SimConfig.Load(Path.Combine(Repo(), "config", "sim-params.json"));
        Assert.Equal("multiEdge", cfg.Rf.ObstacleModel);
        cfg.Rf.ObstacleModel = "buildingCount";
        var legacy = new PropagationModel(scene, cfg.Rf).MeanPathLoss(scene.NodeA, scene.NodeB);
        Assert.Equal(cfg.Rf.BuildingLossDb, legacy.ObstacleLossDb, 6);
        cfg.Rf.ObstacleModel = "knifeEdge";
        var single = new PropagationModel(scene, cfg.Rf).MeanPathLoss(scene.NodeA, scene.NodeB);
        Assert.Equal(KnifeEdge.J(single.Nu), single.ObstacleLossDb, 9); // report model: dominant obstacle only
        cfg.Rf.ObstacleModel = "multiEdge";
        var v4 = new PropagationModel(scene, cfg.Rf).MeanPathLoss(scene.NodeA, scene.NodeB);
        Assert.True(v4.ObstacleLossDb > legacy.ObstacleLossDb, "a 40 m ridge 120 m from each node is a deep obstruction");
    }

    [Fact]
    public void Vehicles_DoNotDriveUpSteepSlopes()
    {
        var scene = Scene(Ridge()); // ridge faces rise 20 m over 20 m: 100 % slope
        var planner = new GroundRoutePlanner(scene);
        Assert.False(planner.IsFree(0, -10));
        Assert.True(planner.IsFree(0, -120));
        Assert.Null(planner.Plan(scene.NodeA, scene.NodeB)); // the ridge spans the whole map
    }

    [Fact]
    public void Flight_OverHillyCampus_StaysAboveGroundAndOutOfBuildings()
    {
        var cfg = SimConfig.Load(Path.Combine(Repo(), "config", "sim-params.json"));
        var scene = SceneLoader.Load(Path.Combine(Repo(), "scenes", "cankaya-campus.json"));
        using var eng = new SimulationEngine(cfg, scene) { LoggingEnabled = false };
        eng.Reset(Scenario.FullFlight, null);
        eng.Start(realTime: false);
        bool airborne = false;
        double minAgl = double.MaxValue;
        for (int i = 0; i < 75 * cfg.Timing.PhysicsHz; i++)
        {
            eng.Step();
            var p = eng.Snapshot.State.Position;
            double agl = p.Z - scene.Terrain.HeightAt(p.X, p.Y);
            if (agl > 5) airborne = true;
            if (airborne) minAgl = System.Math.Min(minAgl, agl);
            Assert.DoesNotContain(scene.Buildings, b => b.Contains(p));
        }
        var s = eng.Snapshot;
        Assert.Equal(MissionPhase.Airborne, s.Phase); // direct A↔B is blocked by the hill and buildings
        Assert.True(airborne);
        Assert.True(minAgl > 4, $"minimum height above ground in flight was {minAgl:F1} m");
        Assert.True(s.Arrived, "drone should reach the FR4 relay point within 75 s");
    }
}
