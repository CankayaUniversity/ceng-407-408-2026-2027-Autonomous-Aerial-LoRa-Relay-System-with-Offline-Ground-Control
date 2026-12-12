using RelaySim.Core.Math;
using RelaySim.Core.Sim;
using RelaySim.Core.World;

namespace RelaySim.Core.Tests;

/// <summary>Node vehicles: ground routing around buildings, driving, and the link-loss launch it causes.</summary>
public class VehicleTests
{
    private static string Repo([System.Runtime.CompilerServices.CallerFilePath] string here = "") =>
        Path.GetFullPath(Path.Combine(Path.GetDirectoryName(here)!, "..", ".."));

    private static (SimConfig, CampusScene) Load(string scene = "campus-demo.json") =>
        (SimConfig.Load(Path.Combine(Repo(), "config", "sim-params.json")), SceneLoader.Load(Path.Combine(Repo(), "scenes", scene)));

    private static void Run(SimulationEngine eng, double seconds)
    {
        for (int i = 0; i < seconds * eng.Config.Timing.PhysicsHz; i++) eng.Step();
    }

    [Fact]
    public void GroundRoute_GoesAroundBuildings_AndRejectsDestinationsInside()
    {
        var (_, scene) = Load("cankaya-campus.json");
        var planner = new GroundRoutePlanner(scene);
        var src = scene.NodeA; var to = scene.NodeB;
        Assert.Contains(scene.Buildings, b => b.IntersectSegment(src with { Z = 1 }, to with { Z = 1 }, out _, out _)); // straight line is blocked

        var route = planner.Plan(src, to);
        Assert.NotNull(route);
        Assert.True(route!.Count > 1);
        Assert.Equal(to.X, route[^1].X, 6);
        var p = src;
        foreach (var w in route)
        {
            for (int k = 0; k <= 50; k++)
            {
                double x = p.X + (w.X - p.X) * k / 50, y = p.Y + (w.Y - p.Y) * k / 50;
                Assert.DoesNotContain(scene.Buildings, b => b.ContainsXY(x, y, 0.5));
            }
            p = w;
        }
        var lBlok = scene.Buildings.Single(b => b.Name.StartsWith("L Blok"));
        Assert.Null(planner.Plan(src, lBlok.Center));
        Assert.False(planner.IsFree(lBlok.Center.X, lBlok.Center.Y));
    }

    [Fact]
    public void Vehicle_DrivesAtSpeed_KeepsAntennaHeight_AndResetReturnsToStart()
    {
        var (cfg, scene) = Load();
        var start = scene.NodeB;
        using var eng = new SimulationEngine(cfg, scene) { LoggingEnabled = false };
        eng.Reset(Scenario.FullFlight, scene.DefaultTarget);
        var dest = new Vec3(start.X, start.Y - 60, 0);
        eng.SetNodeDestination('B', dest, 6);
        eng.Start(realTime: false);
        Run(eng, 5);
        var nb = eng.Snapshot.NodeB!;
        Assert.True(nb.Moving);
        Assert.Equal(30, Vec3.Distance(start with { Z = 0 }, nb.Position with { Z = 0 }), 1);
        Assert.Equal(start.Z, nb.Position.Z, 6);
        Assert.Equal(nb.Position, scene.NodeB); // the RF model sees the moving vehicle

        Run(eng, 6);
        Assert.False(eng.Snapshot.NodeB!.Moving);
        Assert.Equal(dest.Y, eng.Snapshot.NodeB.Position.Y, 6);

        eng.Reset(Scenario.FullFlight, scene.DefaultTarget);
        eng.Pump();
        Assert.Equal(start, eng.Snapshot.NodeB!.Position);
        Assert.True(eng.Snapshot.NodeB.Moving, "reset replays the drive: destination kept, route re-planned");
    }

    [Fact]
    public void VehiclesDriveApart_LinkDrops_UavLaunchesAndFollows()
    {
        var (cfg, scene) = Load();
        var farB = scene.NodeB;                       // behind the buildings: no direct link
        scene.NodeB = scene.NodeA + new Vec3(40, 0, 0); // start together: direct link works
        using var eng = new SimulationEngine(cfg, scene) { LoggingEnabled = false };
        var events = new List<SimEvent>();
        eng.EventRaised += events.Add;
        eng.Reset(Scenario.FullFlight);
        eng.SetNodeDestination('B', farB, 10);
        eng.Start(realTime: false);

        Run(eng, 3);
        Assert.Equal(MissionPhase.Standby, eng.Snapshot.Phase);
        Assert.True(Vec3.Distance(eng.Snapshot.State.Position, scene.Home) < 1e-9, "UAV rides on vehicle A");

        double t = 3;
        while (eng.Snapshot.Phase != MissionPhase.Airborne && t < 80) { Run(eng, 1); t += 1; }
        var s = eng.Snapshot;
        Assert.Equal(MissionPhase.Airborne, s.Phase);
        Assert.Contains(events, e => e.Kind == "link_lost");
        Assert.Contains(events, e => e.Kind == "relay_plan");
        Assert.NotNull(s.LastPlan?.Aerial);
        Assert.True(s.DirectMarginAvgDb < cfg.Mission.LaunchMarginDb);

        // B keeps driving; the relay point is re-planned and the UAV ends up serving both vehicles.
        Run(eng, 90);
        s = eng.Snapshot;
        Assert.False(s.NodeB!.Moving);
        Assert.Contains(events, e => e.Kind == "node_arrived");
        Assert.True(s.Arrived, $"distance {s.DistanceToTarget:F1} m");
        Assert.NotNull(s.LinkRestoreTime);
        Assert.True(s.Channel!.AR.PacketSuccess > 0.9 && s.Channel.RB.PacketSuccess > 0.9,
                    $"relay links P_AR {s.Channel.AR.PacketSuccess:F2} P_RB {s.Channel.RB.PacketSuccess:F2}");
    }

    [Fact]
    public void RelayReplans_WhenVehiclesMoveAfterLaunch()
    {
        var (cfg, scene) = Load();
        using var eng = new SimulationEngine(cfg, scene) { LoggingEnabled = false };
        var events = new List<SimEvent>();
        eng.EventRaised += events.Add;
        eng.Reset(Scenario.FullFlight);
        eng.Start(realTime: false);
        Run(eng, 30);
        Assert.Equal(MissionPhase.Airborne, eng.Snapshot.Phase);
        var first = eng.Snapshot.Target;

        eng.SetNodeDestination('A', scene.NodeA + new Vec3(0, -120, 0), 10);
        Run(eng, 40);
        Assert.Contains(events, e => e.Kind == "retarget");
        Assert.True(Vec3.Distance(first, eng.Snapshot.Target) > 2);
    }
}
