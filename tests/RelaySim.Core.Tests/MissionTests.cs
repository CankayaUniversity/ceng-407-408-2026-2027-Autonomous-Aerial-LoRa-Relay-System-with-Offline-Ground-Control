using RelaySim.Core.Math;
using RelaySim.Core.Rf;
using RelaySim.Core.Sim;
using RelaySim.Core.World;

namespace RelaySim.Core.Tests;

/// <summary>Launch rule: the UAV rides on vehicle A and launches only when the direct A↔B link is lost.</summary>
public class MissionTests
{
    private static string Repo([System.Runtime.CompilerServices.CallerFilePath] string here = "") =>
        Path.GetFullPath(Path.Combine(Path.GetDirectoryName(here)!, "..", ".."));

    private static (SimConfig, CampusScene) LoadDemo() =>
        (SimConfig.Load(Path.Combine(Repo(), "config", "sim-params.json")), SceneLoader.Load(Path.Combine(Repo(), "scenes", "campus-demo.json")));

    private static void Run(SimulationEngine eng, double seconds)
    {
        for (int i = 0; i < seconds * eng.Config.Timing.PhysicsHz; i++) eng.Step();
    }

    [Fact]
    public void Home_IsOnVehicleA_AndFollowsIt()
    {
        var (_, scene) = LoadDemo();
        var h = scene.Home;
        Assert.InRange(new Vec3(h.X - scene.NodeA.X, h.Y - scene.NodeA.Y, 0).Length, 1.0, 1.6);
        Assert.Equal(scene.VehicleRoofM + 0.14, h.Z, 6);
        scene.NodeA = new Vec3(-100, 20, scene.NodeA.Z);
        Assert.InRange(new Vec3(scene.Home.X + 100, scene.Home.Y - 20, 0).Length, 1.0, 1.6);
    }

    [Fact]
    public void DirectLinkWorks_UavStaysOnVehicle()
    {
        var (cfg, scene) = LoadDemo();
        // Vehicles 60 m apart in the open: direct link has LOS and full margin.
        scene.NodeA = new Vec3(-230, -150, scene.NodeA.Z);
        scene.NodeB = new Vec3(-170, -150, scene.NodeB.Z);
        using var eng = new SimulationEngine(cfg, scene) { LoggingEnabled = false };
        var events = new List<SimEvent>();
        eng.EventRaised += events.Add;
        eng.Reset(Scenario.FullFlight, new Vec3(-200, -150, 30));
        eng.Start(realTime: false);
        Run(eng, 15);

        var s = eng.Snapshot;
        Assert.True(s.DirectMarginAvgDb >= cfg.Mission.LaunchMarginDb);
        Assert.Equal(MissionPhase.Standby, s.Phase);
        Assert.Null(s.LaunchTime);
        Assert.True(Vec3.Distance(s.State.Position, scene.Home) < 1e-9, "UAV must stay on vehicle A");
        Assert.Contains(events, e => e.Kind == "standby");
        Assert.DoesNotContain(events, e => e.Kind == "launch");
    }

    [Fact]
    public void DirectLinkLost_LaunchesAfterDelay_AndFliesToTarget()
    {
        var (cfg, scene) = LoadDemo(); // demo scene: direct A↔B blocked by buildings
        using var eng = new SimulationEngine(cfg, scene) { LoggingEnabled = false };
        var events = new List<SimEvent>();
        eng.EventRaised += events.Add;
        var target = new RelayPlanner(eng.Propagation).Plan(scene.NodeA, scene.NodeB).Aerial!.Position;
        eng.Reset(Scenario.FullFlight, target);
        eng.Start(realTime: false);

        Run(eng, cfg.Mission.LaunchDelayS - 0.5);
        Assert.Equal(MissionPhase.LaunchPending, eng.Snapshot.Phase);
        Assert.True(Vec3.Distance(eng.Snapshot.State.Position, scene.Home) < 1e-9, "no launch before the confirmation delay");

        Run(eng, 1.0);
        var s = eng.Snapshot;
        Assert.Equal(MissionPhase.Airborne, s.Phase);
        Assert.NotNull(s.LaunchTime);
        Assert.InRange(s.LaunchTime!.Value - s.LinkLostAt!.Value, cfg.Mission.LaunchDelayS - 1e-6, cfg.Mission.LaunchDelayS + 0.25);
        Assert.Contains(events, e => e.Kind == "link_lost");
        Assert.Contains(events, e => e.Kind == "launch");

        Run(eng, 80);
        s = eng.Snapshot;
        Assert.True(s.Arrived, $"distance {s.DistanceToTarget:F1} m");
        Assert.NotNull(s.LinkRestoreTime);
        Assert.True(s.LinkRestoreTime > cfg.Mission.LaunchDelayS, "restore time counts from the link loss, launch delay included");
    }

    [Fact]
    public void LinkRecoversBeforeLaunch_CancelsLaunch()
    {
        var (cfg, scene) = LoadDemo();
        cfg.Mission.LaunchDelayS = 5;
        using var eng = new SimulationEngine(cfg, scene) { LoggingEnabled = false };
        eng.Reset(Scenario.FullFlight, scene.DefaultTarget);
        eng.Start(realTime: false);
        Run(eng, 2);
        Assert.Equal(MissionPhase.LaunchPending, eng.Snapshot.Phase);

        // Vehicle B drives next to A: direct link works again before the delay runs out.
        eng.SetNodePositions(null, scene.NodeA + new Vec3(40, 0, 0));
        Run(eng, 6);
        Assert.Equal(MissionPhase.Standby, eng.Snapshot.Phase);
        Assert.Null(eng.Snapshot.LaunchTime);
    }

    [Fact]
    public void VehicleAMovesBeforeLaunch_UavMovesWithIt()
    {
        var (cfg, scene) = LoadDemo();
        scene.NodeB = scene.NodeA + new Vec3(50, 0, 0); // link OK → standby
        using var eng = new SimulationEngine(cfg, scene) { LoggingEnabled = false };
        eng.Reset(Scenario.FullFlight, scene.DefaultTarget);
        eng.Start(realTime: false);
        Run(eng, 1);
        var newA = new Vec3(-150, -160, scene.NodeA.Z);
        eng.SetNodePositions(newA, newA + new Vec3(50, 0, 0));
        Run(eng, 1);
        Assert.Equal(MissionPhase.Standby, eng.Snapshot.Phase);
        Assert.True(Vec3.Distance(eng.Snapshot.State.Position, scene.Home) < 1e-9);
        Assert.InRange(new Vec3(eng.Snapshot.State.Position.X - newA.X, eng.Snapshot.State.Position.Y - newA.Y, 0).Length, 1.0, 1.6);
    }

    [Fact]
    public void GatingDisabled_LaunchesImmediately()
    {
        var (cfg, scene) = LoadDemo();
        cfg.Mission.LaunchOnLinkLoss = false;
        scene.NodeB = scene.NodeA + new Vec3(50, 0, 0); // even with a working link
        using var eng = new SimulationEngine(cfg, scene) { LoggingEnabled = false };
        eng.Reset(Scenario.FullFlight, scene.NodeA + new Vec3(0, 0, 25));
        eng.Start(realTime: false);
        Run(eng, 3);
        Assert.Equal(MissionPhase.Airborne, eng.Snapshot.Phase);
        Assert.True(eng.Snapshot.State.Position.Z > scene.Home.Z + 2);
    }
}
