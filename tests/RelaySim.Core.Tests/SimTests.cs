using System.Text;
using RelaySim.Core.Math;
using RelaySim.Core.Rf;
using RelaySim.Core.Sim;
using RelaySim.Core.World;

namespace RelaySim.Core.Tests;

public class SimTests
{
    private static string Repo([System.Runtime.CompilerServices.CallerFilePath] string here = "") =>
        Path.GetFullPath(Path.Combine(Path.GetDirectoryName(here)!, "..", ".."));

    private static (SimConfig Cfg, CampusScene Scene) LoadDemo()
    {
        var cfg = SimConfig.Load(Path.Combine(Repo(), "config", "sim-params.json"));
        var scene = SceneLoader.Load(Path.Combine(Repo(), "scenes", "campus-demo.json"));
        return (cfg, scene);
    }

    [Fact]
    public void DemoScene_And_Config_Load()
    {
        var (cfg, scene) = LoadDemo();
        Assert.Equal(10, scene.Buildings.Count);
        Assert.Equal(17.5, scene.Buildings.Single(b => b.Name == "Mühendislik B").Height, 6); // 5 floors × 3.5 m
        Assert.Equal(4, scene.AccessiblePoints.Count);
        Assert.Equal(9, cfg.Rf.SpreadingFactor);
        Assert.Equal(500, cfg.Timing.PhysicsHz);
        Assert.Equal(0.021, cfg.Quadrotor.Inertia.X, 9);
    }

    [Fact]
    public void DemoScene_DirectLinkIsBlocked_AndPlannerFindsFeasibleRelay()
    {
        var (cfg, scene) = LoadDemo();
        var model = new PropagationModel(scene, cfg.Rf);
        var direct = model.Compute(RadioEndpoint.Vertical(scene.NodeA), RadioEndpoint.Vertical(scene.NodeB));
        Assert.False(direct.LineOfSight);
        Assert.True(direct.PacketSuccess < 0.05, $"direct link P = {direct.PacketSuccess:F2}");

        var plan = new RelayPlanner(model).Plan(scene.NodeA, scene.NodeB);
        Assert.NotNull(plan.Aerial);
        Assert.False(plan.AerialDegraded);
        Assert.True(plan.Aerial!.LinkA.LineOfSight && plan.Aerial.LinkB.LineOfSight);
        Assert.True(plan.Aerial.WorstMarginDb >= cfg.Rf.RequiredMarginDb);
        Assert.NotNull(plan.Accessible);
    }

    [Fact]
    public void Engine_FullFlight_ArrivesRestoresLinkAndWritesUtf8Csv()
    {
        var (cfg, scene) = LoadDemo();
        string logRoot = Path.Combine(Path.GetTempPath(), "relaysim-test-" + Guid.NewGuid().ToString("N"));
        using var eng = new SimulationEngine(cfg, scene) { LogRoot = logRoot };
        var events = new List<SimEvent>();
        eng.EventRaised += events.Add;

        var target = new RelayPlanner(eng.Propagation).Plan(scene.NodeA, scene.NodeB).Aerial!.Position;
        eng.Reset(Scenario.FullFlight, target);
        eng.Start(realTime: false);
        int steps = (int)(90 * cfg.Timing.PhysicsHz);
        for (int i = 0; i < steps; i++)
        {
            eng.Step();
            var pos = eng.Snapshot.State.Position;
            Assert.False(scene.Buildings.Any(b => b.Contains(pos)), $"UAV inside a building at {pos}");
        }
        eng.Pause();
        eng.Pump();

        var snap = eng.Snapshot;
        Assert.True(snap.Arrived, $"distance {snap.DistanceToTarget:F1} m");
        Assert.NotNull(snap.TimeToTarget);
        Assert.NotNull(snap.LinkRestoreTime);
        Assert.True(snap.PredictedRelayPdr > 0.9, $"PDR {snap.PredictedRelayPdr:F2}");
        Assert.True(snap.HoverStable, $"hover RMS {snap.HoverRms:F2} m");
        Assert.True(snap.Channel!.AR.LineOfSight && snap.Channel.RB.LineOfSight, "relay links must stay LOS while hovering at the FR4 point");
        Assert.Contains(events, e => e.Kind == "arrived");

        string dir = eng.CurrentLogDirectory!;
        eng.Reset(Scenario.FullFlight); eng.Pump(); // closes logs
        var bytes = File.ReadAllBytes(Path.Combine(dir, "flight.csv"));
        Assert.True(bytes[0] == 0xEF && bytes[1] == 0xBB && bytes[2] == 0xBF, "UTF-8 BOM expected");
        var lines = File.ReadAllLines(Path.Combine(dir, "flight.csv"), Encoding.UTF8);
        Assert.StartsWith("sim_time_s,wall_utc,e_m", lines[0]);
        Assert.True(lines.Length > 90 * cfg.Timing.LogHz * 0.95);
        Assert.Contains("link_restored", File.ReadAllText(Path.Combine(dir, "events.csv")));
        Directory.Delete(logRoot, true);
    }

    [Fact]
    public void Engine_StartAtTarget_HoversFromFirstStep()
    {
        var (cfg, scene) = LoadDemo();
        using var eng = new SimulationEngine(cfg, scene) { LoggingEnabled = false };
        var target = scene.DefaultTarget!.Value;
        eng.Reset(Scenario.StartAtTarget, target);
        eng.Start(realTime: false);
        for (int i = 0; i < 10 * cfg.Timing.PhysicsHz; i++) eng.Step();
        var s = eng.Snapshot;
        Assert.True(s.Arrived);
        Assert.True(Vec3.Distance(s.State.Position, target) < 1.0);
        Assert.False(double.IsNaN(s.PredictedRelayPdr));
    }

    [Fact]
    public void Engine_RealTimeLoop_RunsAtOneX()
    {
        var (cfg, scene) = LoadDemo();
        using var eng = new SimulationEngine(cfg, scene) { LoggingEnabled = false };
        eng.Reset(Scenario.StartAtTarget, scene.DefaultTarget);
        eng.Start();
        Thread.Sleep(2000);
        double t = eng.SimTime;
        eng.Pause();
        Assert.InRange(t, 1.7, 2.1); // never faster than wall clock
    }
}
