using RelaySim.Core.Math;
using RelaySim.Core.Sim;
using RelaySim.Core.World;

namespace RelaySim.Core.Tests;

/// <summary>
/// After the direct A↔B link works again without the relay (the vehicles drove back into range),
/// the UAV flies back to vehicle A and lands on it; a new outage launches it again.
/// </summary>
public class ReturnTests
{
    private static string Repo([System.Runtime.CompilerServices.CallerFilePath] string here = "") =>
        Path.GetFullPath(Path.Combine(Path.GetDirectoryName(here)!, "..", ".."));

    private static (SimConfig, CampusScene) Load() =>
        (SimConfig.Load(Path.Combine(Repo(), "config", "sim-params.json")), SceneLoader.Load(Path.Combine(Repo(), "scenes", "cankaya-campus.json")));

    private static void Run(SimulationEngine eng, double seconds, Action<SimSnapshot>? each = null)
    {
        for (int i = 0; i < seconds * eng.Config.Timing.PhysicsHz; i++)
        {
            eng.Step();
            each?.Invoke(eng.Snapshot);
        }
    }

    private static void RunUntil(SimulationEngine eng, Func<SimSnapshot, bool> done, double maxS, Action<SimSnapshot>? each = null)
    {
        for (double t = 0; t < maxS && !done(eng.Snapshot); t += 0.5) Run(eng, 0.5, each);
    }

    /// <summary>B next to A (open ground, direct link with LOS) on the hilly campus.</summary>
    private static readonly Vec3 NearA = new(-270, 10, 0);

    /// <summary>Default campus vehicles: direct link lost from the start, UAV launches and relays; then B drives back.</summary>
    private static (SimulationEngine Eng, List<SimEvent> Events, CampusScene Scene, SimConfig Cfg) Relaying(Action<SimConfig>? tweak = null)
    {
        var (cfg, scene) = Load();
        tweak?.Invoke(cfg);
        var eng = new SimulationEngine(cfg, scene) { LoggingEnabled = false };
        var events = new List<SimEvent>();
        eng.EventRaised += events.Add;
        eng.Reset(Scenario.FullFlight);
        eng.Start(realTime: false);
        Run(eng, 30);
        Assert.Equal(MissionPhase.Airborne, eng.Snapshot.Phase);
        return (eng, events, scene, cfg);
    }

    [Fact]
    public void LinkBackWithoutRelay_UavReturnsAndLandsOnVehicleA()
    {
        var (eng, events, scene, cfg) = Relaying();
        using var _ = eng;
        eng.SetNodeDestination('B', NearA, 12);
        bool enteredBuilding = false;
        RunUntil(eng, s => s.Phase == MissionPhase.Standby, 200,
                 s => enteredBuilding |= scene.Buildings.Any(b => b.Contains(s.State.Position)));

        var s = eng.Snapshot;
        Assert.Equal(MissionPhase.Standby, s.Phase);
        Assert.True(Vec3.Distance(s.State.Position, scene.Home) < 1e-9, "UAV must be back on vehicle A");
        Assert.False(enteredBuilding);
        var ret = Assert.Single(events, e => e.Kind == "return");
        var landed = Assert.Single(events, e => e.Kind == "landed");
        Assert.True(landed.SimTime > ret.SimTime);
        Assert.DoesNotContain(events, e => e.Kind == "retarget" && e.SimTime > ret.SimTime); // no more relay hunting
        Assert.True(s.DirectMarginAvgDb >= cfg.Mission.ReturnMarginDb);
        Assert.NotNull(s.LandedTime);
    }

    [Fact]
    public void ReturnWaitsForTheLinkToStayUp()
    {
        var (eng, events, _, cfg) = Relaying();
        using var _ = eng;
        eng.SetNodeDestination('B', NearA, 12);
        RunUntil(eng, s => s.Phase == MissionPhase.Returning, 150);
        var ret = Assert.Single(events, e => e.Kind == "return");
        var snap = eng.Snapshot;
        Assert.NotNull(snap.LinkOkSince);
        Assert.True(ret.SimTime - snap.LinkOkSince!.Value >= cfg.Mission.ReturnDelayS - 0.25,
                    $"return {ret.SimTime:F1} s, link OK since {snap.LinkOkSince:F1} s");
    }

    [Fact]
    public void AfterLanding_NewOutageLaunchesAgain()
    {
        var (eng, events, scene, _) = Relaying();
        using var _ = eng;
        var farB = scene.NodeB;
        eng.SetNodeDestination('B', NearA, 12);
        RunUntil(eng, s => s.Phase == MissionPhase.Standby, 200);
        Assert.Equal(MissionPhase.Standby, eng.Snapshot.Phase);

        eng.SetNodeDestination('B', farB, 12); // drives away again: the link drops behind the hill and buildings
        RunUntil(eng, s => s.Phase == MissionPhase.Airborne, 150);
        var s = eng.Snapshot;
        Assert.Equal(MissionPhase.Airborne, s.Phase);
        Assert.Equal(2, events.Count(e => e.Kind == "launch"));
        Assert.True(s.LaunchTime > s.LandedTime);
        Assert.Null(s.LinkRestoreTime); // measured again for the new outage
        Run(eng, 40);
        Assert.NotNull(eng.Snapshot.LinkRestoreTime);
    }

    [Fact]
    public void LinkLostAgainDuringReturn_BackToRelaying()
    {
        var (eng, events, scene, _) = Relaying();
        using var _ = eng;
        var farB = scene.NodeB;
        eng.SetNodeDestination('B', NearA, 12);
        RunUntil(eng, s => s.Phase == MissionPhase.Returning, 150);
        Assert.Equal(MissionPhase.Returning, eng.Snapshot.Phase);

        eng.SetNodeDestination('B', farB, 15);
        RunUntil(eng, s => s.Phase != MissionPhase.Returning, 120);
        Assert.Equal(MissionPhase.Airborne, eng.Snapshot.Phase);
        Assert.Contains(events, e => e.Kind == "return_aborted");
        Assert.DoesNotContain(events, e => e.Kind == "landed");
    }

    [Fact]
    public void MovingVehicleA_UavFollowsAndLandsOnlyWhenItStops()
    {
        var (eng, events, scene, _) = Relaying();
        using var _ = eng;
        eng.SetNodeDestination('B', NearA, 12);
        RunUntil(eng, s => s.Phase == MissionPhase.Returning, 150);
        eng.SetNodeDestination('A', scene.NodeA + new Vec3(0, -60, 0), 4);
        bool landedWhileMoving = false;
        RunUntil(eng, s => s.Phase == MissionPhase.Standby, 200,
                 s => landedWhileMoving |= s.Phase == MissionPhase.Standby && s.NodeA!.Moving);
        Assert.Equal(MissionPhase.Standby, eng.Snapshot.Phase);
        Assert.False(landedWhileMoving);
        var arrivedA = Assert.Single(events, e => e.Kind == "node_arrived" && e.Message.Contains("Node A"));
        Assert.True(events.Single(e => e.Kind == "landed").SimTime >= arrivedA.SimTime);
        Assert.True(Vec3.Distance(eng.Snapshot.State.Position, scene.Home) < 1e-9);
    }

    [Fact]
    public void ReturnDisabled_UavStaysAtRelayPoint()
    {
        var (eng, events, _, _) = Relaying(c => c.Mission.ReturnOnLinkRestore = false);
        using var _ = eng;
        eng.SetNodeDestination('B', NearA, 12);
        Run(eng, 90);
        Assert.Equal(MissionPhase.Airborne, eng.Snapshot.Phase);
        Assert.DoesNotContain(events, e => e.Kind == "return");
    }

    [Fact]
    public void WeakButWorkingLink_LaunchesEarlyAndDoesNotPingPong()
    {
        // Vehicle A behind one building, 387 m from B: the direct link still works (mean margin a few dB
        // above 0) but is weaker than the 10 dB launch margin. Shadowing (σ = 4 dB) moves the
        // instantaneous margin above and below every threshold; the old rule (packet success, 2 s / 5 s)
        // launched the UAV and called it back after a few seconds, again and again.
        var (cfg, scene) = Load();
        var eng = new SimulationEngine(cfg, scene) { LoggingEnabled = false };
        var events = new List<SimEvent>();
        eng.EventRaised += events.Add;
        double h = scene.NodeA.Z - scene.Terrain.HeightAt(scene.NodeA.X, scene.NodeA.Y);
        Vec3 On(double x, double y) => new(x, y, scene.Terrain.HeightAt(x, y) + h);
        eng.Reset(Scenario.FullFlight);
        eng.SetNodePositions(On(-220, 47), On(-206, 432));
        eng.Start(realTime: false);

        double minAvg = double.MaxValue, maxAvg = double.MinValue; int working = 0, tables = 0; long lastSeq = -1;
        Run(eng, 180, s =>
        {
            if (s.Channel is not { } ct || ct.Seq == lastSeq) return;
            lastSeq = ct.Seq; tables++;
            if (ct.AB.PacketSuccess >= 0.9) working++;
            if (s.SimTime > cfg.Mission.MarginAverageS) { minAvg = System.Math.Min(minAvg, s.DirectMarginAvgDb); maxAvg = System.Math.Max(maxAvg, s.DirectMarginAvgDb); }
        });

        Assert.True(working > 0.5 * tables, $"the direct link is weak, not dead: packets get through in {100.0 * working / tables:F0} % of the tables");
        Assert.True(maxAvg < cfg.Mission.ReturnMarginDb, $"averaged margin stays below the return threshold: {minAvg:F1} … {maxAvg:F1} dB");
        var launch = Assert.Single(events, e => e.Kind == "launch");
        Assert.True(launch.SimTime < 15, $"launch at {launch.SimTime:F1} s, before the link is lost");
        Assert.DoesNotContain(events, e => e.Kind == "return");
        Assert.Equal(MissionPhase.Airborne, eng.Snapshot.Phase);
        Assert.True(eng.Snapshot.Arrived, "UAV reaches the relay point and stays there");
    }
}
