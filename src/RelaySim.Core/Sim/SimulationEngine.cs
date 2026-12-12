using System.Collections.Concurrent;
using System.Diagnostics;
using RelaySim.Core.Control;
using RelaySim.Core.Logging;
using RelaySim.Core.Math;
using RelaySim.Core.Physics;
using RelaySim.Core.Rf;
using RelaySim.Core.World;

namespace RelaySim.Core.Sim;

public enum Scenario
{
    /// <summary>UAV takes off from home and flies to the target; link-restore time is measured.</summary>
    FullFlight,
    /// <summary>UAV starts hovering at the target; only PDR is measured.</summary>
    StartAtTarget,
}

/// <summary>Where the UAV is in the full-flight mission.</summary>
public enum MissionPhase
{
    /// <summary>On vehicle A; the direct A↔B link works, so no launch.</summary>
    Standby,
    /// <summary>On vehicle A; the direct link is lost, launch after the confirmation delay.</summary>
    LaunchPending,
    /// <summary>Flying (or hovering at the target in the start-at-target scenario).</summary>
    Airborne,
    /// <summary>The direct A↔B link works again without the relay: flying back to vehicle A and landing on it.</summary>
    Returning,
}

public sealed record SimEvent(double SimTime, DateTime WallUtc, string Kind, string Message);

/// <summary>Immutable copy of the simulation state, safe to read from the UI thread.</summary>
public sealed record SimSnapshot(
    double SimTime,
    bool Running,
    Scenario Scenario,
    RigidBodyState State,
    Vec3 Target,
    bool HasTarget,
    Vec3 Wind,
    double DistanceToTarget,
    bool Arrived,
    bool HoverStable,
    double HoverRms,
    double? TimeToTarget,
    double? LinkRestoreTime,
    double PredictedRelayPdr,
    ChannelTable? Channel,
    double RealTimeFactor,
    MissionPhase Phase = MissionPhase.Airborne,
    double? LinkLostAt = null,
    double? LaunchTime = null,
    double LaunchDelay = 0,
    NodeSnapshot? NodeA = null,
    NodeSnapshot? NodeB = null,
    RelayPlan? LastPlan = null,
    double? LastPlanTime = null,
    double? LinkOkSince = null,
    double ReturnDelay = 0,
    double? ReturnStartTime = null,
    double? LandedTime = null,
    double DirectMarginAvgDb = double.NaN)
{
    public (double Roll, double Pitch, double Yaw) EulerDeg
    {
        get
        {
            var (r, p, y) = State.Attitude.ToEuler();
            const double k = 180 / System.Math.PI;
            return (r * k, p * k, y * k);
        }
    }
}

/// <summary>
/// Real-time (1×) 6-DOF simulation loop: physics + control at a fixed step on a background
/// thread, locked to the wall clock (never accelerated, so firmware timeouts and the duty-cycle
/// counter stay consistent with simulated time). Produces channel tables at ~5 Hz and state
/// snapshots for the UI and the UDP bridge, and writes UTF-8 CSV logs per run.
/// </summary>
public sealed class SimulationEngine : IDisposable
{
    public SimConfig Config { get; }
    public CampusScene Scene { get; }
    public PropagationModel Propagation { get; }
    public QuadrotorDynamics Dynamics { get; }
    public FlightController Controller { get; }
    public ArrivalMonitor Monitor { get; } = new();
    public WindModel Wind { get; }
    public ChannelTableGenerator Channels { get; }

    /// <summary>Raised on the simulation thread.</summary>
    public event Action<ChannelTable>? ChannelTableProduced;
    /// <summary>Raised on the simulation thread at <see cref="TimingSettings.StateHz"/>.</summary>
    public event Action<SimSnapshot>? StateProduced;
    public event Action<SimEvent>? EventRaised;

    private readonly ConcurrentQueue<Action> _commands = new();
    private RigidBodyState _state;
    private double _t;
    private bool _hasTarget;
    private Vec3 _finalTarget;
    private readonly Queue<Vec3> _route = new();

    /// <summary>Minimum transit height above the tallest building, m (simple obstacle-free routing).</summary>
    public double TransitClearanceM { get; set; } = 12;
    /// <summary>Intermediate waypoints are considered passed within this radius, m.</summary>
    public double WaypointRadiusM { get; set; } = 4;
    private Scenario _scenario = Scenario.FullFlight;
    private ChannelTable? _lastChannel;
    private double? _linkRestoreTime;
    private MissionPhase _phase = MissionPhase.Airborne;
    private double? _linkLostAt, _launchTime;
    private bool _standbyAnnounced, _noTargetAnnounced;
    // Return to vehicle A once the direct link works again (no relay needed).
    private double? _linkOkSince, _returnLostAt, _returnStartTime, _landedTime;
    private readonly Queue<(double T, double MarginDb)> _marginHistory = new();
    private double _marginSum, _marginAvg = double.NaN;
    private Vec3? _relayTarget;
    private double _lastReturnPlan;
    private bool _landing;
    /// <summary>The UAV hovers this far above vehicle A's roof while following it, before the final descent, m.</summary>
    public double ReturnHoverHeightM { get; set; } = 5;

    // Node vehicles and the built-in FR4 (GCS stand-in).
    private readonly NodeVehicle _vehA, _vehB;
    private GroundRoutePlanner? _groundRoutes;
    private Task<RelayPlan>? _planTask;
    private Vec3 _planForA, _planForB;
    private double _planStartedAt = double.NegativeInfinity;
    private RelayPlan? _lastPlan;
    private double? _lastPlanTime;
    private bool _syncPlanning;
    private double _pdrSum; private int _pdrCount;
    private double _nextChannel, _nextState, _nextLog;
    private volatile SimSnapshot _snapshot;
    private volatile bool _running;
    private double _rtf = 1.0;

    private Thread? _thread;
    private volatile bool _stop;

    private CsvLogger? _flightLog, _channelLog, _eventLog;
    public string? CurrentLogDirectory { get; private set; }
    public bool LoggingEnabled { get; set; } = true;
    public string LogRoot { get; set; }

    public double Dt => 1.0 / Config.Timing.PhysicsHz;

    public SimulationEngine(SimConfig config, CampusScene scene, string? configDirectory = null)
    {
        Config = config;
        Scene = scene;
        Dynamics = new QuadrotorDynamics(config.Quadrotor);
        Controller = new FlightController(Dynamics, config.Controller);
        Wind = new WindModel(config.Wind.Seed);
        ApplyWind(config.Wind);

        PacketSuccessCurve? curve = null;
        if (!string.IsNullOrWhiteSpace(config.PacketSuccessCurveCsv))
        {
            string p = Path.Combine(configDirectory ?? ".", config.PacketSuccessCurveCsv);
            if (File.Exists(p)) curve = PacketSuccessCurve.FromCsv(p);
        }
        Propagation = new PropagationModel(scene, config.Rf, curve);
        Channels = new ChannelTableGenerator(Propagation, config.ShadowingSeed);
        LogRoot = Path.GetFullPath(Path.Combine(configDirectory ?? ".", "..", config.LogDirectory));

        _vehA = new NodeVehicle("A", scene.NodeA) { SpeedMps = config.Mission.VehicleSpeedMps };
        _vehB = new NodeVehicle("B", scene.NodeB) { SpeedMps = config.Mission.VehicleSpeedMps };
        FaceEachOther();
        SyncNodes();
        if (config.Mission.LaunchOnLinkLoss) _phase = MissionPhase.Standby; // UAV sits on vehicle A until the first run

        _state = RigidBodyState.AtRest(scene.Home);
        Controller.Target = scene.Home;
        _finalTarget = scene.Home;
        _snapshot = BuildSnapshot();
    }

    /// <summary>Route planner for the node vehicles (built on first use; static buildings only, thread-safe to query).</summary>
    public GroundRoutePlanner GroundRoutes => _groundRoutes ??= new GroundRoutePlanner(Scene);

    private NodeVehicle Vehicle(char node) => char.ToUpperInvariant(node) == 'B' ? _vehB : _vehA;

    private void FaceEachOther()
    {
        var d = new Vec3(_vehB.Position.X - _vehA.Position.X, _vehB.Position.Y - _vehA.Position.Y, 0);
        var u = d.Length > 1e-6 ? d / d.Length : Vec3.UnitX;
        if (!_vehA.Moving) _vehA.Heading = u;
        if (!_vehB.Moving) _vehB.Heading = u * -1;
    }

    /// <summary>Copies the vehicle poses into the scene (read by the RF model and the launch point).</summary>
    private void SyncNodes()
    {
        Scene.NodeA = _vehA.Position; Scene.HeadingA = _vehA.Heading;
        Scene.NodeB = _vehB.Position; Scene.HeadingB = _vehB.Heading;
    }

    /// <summary>(Re)plans a vehicle's ground route to its destination. False if unreachable.</summary>
    private bool RouteVehicle(NodeVehicle v)
    {
        v.Route = []; v.Next = 0;
        if (v.Destination is not { } d) return true;
        var r = GroundRoutes.Plan(v.Position, d);
        if (r is null) return false;
        v.Route = r.ToArray();
        return true;
    }

    public SimSnapshot Snapshot => _snapshot;
    public bool IsRunning => _running;
    public double SimTime => _t;

    // ------------------------------------------------------------------ commands (thread-safe)

    public void SetTarget(Vec3 target) => _commands.Enqueue(() =>
    {
        PlanRoute(target);
        Monitor.SetTarget(_t);
        Raise("target", $"Target set to {target} (ENU m)");
    });

    public void SetWind(WindSettings w) => _commands.Enqueue(() => ApplyWind(w));

    /// <summary>
    /// Places the vehicles (operator's initial positions; also restored on reset). A vehicle that
    /// has a destination re-plans its route from the new position.
    /// </summary>
    public void SetNodePositions(Vec3? a, Vec3? b) => _commands.Enqueue(() =>
    {
        foreach (var (v, p) in new[] { (_vehA, a), (_vehB, b) })
        {
            if (p is not { } np) continue;
            v.Start = v.Position = np;
            if (!RouteVehicle(v)) { Raise("node_route_failed", $"Node {v.Name}: no ground route to {v.Destination}; stopped"); v.Destination = null; }
        }
        FaceEachOther();
        SyncNodes();
        _marginHistory.Clear(); _marginSum = 0; // a node was placed elsewhere: old margin samples no longer apply
        if (!Flying) _state = RigidBodyState.AtRest(Scene.Home); // UAV rides on vehicle A
        Raise("nodes", $"Node positions updated A={Scene.NodeA} B={Scene.NodeB}");
    });

    /// <summary>
    /// Sends node vehicle <paramref name="node"/> ('A' or 'B') to <paramref name="destination"/>
    /// (null = stop and forget the destination). It drives while the simulation runs, around
    /// buildings, at <paramref name="speedMps"/> (unchanged if null).
    /// </summary>
    public void SetNodeDestination(char node, Vec3? destination, double? speedMps = null) => _commands.Enqueue(() =>
    {
        var v = Vehicle(node);
        if (speedMps is { } sp && sp > 0) v.SpeedMps = sp;
        v.Destination = destination is { } d ? new Vec3(d.X, d.Y, 0) : null;
        if (!RouteVehicle(v))
        {
            Raise("node_route_failed", $"Node {v.Name}: destination ({destination!.Value.X:F0}, {destination.Value.Y:F0}) is not reachable by ground");
            v.Destination = null;
            return;
        }
        if (v.Destination is { } dd)
            Raise("node_route", $"Node {v.Name} → ({dd.X:F0}, {dd.Y:F0}), {GroundRoutePlanner.Length(v.Position, v.Route):F0} m at {v.SpeedMps:F1} m/s ({v.Route.Length} legs)");
        else
        {
            FaceEachOther(); SyncNodes();
            Raise("node_route", $"Node {v.Name} stopped");
        }
    });

    public void SetNodeSpeed(char node, double speedMps) => _commands.Enqueue(() =>
    {
        if (speedMps > 0) Vehicle(node).SpeedMps = speedMps;
    });

    /// <summary>Turns the built-in FR4 planning on/off (see <see cref="MissionSettings.AutoRelayPlanning"/>).</summary>
    public void SetAutoRelayPlanning(bool on) => _commands.Enqueue(() => Config.Mission.AutoRelayPlanning = on);

    public MissionPhase Phase => _phase;
    private bool Flying => _phase is MissionPhase.Airborne or MissionPhase.Returning;

    /// <summary>Resets the run for a scenario. For StartAtTarget a target must be given (or the scene default is used).</summary>
    public void Reset(Scenario scenario, Vec3? target = null) => _commands.Enqueue(() => DoReset(scenario, target));

    /// <param name="realTime">false = no background thread; the caller drives <see cref="Step"/> (tests, batch runs).</param>
    /// <summary>Starts the background thread in the paused state so UDP commands are processed before "start".</summary>
    public void StartThread() => EnsureThread();

    public void Start(bool realTime = true)
    {
        _commands.Enqueue(() =>
        {
            if (_running) return;
            _running = true;
            _syncPlanning = !realTime; // step-driven runs (tests) plan synchronously for determinism
            OpenLogs();
            Raise("start", $"Scenario {_scenario} started");
        });
        if (realTime) EnsureThread();
    }

    public void Pause() => _commands.Enqueue(() =>
    {
        if (!_running) return;
        _running = false;
        Raise("pause", "Simulation paused");
        FlushLogs();
    });

    private void ApplyWind(WindSettings w)
    {
        Wind.MeanSpeed = w.MeanSpeed;
        Wind.DirectionFromDeg = w.DirectionFromDeg;
        Wind.GustSigma = w.GustSigma;
        Wind.GustTimeConstant = w.GustTimeConstant;
    }

    private void DoReset(Scenario scenario, Vec3? target)
    {
        CloseLogs();
        _running = false;
        _scenario = scenario;
        _t = 0;
        _nextChannel = _nextState = _nextLog = 0;
        _linkRestoreTime = null;
        _linkLostAt = _launchTime = null;
        _linkOkSince = _returnLostAt = _returnStartTime = _landedTime = null;
        _relayTarget = null; _landing = false;
        _standbyAnnounced = _noTargetAnnounced = false;
        _marginHistory.Clear(); _marginSum = 0; _marginAvg = double.NaN;
        _planTask = null; // a background plan still running is ignored
        _planStartedAt = double.NegativeInfinity;
        _lastPlan = null; _lastPlanTime = null;
        foreach (var v in new[] { _vehA, _vehB })
        {
            v.Position = v.Start;
            if (!RouteVehicle(v)) v.Destination = null;
        }
        FaceEachOther();
        SyncNodes();
        bool gated = scenario == Scenario.FullFlight && Config.Mission.LaunchOnLinkLoss;
        _phase = gated ? MissionPhase.Standby : MissionPhase.Airborne;
        if (!gated) _launchTime = 0;
        _pdrSum = 0; _pdrCount = 0;
        _lastChannel = null;
        Controller.Reset();
        Wind.Reset();
        Channels.Reset();

        var tgt = target ?? (_hasTarget ? _finalTarget : Scene.DefaultTarget);
        if (scenario == Scenario.StartAtTarget && tgt is { } at)
        {
            var hover = Motor4.All(Dynamics.Params.HoverMotorSpeed);
            _state = RigidBodyState.AtRest(at) with { MotorSpeeds = hover };
        }
        else
        {
            _state = RigidBodyState.AtRest(Scene.Home);
        }

        if (tgt is { } tt)
        {
            PlanRoute(tt);
            Monitor.SetTarget(0);
        }
        else
        {
            Controller.Target = Scene.Home;
            _finalTarget = Scene.Home;
            _route.Clear();
            _hasTarget = false;
        }
        _snapshot = BuildSnapshot();
        Raise("reset", $"Reset to {scenario}" + (tgt is { } x ? $", target {x}" : ", no target"));
    }

    // ------------------------------------------------------------------ stepping

    /// <summary>Advances the simulation by one fixed step (deterministic; used by tests and the real-time loop).</summary>
    public void Step()
    {
        bool any = false;
        while (_commands.TryDequeue(out var cmd)) { cmd(); any = true; }
        if (!_running)
        {
            if (any) _snapshot = BuildSnapshot();
            return;
        }

        double dt = Dt;
        var wind = Wind.Step(dt);
        if (_vehA.Moving || _vehB.Moving)
        {
            foreach (var v in new[] { _vehA, _vehB })
                if (v.Advance(dt, Scene.Terrain)) Raise("node_arrived", $"Node {v.Name} reached ({v.Position.X:F0}, {v.Position.Y:F0})");
            SyncNodes();
        }
        if (Flying)
        {
            var cmdMotors = _hasTarget || _state.Position.Z > Scene.Terrain.HeightAt(_state.Position.X, _state.Position.Y) + 0.05
                ? Controller.Update(_state, dt)
                : Motor4.Zero; // idle on the ground until a target arrives
            double ground = Scene.Terrain.HeightAt(_state.Position.X, _state.Position.Y);
            _state = Rk4Integrator.Step(Dynamics, _state, cmdMotors, wind, dt, ground);
        }
        else
        {
            _state = RigidBodyState.AtRest(Scene.Home); // secured on vehicle A (follows the vehicle)
        }
        _t += dt;

        bool wasArrived = Monitor.Arrived, wasStable = Monitor.HoverStable;
        GuideReturn();
        AdvanceRoute();
        // Arrival/hover metrics belong to the relay point; the trip home does not count.
        if (_hasTarget && _phase != MissionPhase.Returning) Monitor.Update(_t, _state, _finalTarget);
        if (!wasArrived && Monitor.Arrived) Raise("arrived", $"Arrived at target, time to target {Monitor.TimeToTarget:F1} s");
        if (!wasStable && Monitor.HoverStable) Raise("hover", $"Hover stable (RMS {Monitor.HoverRms:F2} m)");

        if (_t + 1e-9 >= _nextChannel)
        {
            _nextChannel += 1.0 / Config.Timing.ChannelTableHz;
            var axis = _state.Attitude.Rotate(Vec3.UnitZ);
            _lastChannel = Channels.Next(_t, 1.0 / Config.Timing.ChannelTableHz, _state.Position, axis);
            UpdateMission(_lastChannel);
            UpdateRelayMetrics(_lastChannel);
            LogChannel(_lastChannel);
            ChannelTableProduced?.Invoke(_lastChannel);
        }

        if (_t + 1e-9 >= _nextLog)
        {
            _nextLog += 1.0 / Config.Timing.LogHz;
            LogFlight(wind);
        }

        if (_t + 1e-9 >= _nextState)
        {
            _nextState += 1.0 / Config.Timing.StateHz;
            _snapshot = BuildSnapshot(wind);
            StateProduced?.Invoke(_snapshot);
        }
    }

    /// <summary>
    /// Builds climb → transit → descend waypoints so the straight-line flight does not cut
    /// through buildings or hills (the physics has no collision model). The transit height is
    /// the highest roof near the path or the highest ground along it, whichever is higher, plus
    /// <see cref="TransitClearanceM"/>.
    /// </summary>
    private void PlanRoute(Vec3 target)
    {
        _finalTarget = target;
        _hasTarget = true;
        _route.Clear();
        var cur = _state.Position;
        var near = Scene.Buildings.Where(b => DistanceToSegment2D(b.Center, cur, target) < 0.5 * System.Math.Sqrt(b.Size.X * b.Size.X + b.Size.Y * b.Size.Y) + 25).ToList();
        double obstacles = System.Math.Max(near.Count > 0 ? near.Max(b => b.TopZ) : double.NegativeInfinity, Scene.MaxTerrainAlong(cur, target));
        double transitZ = System.Math.Max(System.Math.Max(obstacles + TransitClearanceM, target.Z), cur.Z);
        bool needsTransit = Scene.Buildings.Any(b => b.IntersectSegment(cur, target, out double t0, out double t1) && t1 > t0)
                            || Scene.TerrainBlocks(cur - new Vec3(0, 0, 4), target - new Vec3(0, 0, 4)); // keeps ≥ 4 m off the ground
        if (needsTransit && Vec3.Distance(new Vec3(cur.X, cur.Y, 0), new Vec3(target.X, target.Y, 0)) > WaypointRadiusM)
        {
            if (transitZ - cur.Z > 1) _route.Enqueue(cur with { Z = transitZ });
            _route.Enqueue(target with { Z = transitZ });
        }
        _route.Enqueue(target);
        Controller.Target = _route.Dequeue();
    }

    private static double DistanceToSegment2D(Vec3 p, Vec3 a, Vec3 b)
    {
        double dx = b.X - a.X, dy = b.Y - a.Y, l2 = dx * dx + dy * dy;
        double t = l2 < 1e-9 ? 0 : System.Math.Clamp(((p.X - a.X) * dx + (p.Y - a.Y) * dy) / l2, 0, 1);
        double ex = a.X + dx * t - p.X, ey = a.Y + dy * t - p.Y;
        return System.Math.Sqrt(ex * ex + ey * ey);
    }

    private void AdvanceRoute()
    {
        if (_route.Count > 0 && Vec3.Distance(_state.Position, Controller.Target) < WaypointRadiusM)
            Controller.Target = _route.Dequeue();
    }

    /// <summary>Current controller set-point (intermediate waypoint or the final target).</summary>
    public Vec3 CurrentWaypoint => Controller.Target;

    /// <summary>
    /// Launch rule (full flight), evaluated on every channel table (~5 Hz) with the direct A↔B
    /// margin averaged over <see cref="MissionSettings.MarginAverageS"/>:
    /// stay on vehicle A while the average is at least <see cref="MissionSettings.LaunchMarginDb"/>;
    /// launch, before the link is actually lost, once it has been below that for
    /// <see cref="MissionSettings.LaunchDelayS"/> and a relay target is set; return once it has been
    /// at or above <see cref="MissionSettings.ReturnMarginDb"/> for <see cref="MissionSettings.ReturnDelayS"/>.
    /// </summary>
    private void UpdateMission(ChannelTable ct)
    {
        if (_scenario != Scenario.FullFlight) return;
        var m = Config.Mission;
        CollectPlan();
        double p = AverageMargin(ct.AB.MarginDb, m.MarginAverageS);
        bool ok = p >= m.LaunchMarginDb;      // direct link strong enough: no relay wanted
        bool strong = p >= m.ReturnMarginDb;  // clearly strong: an airborne relay may go home

        if (_phase == MissionPhase.Airborne)
        {
            if (!ok && _linkLostAt is null) _linkLostAt = _t; // launch not gated: restore time counts from the first loss
            // The vehicles may have driven back into range: once the averaged direct margin has
            // stayed above the (higher) return threshold for ReturnDelayS, the relay is no longer
            // needed and the UAV goes home to vehicle A.
            _linkOkSince = strong ? _linkOkSince ?? _t : null;
            if (m.LaunchOnLinkLoss && m.ReturnOnLinkRestore && _linkOkSince is { } since && _t - since >= m.ReturnDelayS - 1e-9)
            {
                StartReturn(p, _t - since);
                return;
            }
            // Vehicles keep driving: re-plan the relay point when they have moved enough.
            if (m.AutoRelayPlanning && !strong && _linkLostAt is not null && _planTask is null && _t - _planStartedAt >= m.ReplanIntervalS &&
                (HorizontalDistance(Scene.NodeA, _planForA) >= m.ReplanMoveM || HorizontalDistance(Scene.NodeB, _planForB) >= m.ReplanMoveM))
                StartPlan();
            return;
        }
        if (_phase == MissionPhase.Returning)
        {
            // Weak again on the way home: go back to relaying after the usual confirmation delay.
            _linkOkSince = ok ? _linkOkSince ?? _t : null;
            if (ok) { _returnLostAt = null; return; }
            _returnLostAt ??= _t;
            if (_t - _returnLostAt.Value >= m.LaunchDelayS - 1e-9) AbortReturn(p);
            return;
        }
        if (ok)
        {
            if (_phase != MissionPhase.Standby || !_standbyAnnounced)
                Raise("standby", $"Direct A↔B link OK (average margin {p:F1} dB ≥ {m.LaunchMarginDb:F0} dB): UAV stays on vehicle A");
            _phase = MissionPhase.Standby;
            _standbyAnnounced = true;
            _linkLostAt = null;
            return;
        }
        if (_phase == MissionPhase.Standby)
        {
            _phase = MissionPhase.LaunchPending;
            _linkLostAt = _t;
            _linkRestoreTime = null; // a new outage: restore time is measured again
            Raise("link_lost", $"Direct A↔B link weak (average margin {p:F1} dB < {m.LaunchMarginDb:F0} dB); launch in {m.LaunchDelayS:F1} s unless it recovers");
            if (m.AutoRelayPlanning) StartPlan(); // FR4 for where the vehicles are now, during the confirmation delay
        }
        if (_t - _linkLostAt!.Value >= m.LaunchDelayS - 1e-9)
        {
            // With built-in FR4, wait for the plan made after the loss (normally ready long before).
            bool planReady = !m.AutoRelayPlanning || (_planTask is null && _planStartedAt >= _linkLostAt.Value);
            if (m.AutoRelayPlanning && _planTask is null && _planStartedAt < _linkLostAt.Value) StartPlan();
            if (!planReady) return;
            if (_hasTarget) Launch(p);
            else if (!_noTargetAnnounced)
            {
                Raise("no_target", "Direct A↔B link weak but no relay target is set; waiting for a target");
                _noTargetAnnounced = true;
            }
        }
    }

    /// <summary>Moving average (in dB) of the direct-link margin over the last <paramref name="windowS"/> seconds.</summary>
    private double AverageMargin(double marginDb, double windowS)
    {
        _marginHistory.Enqueue((_t, marginDb));
        _marginSum += marginDb;
        while (_marginHistory.Count > 1 && _t - _marginHistory.Peek().T > windowS)
            _marginSum -= _marginHistory.Dequeue().MarginDb;
        return _marginAvg = _marginSum / _marginHistory.Count;
    }

    private static double HorizontalDistance(Vec3 a, Vec3 b) => System.Math.Sqrt((a.X - b.X) * (a.X - b.X) + (a.Y - b.Y) * (a.Y - b.Y));

    /// <summary>Starts FR4 for the current vehicle positions (background thread in real-time runs).</summary>
    private void StartPlan()
    {
        if (_planTask is not null) return;
        var a = Scene.NodeA; var b = Scene.NodeB;
        _planForA = a; _planForB = b;
        _planStartedAt = _t;
        var planner = new RelayPlanner(Propagation);
        _planTask = _syncPlanning ? Task.FromResult(planner.Plan(a, b)) : Task.Run(() => planner.Plan(a, b));
    }

    /// <summary>Applies a finished FR4 plan: new mission target, or a re-target while airborne.</summary>
    private void CollectPlan()
    {
        if (_planTask is not { IsCompleted: true } task) return;
        _planTask = null;
        if (task.IsFaulted) { Raise("relay_plan_failed", task.Exception?.GetBaseException().Message ?? "FR4 failed"); return; }
        var plan = task.Result;
        _lastPlan = plan; _lastPlanTime = _t;
        if (plan.Aerial is not { } c) return;
        var tgt = c.Position;
        string info = $"({tgt.X:F0}, {tgt.Y:F0}, {tgt.Z:F0}) m, margin A {c.LinkA.MarginDb:F1} / B {c.LinkB.MarginDb:F1} dB{(plan.AerialDegraded ? ", DEGRADED" : "")}";
        if (_phase == MissionPhase.Airborne)
        {
            if (_hasTarget && Vec3.Distance(tgt, _finalTarget) < 2.0) return; // same point
            // Hysteresis: stay put while the current point still meets FR4 for the new vehicle positions.
            if (_hasTarget && new RelayPlanner(Propagation).Evaluate(_finalTarget, _planForA, _planForB).Feasible) return;
            PlanRoute(tgt);
            Monitor.SetTarget(_t);
            Raise("retarget", $"Vehicles moved: FR4 relay point → {info}");
        }
        else if (_phase == MissionPhase.Returning)
        {
            _relayTarget = tgt; // used if the link is lost again before landing
        }
        else
        {
            _finalTarget = tgt; _hasTarget = true;
            Raise("relay_plan", $"FR4 relay point for the current vehicle positions: {info}");
        }
    }

    private void Launch(double pAB)
    {
        _phase = MissionPhase.Airborne;
        _launchTime = _t;
        // Motors are spun up to hover speed on the vehicle before release.
        _state = RigidBodyState.AtRest(Scene.Home) with { MotorSpeeds = Motor4.All(Dynamics.Params.HoverMotorSpeed) };
        Controller.Reset();
        PlanRoute(_finalTarget);
        Monitor.SetTarget(_t);
        Raise("launch", $"Launch from vehicle A: direct link weak for {_t - _linkLostAt!.Value:F1} s (average margin {pAB:F1} dB)");
    }

    private Vec3 ReturnHover => Scene.Home + new Vec3(0, 0, ReturnHoverHeightM);

    private void StartReturn(double pAB, double okFor)
    {
        _relayTarget = _finalTarget;
        _phase = MissionPhase.Returning;
        _returnStartTime = _t;
        _returnLostAt = null;
        _landing = false;
        _lastReturnPlan = _t;
        PlanRoute(ReturnHover);
        Raise("return", $"Direct A↔B link strong again without the relay for {okFor:F1} s (average margin {pAB:F1} dB): UAV returns to vehicle A");
    }

    private void AbortReturn(double pAB)
    {
        _phase = MissionPhase.Airborne;
        _linkLostAt = _returnLostAt;
        _linkRestoreTime = null;
        _linkOkSince = null;
        _returnLostAt = null;
        _landing = false;
        PlanRoute(_relayTarget ?? _finalTarget);
        Monitor.SetTarget(_t);
        Raise("return_aborted", $"Direct A↔B link weak again during the return (average margin {pAB:F1} dB): back to the relay point");
        if (Config.Mission.AutoRelayPlanning) StartPlan();
    }

    /// <summary>
    /// Return guidance, every physics step: transit (over roofs and hills) to a point
    /// <see cref="ReturnHoverHeightM"/> above vehicle A, follow the vehicle while it drives, and
    /// descend onto its roof once it has stopped. Touch-down puts the UAV back on the vehicle (Standby).
    /// </summary>
    private void GuideReturn()
    {
        if (_phase != MissionPhase.Returning) return;
        var home = Scene.Home;
        var hover = ReturnHover;
        var pos = _state.Position;
        double hd = HorizontalDistance(pos, home);
        bool replanDue = _t - _lastReturnPlan >= 2;
        if (_route.Count > 0)
        {
            // Still in transit: if the vehicle has driven on, re-plan towards where it is now.
            if (replanDue && HorizontalDistance(_finalTarget, hover) > 15) { PlanRoute(hover); _lastReturnPlan = _t; }
            return;
        }
        if (hd > 20)
        {
            // Chasing a vehicle that got away: re-plan now and then so the route clears obstacles.
            if (replanDue) { PlanRoute(hover); _lastReturnPlan = _t; }
            else { Controller.Target = hover; _finalTarget = hover; }
            return;
        }
        bool vehicleStopped = !_vehA.Moving;
        if (!_landing && vehicleStopped && hd < 1.0) _landing = true;
        if (_landing && (!vehicleStopped || hd > 3)) _landing = false;
        var target = _landing ? home : hover;
        Controller.Target = target;
        _finalTarget = target;
        if (_landing && hd < 0.6 && System.Math.Abs(pos.Z - home.Z) < 0.3 && _state.Velocity.Length < 0.6) Land();
    }

    private void Land()
    {
        _phase = MissionPhase.Standby;
        _standbyAnnounced = true;
        _landedTime = _t;
        double flight = _t - (_returnStartTime ?? _t);
        _linkLostAt = null;
        _linkOkSince = null;
        _landing = false;
        _route.Clear();
        _state = RigidBodyState.AtRest(Scene.Home);
        Controller.Reset();
        Controller.Target = Scene.Home;
        _finalTarget = _relayTarget ?? Scene.Home;
        _hasTarget = _relayTarget is not null;
        Raise("landed", $"Landed on vehicle A {flight:F1} s after the return started; standing by (direct A↔B link OK)");
    }

    private void UpdateRelayMetrics(ChannelTable ct)
    {
        double pRelay = ct.AR.PacketSuccess * ct.RB.PacketSuccess;
        if (_scenario == Scenario.FullFlight && _phase == MissionPhase.Airborne && _linkRestoreTime is null && _hasTarget && pRelay >= 0.9)
        {
            // Link-restore time: from detecting the direct-link loss to a usable relay path.
            _linkRestoreTime = _t - (_linkLostAt ?? 0);
            Raise("link_restored", $"Simulated relay path usable (P_AR·P_RB = {pRelay:F2}) {_linkRestoreTime:F1} s after the direct link was lost");
        }
        if (_scenario == Scenario.StartAtTarget || Monitor.Arrived)
        {
            _pdrSum += pRelay;
            _pdrCount++;
        }
    }

    private SimSnapshot BuildSnapshot(Vec3? wind = null) => new(
        _t, _running, _scenario, _state, _finalTarget, _hasTarget, wind ?? Wind.Current,
        _hasTarget ? Vec3.Distance(_state.Position, _finalTarget) : double.NaN,
        Monitor.Arrived, Monitor.HoverStable, Monitor.HoverRms, Monitor.TimeToTarget,
        _linkRestoreTime, _pdrCount > 0 ? _pdrSum / _pdrCount : double.NaN, _lastChannel, _rtf,
        _phase, _linkLostAt, _launchTime, Config.Mission.LaunchDelayS,
        _vehA.ToSnapshot(), _vehB.ToSnapshot(), _lastPlan, _lastPlanTime,
        _linkOkSince, Config.Mission.ReturnDelayS, _returnStartTime, _landedTime, _marginAvg);

    private void Raise(string kind, string msg)
    {
        var e = new SimEvent(_t, DateTime.UtcNow, kind, msg);
        _eventLog?.Row(e.SimTime, e.WallUtc, e.Kind, e.Message);
        EventRaised?.Invoke(e);
    }

    // ------------------------------------------------------------------ real-time loop

    private void EnsureThread()
    {
        if (_thread is { IsAlive: true }) return;
        _stop = false;
        _thread = new Thread(RealTimeLoop) { IsBackground = true, Name = "SimPhysics", Priority = ThreadPriority.AboveNormal };
        _thread.Start();
    }

    private void RealTimeLoop()
    {
        var sw = Stopwatch.StartNew();
        double wallOrigin = 0, simOrigin = _t;
        bool wasRunning = false;
        var rtfWatch = Stopwatch.StartNew();
        double rtfSim0 = _t;

        while (!_stop)
        {
            if (!_running)
            {
                Step(); // drains commands
                wasRunning = false;
                Thread.Sleep(5);
                continue;
            }
            if (!wasRunning)
            {
                wallOrigin = sw.Elapsed.TotalSeconds;
                simOrigin = _t;
                wasRunning = true;
            }

            double wallTarget = simOrigin + (sw.Elapsed.TotalSeconds - wallOrigin);
            int guard = 0;
            while (_t < wallTarget && _running && guard++ < 500)
            {
                double before = _t;
                Step();
                if (_t < before)
                {
                    // A reset ran inside this step: restart the wall-clock mapping at the new time
                    // instead of "catching up" from the old run's clock.
                    wallOrigin = sw.Elapsed.TotalSeconds;
                    simOrigin = _t;
                    wallTarget = _t;
                    break;
                }
            }

            if (wallTarget - _t > 0.25)
            {
                // Fell behind (e.g. debugger pause): resynchronise instead of catching up faster than 1×.
                Raise("overrun", $"Physics fell {wallTarget - _t:F2} s behind real time; resynchronised");
                wallOrigin = sw.Elapsed.TotalSeconds;
                simOrigin = _t;
            }

            if (rtfWatch.Elapsed.TotalSeconds >= 1.0)
            {
                _rtf = (_t - rtfSim0) / rtfWatch.Elapsed.TotalSeconds;
                rtfSim0 = _t;
                rtfWatch.Restart();
            }
            Thread.Sleep(1);
        }
    }

    // ------------------------------------------------------------------ logging

    private void OpenLogs()
    {
        if (!LoggingEnabled || _flightLog is not null) return;
        string dir = Path.Combine(LogRoot, $"run_{DateTime.Now:yyyyMMdd_HHmmss}_{_scenario}");
        CurrentLogDirectory = dir;
        _flightLog = new CsvLogger(Path.Combine(dir, "flight.csv"),
            "sim_time_s", "wall_utc", "e_m", "n_m", "u_m", "lat_deg", "lon_deg", "alt_m",
            "ve_mps", "vn_mps", "vu_mps", "roll_deg", "pitch_deg", "yaw_deg",
            "wind_e_mps", "wind_n_mps", "wind_u_mps", "target_e_m", "target_n_m", "target_u_m",
            "dist_to_target_m", "arrived", "hover_stable", "m0_radps", "m1_radps", "m2_radps", "m3_radps",
            "mission_phase", "node_a_e_m", "node_a_n_m", "node_b_e_m", "node_b_n_m");
        _channelLog = new CsvLogger(Path.Combine(dir, "channel.csv"),
            "sim_time_s", "wall_utc", "seq", "link", "rssi_dbm", "snr_db", "p_success", "margin_db", "los", "buildings", "distance_m",
            "fresnel", "fresnel_clearance_pct", "diffraction_loss_db", "obstacle_loss_db");
        _eventLog = new CsvLogger(Path.Combine(dir, "events.csv"), "sim_time_s", "wall_utc", "kind", "message");
    }

    private void LogFlight(Vec3 wind)
    {
        if (_flightLog is null) return;
        var s = _state;
        var (lat, lon, alt) = Scene.Geo.ToGeo(s.Position);
        var (r, p, y) = s.Attitude.ToEuler();
        const double k = 180 / System.Math.PI;
        var tg = _finalTarget;
        _flightLog.Row(_t, DateTime.UtcNow, s.Position.X, s.Position.Y, s.Position.Z, lat, lon, alt,
            s.Velocity.X, s.Velocity.Y, s.Velocity.Z, r * k, p * k, y * k,
            wind.X, wind.Y, wind.Z, tg.X, tg.Y, tg.Z,
            _hasTarget ? Vec3.Distance(s.Position, tg) : double.NaN, Monitor.Arrived, Monitor.HoverStable,
            s.MotorSpeeds.M0, s.MotorSpeeds.M1, s.MotorSpeeds.M2, s.MotorSpeeds.M3,
            _phase.ToString(), Scene.NodeA.X, Scene.NodeA.Y, Scene.NodeB.X, Scene.NodeB.Y);
    }

    private void LogChannel(ChannelTable ct)
    {
        if (_channelLog is null) return;
        var now = DateTime.UtcNow;
        foreach (var l in ct.Links)
            _channelLog.Row(ct.SimTime, now, ct.Seq, l.Link.ToString(), l.RssiDbm, l.SnrDb, l.PacketSuccess, l.MarginDb, l.LineOfSight, l.BuildingsCrossed, l.DistanceM,
                l.Fresnel.ToString().ToLowerInvariant(), System.Math.Round(l.FresnelClearancePct, 1), System.Math.Round(l.DiffractionLossDb, 2), System.Math.Round(l.ObstacleLossDb, 2));
    }

    private void FlushLogs()
    {
        _flightLog?.Flush(); _channelLog?.Flush(); _eventLog?.Flush();
    }

    private void CloseLogs()
    {
        _flightLog?.Dispose(); _channelLog?.Dispose(); _eventLog?.Dispose();
        _flightLog = _channelLog = _eventLog = null;
    }

    /// <summary>Executes queued commands immediately (for tests / headless use without the thread).</summary>
    public void Pump()
    {
        while (_commands.TryDequeue(out var cmd)) cmd();
        _snapshot = BuildSnapshot();
    }

    public void Dispose()
    {
        _stop = true;
        _thread?.Join(1000);
        CloseLogs();
    }
}
