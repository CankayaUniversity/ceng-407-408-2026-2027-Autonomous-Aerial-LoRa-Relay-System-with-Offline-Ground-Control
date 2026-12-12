// GcsStub: stands in for the Ground Control Station's simulator link until the real GCS is
// ready. It speaks the same UDP protocol (listen 47002, send 47001) and can run the FR4 relay
// search (reference implementation in RelaySim.Core) to drive the demo flow:
//   link lost → relay position computed → virtual UAV flies → simulated relay links recover.
using System.Globalization;
using RelaySim.Core.Rf;
using RelaySim.Core.Sim;
using RelaySim.Core.World;
using RelaySim.Protocol;

CultureInfo.DefaultThreadCurrentCulture = CultureInfo.InvariantCulture;
Thread.CurrentThread.CurrentCulture = CultureInfo.InvariantCulture;
Console.OutputEncoding = System.Text.Encoding.UTF8;

var cfg = SimConfig.Load(RepoPaths.Config);
string scenePath = args.SkipWhile(a => a != "--scene").Skip(1).FirstOrDefault() ?? RepoPaths.DefaultScene;
var scene = SceneLoader.Load(scenePath);
var model = new PropagationModel(scene, cfg.Rf);

using var link = new UdpLink(cfg.Udp.GcsPort, cfg.Udp.GcsHost, cfg.Udp.ListenPort);
SimState? lastState = null;
ChannelTableMessage? lastTable = null;
bool watch = false;
var pongs = new System.Collections.Concurrent.ConcurrentQueue<double>();

link.MessageReceived += (m, _) =>
{
    switch (m)
    {
        case SimState s: lastState = s; break;
        case ChannelTableMessage ct:
            lastTable = ct;
            if (watch) Console.WriteLine(FormatTable(ct));
            break;
        case SimEventMessage e: Console.WriteLine($"  [sim t={e.SimTime,6:F1}s] {e.Kind}: {e.Text}"); break;
        case Pong p: pongs.Enqueue(MessageCodec.NowUnixMs() - p.TPing); break;
    }
};
link.Start();

Console.WriteLine($"GcsStub — scene '{scene.Name}', listening UDP {cfg.Udp.GcsPort}, simulator at {cfg.Udp.GcsHost}:{cfg.Udp.ListenPort}");

string mode = args.FirstOrDefault(a => !a.StartsWith("--") && a != scenePath) ?? "interactive";
switch (mode)
{
    case "demo": await Demo(); return;
    case "ping": await PingTest(50); return;
    case "plan": PrintPlan(Plan()); return;
    case "calibrate": Calibrate(args.SkipWhile(a => a != "calibrate").Skip(1).FirstOrDefault()); return;
}

PrintHelp();
while (true)
{
    Console.Write("> ");
    var line = Console.ReadLine();
    if (line is null) break;
    var p = line.Trim().Split(' ', StringSplitOptions.RemoveEmptyEntries);
    if (p.Length == 0) continue;
    try
    {
        switch (p[0].ToLowerInvariant())
        {
            case "quit" or "exit" or "q": return;
            case "help" or "?": PrintHelp(); break;
            case "plan": PrintPlan(Plan()); break;
            case "go": await Go(Scenario.FullFlight); break;
            case "hover": await Go(Scenario.StartAtTarget); break;
            case "target":
                SendTarget(new(double.Parse(p[1]), double.Parse(p[2]), double.Parse(p[3])), false);
                break;
            case "move": // move A|B E N [speed]   /   move A stop
                link.Send(new NodeDestination
                {
                    Node = p[1].ToUpperInvariant(),
                    Destination = p[2] == "stop" ? null : Position.Enu(double.Parse(p[2], CultureInfo.InvariantCulture), double.Parse(p[3], CultureInfo.InvariantCulture), 0),
                    SpeedMps = p.Length > 4 ? double.Parse(p[4], CultureInfo.InvariantCulture) : null,
                });
                break;
            case "start": link.Send(new ScenarioCommand { Action = "start" }); break;
            case "pause": link.Send(new ScenarioCommand { Action = "pause" }); break;
            case "reset":
                link.Send(new ScenarioCommand { Action = "reset", Scenario = p.Length > 1 && p[1].StartsWith("h") ? "start_at_target" : "full_flight" });
                break;
            case "ping": await PingTest(p.Length > 1 ? int.Parse(p[1]) : 20); break;
            case "status": PrintStatus(); break;
            case "watch": watch = !watch; Console.WriteLine($"watch {(watch ? "on" : "off")}"); break;
            default: Console.WriteLine("unknown command (help)"); break;
        }
    }
    catch (Exception ex) when (ex is FormatException or IndexOutOfRangeException)
    {
        Console.WriteLine("bad arguments (help)");
    }
}

// ------------------------------------------------------------------------------------------

void Calibrate(string? csv)
{
    if (csv is null || !File.Exists(csv)) { Console.WriteLine("usage: GcsStub calibrate <rssi.csv>  (set,tx_e,tx_n,tx_u,rx_e,rx_n,rx_u,rssi_dbm)"); return; }
    var samples = RfCalibration.LoadCsv(csv);
    Console.WriteLine($"{samples.Count(x => x.Set == "cal")} calibration / {samples.Count(x => x.Set == "val")} validation samples");
    var before = RfCalibration.Validate(model, samples);
    var fit = RfCalibration.Fit(model, samples);
    Console.WriteLine($"Fit: PL0 = {fit.ReferenceLossDb:F2} dB, n = {fit.PathLossExponent:F3}, L_bldg = {fit.BuildingLossDb:F2} dB, sigma = {fit.ShadowingSigmaDb:F2} dB");
    RfCalibration.Apply(model.Rf, fit);
    var after = RfCalibration.Validate(model, samples);
    Console.WriteLine($"Validation RMSE: {before.RmseDb:F2} dB (config) -> {after.RmseDb:F2} dB (fitted); mean error {after.MeanErrorDb:F2} dB; " +
                      $"KPI RMSE <= 8 dB: {(after.RmseDb <= 8 ? "PASS" : "FAIL")}");
    Console.WriteLine("Copy the fitted values into config/sim-params.json -> rf.");
}


RelayPlan Plan()
{
    var sw = System.Diagnostics.Stopwatch.StartNew();
    var plan = new RelayPlanner(model).Plan(scene.NodeA, scene.NodeB);
    Console.WriteLine($"FR4 search: {plan.CandidatesEvaluated} candidates in {sw.ElapsedMilliseconds} ms");
    return plan;
}

void PrintPlan(RelayPlan plan)
{
    var direct = model.Compute(RadioEndpoint.Vertical(scene.NodeA), RadioEndpoint.Vertical(scene.NodeB));
    Console.WriteLine($"  Direct A↔B: RSSI {direct.RssiDbm:F1} dBm, SNR {direct.SnrDb:F1} dB, margin {direct.MarginDb:F1} dB, LOS {direct.LineOfSight}, buildings {direct.BuildingsCrossed}, P {direct.PacketSuccess:F2}");
    if (plan.Aerial is { } a)
        Console.WriteLine($"  Aerial relay {(plan.AerialDegraded ? "(DEGRADED) " : "")}at {a.Position}  margins A {a.LinkA.MarginDb:F1} dB / B {a.LinkB.MarginDb:F1} dB");
    if (plan.Accessible is { } g)
        Console.WriteLine($"  Accessible point {(plan.AccessibleDegraded ? "(DEGRADED) " : "")}'{g.Label}' at {g.Position}  margins A {g.LinkA.MarginDb:F1} dB / B {g.LinkB.MarginDb:F1} dB");
}

void SendTarget(RelaySim.Core.Math.Vec3 t, bool degraded, RelayCandidate? c = null) =>
    link.Send(new TargetWaypoint
    {
        Position = Position.Enu(t.X, t.Y, t.Z),
        Degraded = degraded,
        PredictedMarginADb = c?.LinkA.MarginDb,
        PredictedMarginBDb = c?.LinkB.MarginDb,
    });

async Task Go(Scenario sc)
{
    var plan = Plan();
    PrintPlan(plan);
    if (plan.Aerial is not { } a) { Console.WriteLine("no candidate"); return; }
    link.Send(new ScenarioCommand
    {
        Action = "reset",
        Scenario = sc == Scenario.StartAtTarget ? "start_at_target" : "full_flight",
        Target = Position.Enu(a.Position.X, a.Position.Y, a.Position.Z),
    });
    await Task.Delay(100);
    link.Send(new ScenarioCommand { Action = "start" });
    Console.WriteLine($"Sent reset({sc}) + start with target {a.Position}");
}

async Task Demo()
{
    Console.WriteLine("Demo: full flight to the FR4 relay position. Waiting for the simulator...");
    await Go(Scenario.FullFlight);
    var start = DateTime.UtcNow;
    while ((DateTime.UtcNow - start).TotalSeconds < 120)
    {
        await Task.Delay(2000);
        PrintStatus();
        if (lastState is { HoverStable: true, LinkRestoreTimeS: not null }) break;
    }
    Console.WriteLine("Demo finished.");
    PrintStatus();
}

async Task PingTest(int n)
{
    while (pongs.TryDequeue(out _)) { }
    for (int i = 0; i < n; i++)
    {
        link.Send(new Ping { Id = i });
        await Task.Delay(20);
    }
    await Task.Delay(300);
    var rtt = pongs.ToArray();
    if (rtt.Length == 0) { Console.WriteLine("No pong received — is the simulator running?"); return; }
    Array.Sort(rtt);
    Console.WriteLine($"UDP ping: {rtt.Length}/{n} replies, RTT min {rtt[0]:F2} / median {rtt[rtt.Length / 2]:F2} / max {rtt[^1]:F2} ms; " +
                      $"one-way ≈ {rtt[^1] / 2:F2} ms (KPI < 50 ms: {(rtt[^1] / 2 < 50 ? "PASS" : "FAIL")})");
}

void PrintStatus()
{
    if (lastState is not { } s) { Console.WriteLine("no sim_state received yet"); return; }
    if (s.NodeA is { } na && s.NodeB is { } nb)
        Console.WriteLine($"  A=({na.Position.E:F0},{na.Position.N:F0}){(na.Moving ? $" →{na.RemainingM:F0}m" : "")}  B=({nb.Position.E:F0},{nb.Position.N:F0}){(nb.Moving ? $" →{nb.RemainingM:F0}m" : "")}");
    Console.WriteLine($"  t={s.SimTime,6:F1}s {s.Scenario} phase={s.MissionPhase} launch={Fmt(s.LaunchTimeS)}s running={s.Running} pos=({s.Position.E:F1},{s.Position.N:F1},{s.Position.U:F1}) " +
                      $"dist={s.DistanceToTargetM:F1}m arrived={s.Arrived} hover={s.HoverStable} " +
                      $"t_target={Fmt(s.TimeToTargetS)}s restore={Fmt(s.LinkRestoreTimeS)}s pdr={Fmt(s.PredictedRelayPdr)}");
    if (lastTable is { } ct) Console.WriteLine(FormatTable(ct));
}

static string Fmt(double? v) => v is { } x ? x.ToString("F2") : "-";

static string FormatTable(ChannelTableMessage ct) =>
    $"  table #{ct.TableSeq} t={ct.SimTime:F1}s  " + string.Join("  ", ct.Links.Select(l =>
        $"{l.Link}: {l.RssiDbm,7:F1} dBm SNR {l.SnrDb,6:F1} P {l.PSuccess:F2}{(l.Los ? " LOS" : $" NLOS({l.Buildings})")}"));

static void PrintHelp() => Console.WriteLine("""
Commands:
  plan              run the FR4 relay search on the scene's node positions
  go                plan + reset(full_flight) + start
  hover             plan + reset(start_at_target) + start
  target E N U      send a target waypoint (ENU metres)
  move A|B E N [v]  drive node vehicle A or B to (E, N) at v m/s;  move A stop
  start | pause     control the simulation
  reset [full|hover]
  ping [n]          measure UDP round-trip latency
  (CLI only) calibrate <rssi.csv>   fit RF coefficients and report validation RMSE
  status            last sim_state and channel table
  watch             toggle printing every channel table
  quit
""");
