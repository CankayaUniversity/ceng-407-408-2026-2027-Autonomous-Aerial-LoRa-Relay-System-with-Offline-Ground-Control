using System.Text.Json;
using RelaySim.Core.Control;
using RelaySim.Core.Physics;
using RelaySim.Core.Rf;

namespace RelaySim.Core.Sim;

public sealed class WindSettings
{
    public double MeanSpeed { get; set; } = 3.0;
    public double DirectionFromDeg { get; set; } = 270.0;
    public double GustSigma { get; set; } = 0.8;
    public double GustTimeConstant { get; set; } = 2.0;
    public int Seed { get; set; } = 1234;
}

public sealed class TimingSettings
{
    public double PhysicsHz { get; set; } = 500;
    public double ChannelTableHz { get; set; } = 5;
    public double StateHz { get; set; } = 20;
    public double LogHz { get; set; } = 20;
}

public sealed class UdpSettings
{
    /// <summary>Port the simulator listens on (GCS → Sim).</summary>
    public int ListenPort { get; set; } = 47001;
    /// <summary>Host/port the simulator publishes to (Sim → GCS).</summary>
    public string GcsHost { get; set; } = "127.0.0.1";
    public int GcsPort { get; set; } = 47002;
}

/// <summary>All tunable parameters, loaded from config/sim-params.json.</summary>
/// <summary>
/// Launch rule for the full-flight scenario. Nodes A and B are vehicles and the UAV rides on
/// vehicle A. It launches before the direct A↔B link is lost: when the link margin, averaged over
/// <see cref="MarginAverageS"/>, stays below <see cref="LaunchMarginDb"/> for <see cref="LaunchDelayS"/>.
/// It returns only when the averaged margin stays at or above the higher <see cref="ReturnMarginDb"/>
/// for <see cref="ReturnDelayS"/>; the gap between the two thresholds and the averaging keep
/// shadowing from sending the UAV up and down.
/// </summary>
public sealed class MissionSettings
{
    /// <summary>false = launch as soon as the run starts (old behaviour).</summary>
    public bool LaunchOnLinkLoss { get; set; } = true;
    /// <summary>Launch when the averaged direct-link margin is below this, dB (10 dB ⇔ RSSI ≈ −119.5 dBm at SF9; same as the FR4 margin).</summary>
    public double LaunchMarginDb { get; set; } = 10.0;
    /// <summary>The relay is no longer needed when the averaged direct-link margin is at or above this, dB.</summary>
    public double ReturnMarginDb { get; set; } = 15.0;
    /// <summary>Length of the moving average of the direct-link margin, s (the shadowing correlation time is 3 s).</summary>
    public double MarginAverageS { get; set; } = 5.0;
    /// <summary>How long the averaged margin must stay below <see cref="LaunchMarginDb"/> before launch, s.</summary>
    public double LaunchDelayS { get; set; } = 2.0;

    /// <summary>
    /// Built-in FR4 (stands in for the GCS): plan the relay point for the node positions when the
    /// direct link is lost, and re-plan while airborne as the vehicles move. Turn off when a real
    /// GCS computes FR4 and sends <c>target_waypoint</c>.
    /// </summary>
    public bool AutoRelayPlanning { get; set; } = true;
    /// <summary>Minimum time between re-plans while airborne, s.</summary>
    public double ReplanIntervalS { get; set; } = 3.0;
    /// <summary>Re-plan only if a vehicle has moved at least this far since the last plan, m.</summary>
    public double ReplanMoveM { get; set; } = 10.0;
    /// <summary>
    /// Fly back to vehicle A and land on it once the direct A↔B link works again without the
    /// relay (e.g. the vehicles drove back into range). false = stay at the relay point.
    /// </summary>
    public bool ReturnOnLinkRestore { get; set; } = true;
    /// <summary>How long the averaged margin must stay at or above <see cref="ReturnMarginDb"/> before the
    /// return starts, s. Much longer than <see cref="LaunchDelayS"/> so a short recovery does not send the UAV home and back.</summary>
    public double ReturnDelayS { get; set; } = 20.0;
    /// <summary>Default node vehicle speed, m/s (18 km/h).</summary>
    public double VehicleSpeedMps { get; set; } = 5.0;
}

public sealed class SimConfig
{
    public QuadrotorParams Quadrotor { get; set; } = new();
    public FlightControllerGains Controller { get; set; } = new();
    public RfParameters Rf { get; set; } = new();
    public WindSettings Wind { get; set; } = new();
    public TimingSettings Timing { get; set; } = new();
    public UdpSettings Udp { get; set; } = new();
    public MissionSettings Mission { get; set; } = new();
    /// <summary>Optional fitted packet-success curve (CSV "snr_db,p_success"), relative to the config file.</summary>
    public string? PacketSuccessCurveCsv { get; set; }
    public string LogDirectory { get; set; } = "logs";
    public int ShadowingSeed { get; set; } = 7;

    public static readonly JsonSerializerOptions JsonOptions = new()
    {
        PropertyNameCaseInsensitive = true,
        ReadCommentHandling = JsonCommentHandling.Skip,
        AllowTrailingCommas = true,
        WriteIndented = true,
    };

    public static SimConfig Load(string path) =>
        JsonSerializer.Deserialize<SimConfig>(File.ReadAllText(path), JsonOptions) ?? new SimConfig();

    public void Save(string path) => File.WriteAllText(path, JsonSerializer.Serialize(this, JsonOptions));
}
