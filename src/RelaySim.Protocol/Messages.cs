using System.Text.Json.Serialization;

namespace RelaySim.Protocol;

/// <summary>
/// Base of every UDP datagram exchanged between the GCS and the simulator. Each datagram is
/// one UTF-8 JSON object with snake_case fields and a "type" discriminator. See
/// docs/udp-protocol.md for the full contract.
/// </summary>
[JsonPolymorphic(TypeDiscriminatorPropertyName = "type", IgnoreUnrecognizedTypeDiscriminators = false)]
[JsonDerivedType(typeof(TargetWaypoint), "target_waypoint")]
[JsonDerivedType(typeof(ScenarioCommand), "scenario_command")]
[JsonDerivedType(typeof(NodePositions), "node_positions")]
[JsonDerivedType(typeof(NodeDestination), "node_destination")]
[JsonDerivedType(typeof(Ping), "ping")]
[JsonDerivedType(typeof(Pong), "pong")]
[JsonDerivedType(typeof(SimState), "sim_state")]
[JsonDerivedType(typeof(ChannelTableMessage), "channel_table")]
[JsonDerivedType(typeof(SimEventMessage), "event")]
public abstract class Message
{
    public const int CurrentVersion = 1;

    public int Version { get; set; } = CurrentVersion;
    /// <summary>Per-sender sequence number.</summary>
    public long Seq { get; set; }
    /// <summary>Sender wall-clock time, Unix epoch milliseconds (UTC).</summary>
    public double TSent { get; set; }
}

/// <summary>A point given either in local ENU metres or in WGS-84 geographic coordinates.</summary>
public sealed class Position
{
    /// <summary>"enu" or "geo".</summary>
    public string Frame { get; set; } = "enu";
    public double? E { get; set; }
    public double? N { get; set; }
    public double? U { get; set; }
    public double? Lat { get; set; }
    public double? Lon { get; set; }
    /// <summary>Altitude above the scene origin altitude, m (same reference as U).</summary>
    public double? Alt { get; set; }

    public static Position Enu(double e, double n, double u) => new() { Frame = "enu", E = e, N = n, U = u };
    public static Position Geo(double lat, double lon, double alt) => new() { Frame = "geo", Lat = lat, Lon = lon, Alt = alt };
}

// ---------------------------------------------------------------- GCS → Simulator

/// <summary>FR4 result: the relay position the virtual UAV should fly to.</summary>
public sealed class TargetWaypoint : Message
{
    public Position Position { get; set; } = new();
    /// <summary>True when no candidate met the margin requirement (best effort).</summary>
    public bool Degraded { get; set; }
    public double? PredictedMarginADb { get; set; }
    public double? PredictedMarginBDb { get; set; }
}

public sealed class ScenarioCommand : Message
{
    /// <summary>"reset", "start" or "pause".</summary>
    public string Action { get; set; } = "start";
    /// <summary>"full_flight" or "start_at_target" (used with "reset").</summary>
    public string? Scenario { get; set; }
    /// <summary>Optional target for "reset".</summary>
    public Position? Target { get; set; }
}

/// <summary>Last valid coordinates of the field nodes (from GPS telemetry).</summary>
public sealed class NodePositions : Message
{
    public Position? A { get; set; }
    public Position? B { get; set; }
}

/// <summary>Sends node vehicle A or B to a destination (it drives around buildings while the sim runs). Null destination = stop.</summary>
public sealed class NodeDestination : Message
{
    /// <summary>"A" or "B".</summary>
    public string Node { get; set; } = "A";
    public Position? Destination { get; set; }
    public double? SpeedMps { get; set; }
}

public sealed class Ping : Message
{
    public long Id { get; set; }
}

// ---------------------------------------------------------------- Simulator → GCS

public sealed class Pong : Message
{
    public long Id { get; set; }
    /// <summary>The ping's t_sent, echoed back so the sender can compute the round-trip time.</summary>
    public double TPing { get; set; }
}

/// <summary>Virtual UAV state (~20 Hz).</summary>
public sealed class SimState : Message
{
    public double SimTime { get; set; }
    public string Scenario { get; set; } = "full_flight";
    public bool Running { get; set; }
    public Position Position { get; set; } = new();
    public double VE { get; set; }
    public double VN { get; set; }
    public double VU { get; set; }
    public double RollDeg { get; set; }
    public double PitchDeg { get; set; }
    public double YawDeg { get; set; }
    public double WindE { get; set; }
    public double WindN { get; set; }
    public double WindU { get; set; }
    public Position? Target { get; set; }
    public double? DistanceToTargetM { get; set; }
    public bool Arrived { get; set; }
    public bool HoverStable { get; set; }
    public double? TimeToTargetS { get; set; }
    public double? LinkRestoreTimeS { get; set; }
    public double? PredictedRelayPdr { get; set; }
    /// <summary>"standby" (on vehicle A, direct link OK), "launch_pending" (direct link lost, confirming), "airborne",
    /// "returning" (direct link works again: flying back to vehicle A and landing).</summary>
    public string MissionPhase { get; set; } = "airborne";
    /// <summary>Sim time the direct A↔B link was detected lost, s (null while it works).</summary>
    public double? LinkLostAtS { get; set; }
    /// <summary>Sim time of launch from vehicle A, s.</summary>
    public double? LaunchTimeS { get; set; }
    public NodeState? NodeA { get; set; }
    public NodeState? NodeB { get; set; }
}

/// <summary>Node vehicle state inside <see cref="SimState"/>.</summary>
public sealed class NodeState
{
    public Position Position { get; set; } = new();
    /// <summary>Direction the vehicle faces, degrees clockwise from north.</summary>
    public double HeadingDeg { get; set; }
    public bool Moving { get; set; }
    public double SpeedMps { get; set; }
    public Position? Destination { get; set; }
    public double? RemainingM { get; set; }
}

public sealed class ChannelLinkEntry
{
    /// <summary>"AB", "AR" or "RB".</summary>
    public string Link { get; set; } = "";
    public double RssiDbm { get; set; }
    public double SnrDb { get; set; }
    public double PSuccess { get; set; }
    public double MarginDb { get; set; }
    public bool Los { get; set; }
    public int Buildings { get; set; }
    public double DistanceM { get; set; }
    /// <summary>"clear" (≥60 % of the first Fresnel zone clear), "partial" (LOS, zone obstructed) or "blocked" (line blocked).</summary>
    public string Fresnel { get; set; } = "clear";
    /// <summary>First-Fresnel-zone clearance at the most critical point, % of r₁ (negative: the line itself is blocked; 999: nothing near).</summary>
    public double FresnelClearancePct { get; set; }
    /// <summary>Single knife-edge diffraction loss J(ν) of the most critical roof or terrain point, dB.</summary>
    public double DiffractionLossDb { get; set; }
    /// <summary>Obstacle loss applied to this link, dB: J(ν), or min(J(ν), building loss) when the line goes through a building.</summary>
    public double ObstacleLossDb { get; set; }
}

/// <summary>Simulated link-state table for A↔B, A↔Relay, Relay↔B (~5 Hz), forwarded by the GCS to the nodes.</summary>
public sealed class ChannelTableMessage : Message
{
    public double SimTime { get; set; }
    public long TableSeq { get; set; }
    public List<ChannelLinkEntry> Links { get; set; } = [];
}

public sealed class SimEventMessage : Message
{
    public double SimTime { get; set; }
    public string Kind { get; set; } = "";
    public string Text { get; set; } = "";
}
