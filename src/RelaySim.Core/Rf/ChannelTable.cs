using RelaySim.Core.Math;

namespace RelaySim.Core.Rf;

public enum LinkId { AB, AR, RB }

/// <summary>One row of the channel table sent to the GCS (~5 Hz).</summary>
/// <param name="FresnelClearancePct">First-Fresnel-zone clearance at the most critical point, % of r₁ (FR7 output).</param>
/// <param name="DiffractionLossDb">Single knife-edge loss J(ν) of the most critical point (FR7 output).</param>
/// <param name="ObstacleLossDb">Obstacle loss actually applied (J, or min(J, building loss) through a building).</param>
public sealed record ChannelLink(LinkId Link, double RssiDbm, double SnrDb, double PacketSuccess, double MarginDb, bool LineOfSight, int BuildingsCrossed, double DistanceM,
                                 bool FresnelPartlyBlocked = false, double FresnelClearancePct = 999, double DiffractionLossDb = 0, double ObstacleLossDb = 0)
{
    public FresnelState Fresnel => !LineOfSight ? FresnelState.Blocked : FresnelPartlyBlocked ? FresnelState.Partial : FresnelState.Clear;
}

/// <summary>Simulated state of the three links A↔B, A↔Relay, Relay↔B at a point in time.</summary>
public sealed record ChannelTable(long Seq, double SimTime, ChannelLink AB, ChannelLink AR, ChannelLink RB)
{
    public IEnumerable<ChannelLink> Links => [AB, AR, RB];
}

/// <summary>
/// Produces channel tables from the propagation model. Each link has its own slowly varying
/// log-normal shadowing term (first-order Gauss-Markov in dB), so values change smoothly over
/// time instead of jumping every tick. Links are symmetric (same value both directions).
/// </summary>
public sealed class ChannelTableGenerator
{
    private readonly PropagationModel _model;
    private readonly GaussianRandom _rng;
    private readonly double[] _shadow = new double[3];
    private long _seq;

    public bool ShadowingEnabled { get; set; } = true;

    public ChannelTableGenerator(PropagationModel model, int seed = 7)
    {
        _model = model;
        _rng = new GaussianRandom(seed);
        Reset();
    }

    public void Reset()
    {
        _rng.Reset();
        _seq = 0;
        double s = _model.Rf.ShadowingSigmaDb;
        for (int i = 0; i < 3; i++) _shadow[i] = s * _rng.Next();
    }

    private void StepShadowing(double dt)
    {
        double sigma = _model.Rf.ShadowingSigmaDb;
        double a = System.Math.Exp(-dt / System.Math.Max(_model.Rf.ShadowingTimeConstantS, 1e-3));
        double b = sigma * System.Math.Sqrt(1 - a * a);
        for (int i = 0; i < 3; i++) _shadow[i] = _shadow[i] * a + b * _rng.Next();
    }

    /// <param name="relayAntennaAxis">UAV body z axis in world frame (antenna mounted along it).</param>
    public ChannelTable Next(double simTime, double dt, Vec3 relayPosition, Vec3 relayAntennaAxis)
    {
        StepShadowing(dt);
        var scene = _model.Scene;
        var a = RadioEndpoint.Vertical(scene.NodeA);
        var b = RadioEndpoint.Vertical(scene.NodeB);
        var r = new RadioEndpoint(relayPosition, relayAntennaAxis);
        double Sh(int i) => ShadowingEnabled ? _shadow[i] : 0;

        return new ChannelTable(++_seq, simTime,
            ToRow(LinkId.AB, _model.Compute(a, b, Sh(0))),
            ToRow(LinkId.AR, _model.Compute(a, r, Sh(1))),
            ToRow(LinkId.RB, _model.Compute(r, b, Sh(2))));
    }

    private static ChannelLink ToRow(LinkId id, LinkResult l) =>
        new(id, l.RssiDbm, l.SnrDb, l.PacketSuccess, l.MarginDb, l.LineOfSight, l.BuildingsCrossed, l.DistanceM,
            l.FresnelPartlyBlocked, l.FresnelClearancePct, l.DiffractionLossDb, l.ObstacleLossDb);
}
