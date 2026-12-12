using RelaySim.Core.Math;
using RelaySim.Core.World;

namespace RelaySim.Core.Rf;

/// <summary>One end of a radio link: position and antenna axis (unit vector).</summary>
public readonly record struct RadioEndpoint(Vec3 Position, Vec3 AntennaAxis)
{
    public static RadioEndpoint Vertical(Vec3 p) => new(p, Vec3.UnitZ);
}

/// <summary>First-Fresnel-zone state of a link (3D link colour: green / amber / red).</summary>
public enum FresnelState
{
    /// <summary>At least 60 % of the first Fresnel zone is clear: no diffraction loss.</summary>
    Clear,
    /// <summary>Line of sight, but an obstacle intrudes into the first Fresnel zone.</summary>
    Partial,
    /// <summary>The straight line itself is blocked by a building or terrain.</summary>
    Blocked,
}

public sealed record LinkResult(
    double DistanceM,
    bool LineOfSight,
    int BuildingsCrossed,
    bool FresnelPartlyBlocked,
    double PathLossDb,
    double ShadowingDb,
    double TxGainDbi,
    double RxGainDbi,
    double RssiDbm,
    double SnrDb,
    double MarginDb,
    double PacketSuccess,
    double FresnelClearancePct = 999,
    double DiffractionLossDb = 0,
    double ObstacleLossDb = 0)
{
    public FresnelState Fresnel => !LineOfSight ? FresnelState.Blocked : FresnelPartlyBlocked ? FresnelState.Partial : FresnelState.Clear;
}

/// <summary>Mean path loss and its parts.</summary>
/// <param name="ObstacleLossDb">Loss added for obstacles: J(ν) of the dominant obstacle, or, when the line
/// passes through buildings, the smaller of that and the calibrated building loss (+ terrain diffraction).</param>
public sealed record PathLossBreakdown(
    double PathLossDb,
    double DistanceLossDb,
    int Buildings,
    double BuildingLossDb,
    bool Los,
    bool FresnelPartlyBlocked,
    double FresnelClearancePct,
    double Nu,
    double DiffractionLossDb,
    double TerrainLossDb,
    double ObstacleLossDb);

/// <summary>
/// Deterministic ray-cast propagation model (FR7, RF model v4):
///   PL(d) = PL0 + 10·n·log10(d/d0) + L_obstacle + Xσ          [11]
///   L_obstacle = L_diff                                 line clear of buildings
///              = min(L_diff, Σ L_bldg + L_diff,terrain)   line passes through buildings
///   RSSI  = P_tx − L_cable·2 + G_tx(ψ) + G_rx(ψ) − PL
///   SNR   = RSSI − N_floor,  margin = SNR − SNR_limit(SF)
/// Buildings on the line are found with the Slab Method [12]; L_diff is the ITU-R P.526 knife-edge
/// loss J(ν) of the most critical roof or terrain point (<see cref="KnifeEdge"/>), 0 dB while at
/// least 60 % of the first Fresnel zone is clear, plus (default "multiEdge") up to two further
/// separate obstacles by the Deygout construction; "knifeEdge" keeps the dominant obstacle only. Taking the smaller loss for a building on the
/// line avoids counting it twice (through the building, or over its roof edge); the terrain part is
/// kept on the through-building path because going through a building does not get past a hill.
/// <see cref="RfParameters.ObstacleModel"/> = "buildingCount" restores the v3 model (Σ L_bldg only).
/// </summary>
public sealed class PropagationModel
{
    public CampusScene Scene { get; }
    public RfParameters Rf { get; }
    public PacketSuccessCurve Curve { get; set; }

    public PropagationModel(CampusScene scene, RfParameters rf, PacketSuccessCurve? curve = null)
    {
        Scene = scene;
        Rf = rf;
        Curve = curve ?? PacketSuccessCurve.Default(rf.SpreadingFactor);
    }

    public bool MultiEdge => !string.Equals(Rf.ObstacleModel, "knifeEdge", StringComparison.OrdinalIgnoreCase);

    public bool Legacy => string.Equals(Rf.ObstacleModel, "buildingCount", StringComparison.OrdinalIgnoreCase);

    /// <summary>Mean (shadowing-free) path loss including obstructions.</summary>
    public PathLossBreakdown MeanPathLoss(Vec3 a, Vec3 b)
    {
        double d = System.Math.Max(Vec3.Distance(a, b), Rf.ReferenceDistanceM);
        double distLoss = Rf.ReferenceLossDb + 10 * Rf.PathLossExponent * System.Math.Log10(d / Rf.ReferenceDistanceM);

        int count = 0;
        double buildingLoss = 0;
        foreach (var bld in Scene.Obstructions(a, b))
        {
            buildingLoss += bld.LossDb ?? Rf.BuildingLossDb;
            count++;
        }

        if (Legacy)
        {
            // v3: a calibrated loss per obstructing building; a terrain ridge counts as one building.
            bool ridge = Scene.TerrainBlocks(a, b);
            double obs = buildingLoss + (ridge ? Rf.BuildingLossDb : 0);
            bool clear = count == 0 && !ridge;
            return new PathLossBreakdown(distLoss + obs, distLoss, count, buildingLoss, clear, false, clear ? 999 : -999,
                                         double.NaN, 0, ridge ? Rf.BuildingLossDb : 0, obs);
        }

        var k = KnifeEdge.Compute(Scene, a, b, Rf.WavelengthM, Rf.ProfileStepM, MultiEdge);
        bool terrainBlocks = k.TerrainNu > 0;
        bool los = count == 0 && !terrainBlocks;
        double obstacle = count > 0 ? System.Math.Min(k.DiffractionLossDb, buildingLoss + k.TerrainLossDb) : k.DiffractionLossDb;
        bool partial = los && k.Nu > KnifeEdge.NuForClearance(Rf.FresnelClearanceRequired);
        return new PathLossBreakdown(distLoss + obstacle, distLoss, count, buildingLoss, los, partial, k.ClearancePct,
                                     k.Nu, k.DiffractionLossDb, k.TerrainLossDb, obstacle);
    }

    public LinkResult Compute(RadioEndpoint tx, RadioEndpoint rx, double shadowingDb = 0)
    {
        var m = MeanPathLoss(tx.Position, rx.Position);
        double pl = m.PathLossDb + shadowingDb;
        var dirTx = rx.Position - tx.Position;
        double gTx = AntennaModel.GainDbi(tx.AntennaAxis, dirTx, Rf.AntennaPeakGainDbi);
        double gRx = AntennaModel.GainDbi(rx.AntennaAxis, -dirTx, Rf.AntennaPeakGainDbi);
        double rssi = Rf.TxPowerDbm - 2 * Rf.CableLossDb + gTx + gRx - pl;
        double snr = rssi - Rf.NoiseFloorDbm;
        double margin = snr - Rf.SnrLimitDb;
        return new LinkResult(dirTx.Length, m.Los, m.Buildings, m.FresnelPartlyBlocked, pl, shadowingDb, gTx, gRx, rssi, snr, margin,
                              Curve.Evaluate(snr), m.FresnelClearancePct, m.DiffractionLossDb, m.ObstacleLossDb);
    }
}
