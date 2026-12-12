using RelaySim.Core.Math;
using RelaySim.Core.World;

namespace RelaySim.Core.Rf;

public sealed record RelayCandidate(Vec3 Position, LinkResult LinkA, LinkResult LinkB, bool Feasible, string? Label = null)
{
    public double WorstMarginDb => System.Math.Min(LinkA.MarginDb, LinkB.MarginDb);
}

public sealed record RelayPlan(RelayCandidate? Aerial, bool AerialDegraded, RelayCandidate? Accessible, bool AccessibleDegraded, int CandidatesEvaluated);

/// <summary>
/// Reference implementation of the FR4 relay-position search (normally part of the GCS; kept
/// here so the demo stub and the GCS team share one tested algorithm).
/// A candidate is feasible (RF model v4) if the first Fresnel zone is at least
/// <see cref="RfParameters.FresnelClearanceRequired"/> (60 %) clear on the links to both nodes, so no
/// diffraction loss, and the mean margin on both links is ≥ <see cref="RfParameters.RequiredMarginDb"/>. Among feasible candidates the lowest
/// altitude (above ground) wins; if none is feasible, the candidate with the best worst-link
/// margin is returned and flagged as degraded. The same rule is applied separately to the
/// operator-marked ground-reachable points.
/// </summary>
public sealed class RelayPlanner
{
    private readonly PropagationModel _model;

    public double GridStepM { get; set; } = 10;
    public double MinAglM { get; set; } = 10;
    public double MaxAglM { get; set; } = 120;
    public double AltitudeStepM { get; set; } = 5;
    /// <summary>Search box padding around the A–B bounding rectangle, m.</summary>
    public double PaddingM { get; set; } = 80;

    public RelayPlanner(PropagationModel model) => _model = model;

    public RelayPlan Plan(Vec3 nodeA, Vec3 nodeB, IEnumerable<AccessiblePoint>? accessible = null)
    {
        var scene = _model.Scene;
        double minX = System.Math.Min(nodeA.X, nodeB.X) - PaddingM, maxX = System.Math.Max(nodeA.X, nodeB.X) + PaddingM;
        double minY = System.Math.Min(nodeA.Y, nodeB.Y) - PaddingM, maxY = System.Math.Max(nodeA.Y, nodeB.Y) + PaddingM;

        RelayCandidate? best = null, fallback = null;
        int evaluated = 0;
        for (double agl = MinAglM; agl <= MaxAglM + 1e-9; agl += AltitudeStepM)
        {
            for (double x = minX; x <= maxX + 1e-9; x += GridStepM)
                for (double y = minY; y <= maxY + 1e-9; y += GridStepM)
                {
                    var p = new Vec3(x, y, scene.Terrain.HeightAt(x, y) + agl);
                    if (scene.Buildings.Any(b => b.Contains(p))) continue;
                    var c = Evaluate(p, nodeA, nodeB);
                    evaluated++;
                    if (c.Feasible && (best is null || c.WorstMarginDb > best.WorstMarginDb)) best = c;
                    if (fallback is null || c.WorstMarginDb > fallback.WorstMarginDb) fallback = c;
                }
            if (best is not null) break; // lowest altitude layer with a feasible point found
        }

        RelayCandidate? acc = null, accFallback = null;
        foreach (var ap in accessible ?? scene.AccessiblePoints)
        {
            var c = Evaluate(ap.Position, nodeA, nodeB) with { Label = ap.Name };
            evaluated++;
            if (c.Feasible && (acc is null || ap.Position.Z < acc.Position.Z ||
                               (ap.Position.Z == acc.Position.Z && c.WorstMarginDb > acc.WorstMarginDb))) acc = c;
            if (accFallback is null || c.WorstMarginDb > accFallback.WorstMarginDb) accFallback = c;
        }

        return new RelayPlan(best ?? fallback, best is null, acc ?? accFallback, acc is null && accFallback is not null, evaluated);
    }

    public RelayCandidate Evaluate(Vec3 p, Vec3 nodeA, Vec3 nodeB)
    {
        var r = RadioEndpoint.Vertical(p);
        var la = _model.Compute(RadioEndpoint.Vertical(nodeA), r);
        var lb = _model.Compute(r, RadioEndpoint.Vertical(nodeB));
        double req = _model.Rf.RequiredMarginDb;
        // 60 % of the first Fresnel zone clear on both links, so the chosen point is not on a knife
        // edge where a few decimetres of hover error would put a roof edge or a hill into the path.
        bool clear = la.Fresnel == FresnelState.Clear && lb.Fresnel == FresnelState.Clear;
        bool ok = clear && la.MarginDb >= req && lb.MarginDb >= req;
        return new RelayCandidate(p, la, lb, ok);
    }
}
