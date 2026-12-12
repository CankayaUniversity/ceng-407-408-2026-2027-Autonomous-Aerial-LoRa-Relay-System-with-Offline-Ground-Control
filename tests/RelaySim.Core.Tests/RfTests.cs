using RelaySim.Core.Math;
using RelaySim.Core.Rf;
using RelaySim.Core.World;

namespace RelaySim.Core.Tests;

public class RfTests
{
    private static readonly Aabb Box = new(new Vec3(0, 0, 0), new Vec3(10, 10, 10));

    [Fact]
    public void Slab_Hit()
    {
        Assert.True(Box.IntersectSegment(new Vec3(-5, 5, 5), new Vec3(15, 5, 5), out var t0, out var t1));
        Assert.Equal(0.25, t0, 9);
        Assert.Equal(0.75, t1, 9);
    }

    [Fact]
    public void Slab_Miss()
    {
        Assert.False(Box.IntersectSegment(new Vec3(-5, 15, 5), new Vec3(15, 15, 5), out _, out _));
        Assert.False(Box.IntersectSegment(new Vec3(-5, -5, 11), new Vec3(15, 15, 11), out _, out _)); // passes above
    }

    [Fact]
    public void Slab_SegmentEndsBeforeBox()
    {
        Assert.False(Box.IntersectSegment(new Vec3(-10, 5, 5), new Vec3(-1, 5, 5), out _, out _));
    }

    [Fact]
    public void Slab_AxisParallelRay_InsideAndOutsideSlab()
    {
        Assert.True(Box.IntersectSegment(new Vec3(5, -5, 5), new Vec3(5, 20, 5), out _, out _));  // dx = dz = 0, inside x/z slabs
        Assert.False(Box.IntersectSegment(new Vec3(12, -5, 5), new Vec3(12, 20, 5), out _, out _)); // dx = 0, outside x slab
    }

    [Fact]
    public void Slab_DiagonalThroughCorner()
    {
        Assert.True(Box.IntersectSegment(new Vec3(-1, -1, -1), new Vec3(11, 11, 11), out var t0, out var t1));
        Assert.Equal(1.0 / 12, t0, 9);
        Assert.Equal(11.0 / 12, t1, 9);
    }

    private static CampusScene OneBuildingScene() => new()
    {
        Name = "test",
        Geo = new GeoReference(39.8, 32.7),
        Terrain = new Terrain(),
        Buildings = [new Building { Name = "B", Box = new Aabb(new Vec3(40, -20, 0), new Vec3(60, 20, 20)) }],
        NodeA = new Vec3(0, 0, 1.5),
        NodeB = new Vec3(100, 0, 1.5),
    };

    [Fact]
    public void PathLoss_FreeSpaceReferenceAndExponent()
    {
        var scene = OneBuildingScene();
        var rf = new RfParameters { PathLossExponent = 2.0 };
        var m = new PropagationModel(scene, rf);
        // Clear path, far from the building: PL(100 m) = 31.2 + 20·log10(100) = 71.2 dB
        var r = m.MeanPathLoss(new Vec3(0, 100, 50), new Vec3(100, 100, 50));
        Assert.True(r.Los);
        Assert.Equal(0, r.Buildings);
        Assert.Equal(0, r.ObstacleLossDb, 9); // 50 m above flat ground: Fresnel zone clear
        Assert.Equal(71.2, r.PathLossDb, 6);
    }

    [Fact]
    public void PathLoss_ThroughBuilding_UsesCalibratedLossWhenSmallerThanDiffraction()
    {
        var scene = OneBuildingScene();
        var rf = new RfParameters { PathLossExponent = 2.0, BuildingLossDb = 15 };
        var m = new PropagationModel(scene, rf);
        var r = m.MeanPathLoss(scene.NodeA, scene.NodeB);
        Assert.False(r.Los);
        Assert.Equal(1, r.Buildings);
        // Roof 18.5 m above the line 40 m from A: ν ≈ 9, J ≈ 32 dB > 15 dB through the building.
        Assert.True(r.DiffractionLossDb > 30, $"J = {r.DiffractionLossDb:F1}");
        Assert.Equal(15 + r.TerrainLossDb, r.ObstacleLossDb, 6); // min(J, L_bldg + ground part)
        Assert.Equal(71.2 + r.ObstacleLossDb, r.PathLossDb, 6);
        Assert.Equal(FresnelState.Blocked, m.Compute(RadioEndpoint.Vertical(scene.NodeA), RadioEndpoint.Vertical(scene.NodeB)).Fresnel);
    }

    [Fact]
    public void PathLoss_JustUnderRoofEdge_UsesDiffractionWhenSmaller()
    {
        // Line 0.5 m below the 20 m roof: through the building on paper, but J(ν) ≈ 8 dB < 15 dB.
        var scene = OneBuildingScene();
        var m = new PropagationModel(scene, new RfParameters { BuildingLossDb = 15 });
        var r = m.MeanPathLoss(new Vec3(0, 0, 19.5), new Vec3(100, 0, 19.5));
        Assert.Equal(1, r.Buildings);
        Assert.InRange(r.DiffractionLossDb, 6, 10);
        Assert.Equal(r.DiffractionLossDb, r.ObstacleLossDb, 9);
    }

    [Fact]
    public void FresnelState_ClearPartialBlockedOverARoof()
    {
        var scene = OneBuildingScene();
        var m = new PropagationModel(scene, new RfParameters());
        LinkResult At(double z) => m.Compute(RadioEndpoint.Vertical(new Vec3(0, 0, z)), RadioEndpoint.Vertical(new Vec3(100, 0, z)));
        // r1 at the roof edge (40 m / 60 m) ≈ 3.6 m: 60 % clear needs ≈ 2.2 m above the roof.
        var high = At(30); var low = At(21); var through = At(15);
        Assert.Equal(FresnelState.Clear, high.Fresnel);
        Assert.Equal(0, high.DiffractionLossDb, 9);
        Assert.Equal(FresnelState.Partial, low.Fresnel);
        Assert.InRange(low.FresnelClearancePct, 0, 60);
        Assert.InRange(low.DiffractionLossDb, 0.5, 6);
        Assert.Equal(FresnelState.Blocked, through.Fresnel);
        Assert.True(through.FresnelClearancePct < 0);
    }

    [Fact]
    public void FresnelState_LinkGrazingAWall_IsNotClear()
    {
        // Building x 40–60, y −20…20, 20 m high. Link at 10 m height passing beside the south wall.
        var scene = OneBuildingScene();
        var m = new PropagationModel(scene, new RfParameters());
        LinkResult At(double y) => m.Compute(RadioEndpoint.Vertical(new Vec3(0, y, 10)), RadioEndpoint.Vertical(new Vec3(100, y, 10)));
        var grazing = At(-20.3); var wide = At(-30);
        Assert.True(grazing.LineOfSight);
        Assert.Equal(0, grazing.BuildingsCrossed);
        Assert.Equal(FresnelState.Partial, grazing.Fresnel);          // 0.3 m from the wall, r1 ≈ 3.6 m
        Assert.InRange(grazing.DiffractionLossDb, 4, 9);              // almost grazing at both wall corners: 5.5 dB + the second corner
        Assert.Equal(FresnelState.Clear, wide.Fresnel);               // 10 m from the wall
        Assert.Equal(0, wide.ObstacleLossDb, 9);
    }

    [Fact]
    public void Antenna_TiltChangesGainTowardNode()
    {
        var toNode = new Vec3(100, 0, 0);
        double level = AntennaModel.GainDbi(Vec3.UnitZ, toNode, 2.15);
        var tilted = Quat.FromEuler(0, 25 * System.Math.PI / 180, 0).Rotate(Vec3.UnitZ);
        double tilt = AntennaModel.GainDbi(tilted, toNode, 2.15);
        Assert.Equal(2.15, level, 6);
        Assert.True(tilt < level - 0.3, $"tilted gain {tilt:F2} should drop below {level:F2}");
        Assert.Equal(AntennaModel.MinGainDbi, AntennaModel.GainDbi(Vec3.UnitZ, Vec3.UnitZ, 2.15));
    }

    [Fact]
    public void LinkBudget_NoiseFloorAndSensitivity()
    {
        var rf = new RfParameters(); // BW125, NF 6, SF9
        Assert.Equal(-117.03, rf.NoiseFloorDbm, 2);
        Assert.Equal(-129.53, rf.SensitivityDbm, 2);
    }

    [Fact]
    public void PacketSuccessCurve_IsMonotonic()
    {
        var c = PacketSuccessCurve.Default(9);
        double prev = 0;
        for (double snr = -30; snr <= 10; snr += 0.25)
        {
            double p = c.Evaluate(snr);
            Assert.InRange(p, 0, 1);
            Assert.True(p >= prev);
            prev = p;
        }
        Assert.True(c.Evaluate(-20) < 0.01);
        Assert.True(c.Evaluate(-5) > 0.99);
    }

    [Fact]
    public void PacketSuccessCurve_FromCsv_InterpolatesAndForcesMonotone()
    {
        string path = Path.GetTempFileName();
        File.WriteAllText(path, "snr_db,p_success\n-15,0.0\n-12,0.6\n-11,0.5\n-8,1.0\n");
        var c = PacketSuccessCurve.FromCsv(path);
        Assert.Equal(0.3, c.Evaluate(-13.5), 6);
        Assert.Equal(0.6, c.Evaluate(-11), 6); // dip removed
        Assert.Equal(1.0, c.Evaluate(0), 6);
        File.Delete(path);
    }

    [Fact]
    public void Calibration_RecoversKnownCoefficients_AndValidates()
    {
        var scene = OneBuildingScene();
        var truth = new RfParameters { ReferenceLossDb = 35, PathLossExponent = 3.1, BuildingLossDb = 18 };
        var truthModel = new PropagationModel(scene, truth);
        var rng = new GaussianRandom(3);
        var samples = new List<RssiSample>();
        for (int i = 0; i < 400; i++)
        {
            var tx = new Vec3(0, 0, 1.5);
            double x = 10 + 190 * rng.NextUniform();
            double y = -40 + 80 * rng.NextUniform();
            var rx = new Vec3(x, y, 1.5);
            double rssi = truthModel.Compute(RadioEndpoint.Vertical(tx), RadioEndpoint.Vertical(rx)).RssiDbm + 3 * rng.Next();
            samples.Add(new RssiSample(i % 4 == 0 ? "val" : "cal", tx, rx, rssi));
        }

        var fitModel = new PropagationModel(scene, new RfParameters());
        var fit = RfCalibration.Fit(fitModel, samples);
        Assert.InRange(fit.PathLossExponent, 2.9, 3.3);
        Assert.InRange(fit.BuildingLossDb, 16, 20);
        Assert.InRange(fit.ShadowingSigmaDb, 2.5, 3.5);

        RfCalibration.Apply(fitModel.Rf, fit);
        var report = RfCalibration.Validate(fitModel, samples);
        Assert.Equal(100, report.Count);
        Assert.True(report.RmseDb < 4, $"RMSE {report.RmseDb:F2}");
    }

    [Fact]
    public void ChannelTable_ShadowingIsSmoothAndZeroMean()
    {
        var scene = OneBuildingScene();
        var rf = new RfParameters { ShadowingSigmaDb = 4, ShadowingTimeConstantS = 3 };
        var gen = new ChannelTableGenerator(new PropagationModel(scene, rf), seed: 11);
        var noShadow = new PropagationModel(scene, rf).Compute(RadioEndpoint.Vertical(scene.NodeA), RadioEndpoint.Vertical(scene.NodeB)).RssiDbm;
        double prev = double.NaN, maxJump = 0, sum = 0, sum2 = 0;
        int n = 20000;
        for (int i = 0; i < n; i++)
        {
            var ct = gen.Next(i * 0.2, 0.2, new Vec3(50, 0, 40), Vec3.UnitZ);
            double d = ct.AB.RssiDbm - noShadow;
            if (!double.IsNaN(prev)) maxJump = System.Math.Max(maxJump, System.Math.Abs(ct.AB.RssiDbm - prev));
            prev = ct.AB.RssiDbm;
            sum += d; sum2 += d * d;
        }
        double mean = sum / n, std = System.Math.Sqrt(sum2 / n - mean * mean);
        Assert.InRange(mean, -1.0, 1.0);
        Assert.InRange(std, 3.3, 4.7);
        Assert.True(maxJump < 8, $"max jump {maxJump:F1} dB");
    }
}
