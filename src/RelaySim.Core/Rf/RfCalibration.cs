using System.Globalization;
using RelaySim.Core.Math;

namespace RelaySim.Core.Rf;

/// <summary>One field RSSI measurement between two vertical antennas.</summary>
public sealed record RssiSample(string Set, Vec3 Tx, Vec3 Rx, double RssiDbm);

public sealed record ValidationReport(int Count, double RmseDb, double MeanErrorDb, double MaxAbsErrorDb);

public sealed record CalibrationResult(double ReferenceLossDb, double PathLossExponent, double BuildingLossDb, double ShadowingSigmaDb, int Count);

/// <summary>
/// Fits the log-distance coefficients on the calibration subset and reports the error on the
/// separate validation subset (FR7: RMSE and mean error in dB; target RMSE ≤ 8 dB).
/// CSV columns: set,tx_e,tx_n,tx_u,rx_e,rx_n,rx_u,rssi_dbm   (set = "cal" or "val").
/// </summary>
public static class RfCalibration
{
    public static List<RssiSample> LoadCsv(string path)
    {
        var list = new List<RssiSample>();
        foreach (var line in File.ReadLines(path))
        {
            var c = line.Split(',');
            if (c.Length < 8) continue;
            var v = new double[7];
            bool ok = true;
            for (int i = 0; i < 7; i++)
                ok &= double.TryParse(c[i + 1], NumberStyles.Float, CultureInfo.InvariantCulture, out v[i]);
            if (!ok) continue; // header or malformed
            list.Add(new RssiSample(c[0].Trim().ToLowerInvariant(), new Vec3(v[0], v[1], v[2]), new Vec3(v[3], v[4], v[5]), v[6]));
        }
        return list;
    }

    /// <summary>
    /// Least-squares fit of PL0, n and L_bldg on the "cal" samples; σ from the residuals.
    /// The knife-edge loss has no calibration parameter (RF model v4): it is computed from the
    /// geometry and subtracted first — J(ν) on links clear of buildings, the terrain part J(ν_terrain)
    /// on links through buildings, whose remaining excess is the calibrated building loss.
    /// </summary>
    public static CalibrationResult Fit(PropagationModel model, IEnumerable<RssiSample> samples)
    {
        var rf = model.Rf;
        var rows = new List<(double X1, double N, double Pl)>();
        foreach (var s in samples.Where(s => s.Set == "cal"))
        {
            var dir = s.Rx - s.Tx;
            double gT = AntennaModel.GainDbi(Vec3.UnitZ, dir, rf.AntennaPeakGainDbi);
            double gR = AntennaModel.GainDbi(Vec3.UnitZ, -dir, rf.AntennaPeakGainDbi);
            double plMeasured = rf.TxPowerDbm - 2 * rf.CableLossDb + gT + gR - s.RssiDbm;
            double d = System.Math.Max(dir.Length, rf.ReferenceDistanceM);
            int n = model.Scene.Obstructions(s.Tx, s.Rx).Count();
            double known = 0;
            if (!model.Legacy)
            {
                var k = KnifeEdge.Compute(model.Scene, s.Tx, s.Rx, rf.WavelengthM, rf.ProfileStepM, model.MultiEdge);
                known = n > 0 ? k.TerrainLossDb : k.DiffractionLossDb;
            }
            rows.Add((10 * System.Math.Log10(d / rf.ReferenceDistanceM), n, plMeasured - known));
        }
        if (rows.Count < 3) throw new InvalidOperationException("At least three calibration samples are needed.");

        bool hasObstructed = rows.Any(r => r.N > 0) && rows.Any(r => r.N == 0);
        double pl0 = 0, nExp = 0, lb = rf.BuildingLossDb;
        bool fitted = false;
        if (hasObstructed)
        {
            var beta = LeastSquares(rows.Select(r => new[] { 1.0, r.X1, r.N }).ToList(), rows.Select(r => r.Pl).ToList());
            (pl0, nExp, lb) = (beta[0], beta[1], beta[2]);
            fitted = lb >= 0;
            if (!fitted) lb = 0; // a negative obstruction loss is not physical: clamp and refit
        }
        if (!fitted)
        {
            // Building loss not identifiable (or clamped): keep it fixed and fit PL0 and n.
            var beta = LeastSquares(rows.Select(r => new[] { 1.0, r.X1 }).ToList(), rows.Select(r => r.Pl - r.N * lb).ToList());
            (pl0, nExp) = (beta[0], beta[1]);
        }
        var res = rows.Select(r => r.Pl - (pl0 + nExp * r.X1 + lb * r.N)).ToList();
        double mean = res.Average();
        double sigma = System.Math.Sqrt(res.Sum(x => (x - mean) * (x - mean)) / System.Math.Max(1, res.Count - 1));
        return new CalibrationResult(pl0, nExp, lb, sigma, rows.Count);
    }

    public static void Apply(RfParameters rf, CalibrationResult c)
    {
        rf.ReferenceLossDb = c.ReferenceLossDb;
        rf.PathLossExponent = c.PathLossExponent;
        rf.BuildingLossDb = c.BuildingLossDb;
        rf.ShadowingSigmaDb = c.ShadowingSigmaDb;
    }

    /// <summary>Compares mean-model predictions with the "val" samples (error = predicted − measured).</summary>
    public static ValidationReport Validate(PropagationModel model, IEnumerable<RssiSample> samples)
    {
        var errors = samples.Where(s => s.Set == "val")
            .Select(s => model.Compute(RadioEndpoint.Vertical(s.Tx), RadioEndpoint.Vertical(s.Rx)).RssiDbm - s.RssiDbm)
            .ToList();
        if (errors.Count == 0) return new ValidationReport(0, double.NaN, double.NaN, double.NaN);
        return new ValidationReport(
            errors.Count,
            System.Math.Sqrt(errors.Average(e => e * e)),
            errors.Average(),
            errors.Max(System.Math.Abs));
    }

    /// <summary>Solves (XᵀX)β = Xᵀy with Gaussian elimination (small dense systems).</summary>
    private static double[] LeastSquares(List<double[]> x, List<double> y)
    {
        int k = x[0].Length;
        var a = new double[k, k + 1];
        for (int r = 0; r < x.Count; r++)
            for (int i = 0; i < k; i++)
            {
                for (int j = 0; j < k; j++) a[i, j] += x[r][i] * x[r][j];
                a[i, k] += x[r][i] * y[r];
            }
        for (int col = 0; col < k; col++)
        {
            int piv = col;
            for (int r = col + 1; r < k; r++) if (System.Math.Abs(a[r, col]) > System.Math.Abs(a[piv, col])) piv = r;
            if (System.Math.Abs(a[piv, col]) < 1e-12) throw new InvalidOperationException("Calibration data are degenerate (e.g. all samples at the same distance).");
            for (int j = 0; j <= k; j++) (a[col, j], a[piv, j]) = (a[piv, j], a[col, j]);
            for (int r = 0; r < k; r++)
            {
                if (r == col) continue;
                double f = a[r, col] / a[col, col];
                for (int j = col; j <= k; j++) a[r, j] -= f * a[col, j];
            }
        }
        var beta = new double[k];
        for (int i = 0; i < k; i++) beta[i] = a[i, k] / a[i, i];
        return beta;
    }
}
