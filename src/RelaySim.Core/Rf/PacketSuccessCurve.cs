using System.Globalization;

namespace RelaySim.Core.Rf;

/// <summary>
/// Packet success probability as a function of SNR, used by the firmware channel-emulation
/// layer in HIL bench mode. The default is a logistic curve centred just below the SF's
/// demodulation limit; once field data exist, a fitted curve (SNR, P) table is loaded from CSV
/// and linearly interpolated. Either form is monotonically non-decreasing in SNR.
/// </summary>
public sealed class PacketSuccessCurve
{
    private readonly double[]? _snr;
    private readonly double[]? _p;
    public double Snr50 { get; }
    public double Slope { get; }
    public string Source { get; }

    private PacketSuccessCurve(double snr50, double slope, string source)
    {
        Snr50 = snr50; Slope = slope; Source = source;
    }

    private PacketSuccessCurve(double[] snr, double[] p, string source)
    {
        _snr = snr; _p = p; Source = source;
    }

    public static PacketSuccessCurve Logistic(double snr50, double slope) =>
        new(snr50, slope, $"logistic(snr50={snr50:F1} dB, s={slope:F2} dB)");

    /// <summary>Default for an SF: 50 % success 1 dB below the SNR limit, ~2 dB transition.</summary>
    public static PacketSuccessCurve Default(int sf) => Logistic(RfParameters.SnrLimitFor(sf) - 1.0, 0.6);

    /// <summary>Loads "snr_db,p_success" rows (header allowed). Points are sorted and made monotone.</summary>
    public static PacketSuccessCurve FromCsv(string path)
    {
        var pts = new List<(double S, double P)>();
        foreach (var line in File.ReadLines(path))
        {
            var parts = line.Split(',', ';');
            if (parts.Length < 2) continue;
            if (!double.TryParse(parts[0], NumberStyles.Float, CultureInfo.InvariantCulture, out double s)) continue;
            if (!double.TryParse(parts[1], NumberStyles.Float, CultureInfo.InvariantCulture, out double p)) continue;
            pts.Add((s, System.Math.Clamp(p, 0, 1)));
        }
        if (pts.Count < 2) throw new InvalidDataException("Packet success curve needs at least two points.");
        pts.Sort((x, y) => x.S.CompareTo(y.S));
        var snr = pts.Select(x => x.S).ToArray();
        var pr = pts.Select(x => x.P).ToArray();
        for (int i = 1; i < pr.Length; i++) pr[i] = System.Math.Max(pr[i], pr[i - 1]); // enforce monotone
        return new PacketSuccessCurve(snr, pr, $"table({Path.GetFileName(path)}, {pts.Count} pts)");
    }

    public double Evaluate(double snrDb)
    {
        if (_snr is null) return 1.0 / (1.0 + System.Math.Exp(-(snrDb - Snr50) / Slope));
        if (snrDb <= _snr[0]) return _p![0];
        if (snrDb >= _snr[^1]) return _p![^1];
        int i = Array.BinarySearch(_snr, snrDb);
        if (i >= 0) return _p![i];
        i = ~i;
        double t = (snrDb - _snr[i - 1]) / (_snr[i] - _snr[i - 1]);
        return _p![i - 1] + t * (_p[i] - _p[i - 1]);
    }
}
