namespace RelaySim.Core.Rf;

/// <summary>
/// LoRa radio profile and calibrated propagation coefficients. Defaults are the project's
/// fixed default profile (868.1 MHz, BW 125 kHz, CR 4/5, SF9, +14 dBm) and starting values
/// for the path-loss model until they are fitted on the campus calibration set.
/// </summary>
public sealed class RfParameters
{
    // ---- Radio profile
    public double FrequencyMHz { get; set; } = 868.1;
    public double BandwidthHz { get; set; } = 125_000;
    public int SpreadingFactor { get; set; } = 9;
    /// <summary>Coding-rate denominator (5 → 4/5).</summary>
    public int CodingRate { get; set; } = 5;
    public double TxPowerDbm { get; set; } = 14.0;
    public double NoiseFigureDb { get; set; } = 6.0;
    public double CableLossDb { get; set; } = 0.5;
    /// <summary>Peak gain of the external 868 MHz antennas (half-wave dipole), dBi.</summary>
    public double AntennaPeakGainDbi { get; set; } = 2.15;

    // ---- Calibrated log-distance path loss: PL = PL0 + 10·n·log10(d/d0) + N·L_bldg + Xσ
    public double ReferenceDistanceM { get; set; } = 1.0;
    /// <summary>Loss at d0, dB. Default is free space at 868 MHz and 1 m (≈31.2 dB).</summary>
    public double ReferenceLossDb { get; set; } = 31.2;
    public double PathLossExponent { get; set; } = 2.7;
    /// <summary>Calibrated loss for a link that goes through a building, dB (per building).</summary>
    public double BuildingLossDb { get; set; } = 14.0;
    /// <summary>
    /// Obstacle loss. "multiEdge" (default) = RF model v4 (first-Fresnel-zone clearance + ITU-R P.526
    /// knife-edge diffraction over the highest roof or terrain point; through a building the smaller
    /// of that and the calibrated building loss) with the Deygout extension: up to two further
    /// separate obstacles, one on each side of the dominant one, add to the loss.
    /// "knifeEdge" = v4 exactly as in the report (dominant obstacle only).
    /// "buildingCount" = v3 rule (Σ L_bldg; a terrain ridge on the line counts as one building).
    /// </summary>
    public string ObstacleModel { get; set; } = "multiEdge";
    /// <summary>Spacing of the points sampled along a link for the knife-edge search, m.</summary>
    public double ProfileStepM { get; set; } = 2.0;
    /// <summary>Fraction of the first Fresnel zone that must be clear for a link to count as clear (FR4, link colour).</summary>
    public double FresnelClearanceRequired { get; set; } = 0.6;
    /// <summary>Log-normal shadowing standard deviation, dB (zero-mean Gaussian in dB).</summary>
    public double ShadowingSigmaDb { get; set; } = 4.0;
    /// <summary>Correlation time of the shadowing term, s.</summary>
    public double ShadowingTimeConstantS { get; set; } = 3.0;

    // ---- Link policy
    /// <summary>FR4 feasibility margin, dB.</summary>
    public double RequiredMarginDb { get; set; } = 10.0;

    public double WavelengthM => 299_792_458.0 / (FrequencyMHz * 1e6);

    /// <summary>Thermal noise floor: −174 dBm/Hz + 10·log10(BW) + NF.</summary>
    public double NoiseFloorDbm => -174.0 + 10 * System.Math.Log10(BandwidthHz) + NoiseFigureDb;

    /// <summary>Demodulation SNR limit for the spreading factor (Semtech SX1261/2 datasheet [14]).</summary>
    public double SnrLimitDb => SnrLimitFor(SpreadingFactor);

    public static double SnrLimitFor(int sf) => sf switch
    {
        5 => -2.5,
        6 => -5.0,
        7 => -7.5,
        8 => -10.0,
        9 => -12.5,
        10 => -15.0,
        11 => -17.5,
        12 => -20.0,
        _ => throw new ArgumentOutOfRangeException(nameof(sf)),
    };

    /// <summary>Receiver sensitivity for the configured profile, dBm.</summary>
    public double SensitivityDbm => NoiseFloorDbm + SnrLimitDb;

    public RfParameters Clone() => (RfParameters)MemberwiseClone();
}
