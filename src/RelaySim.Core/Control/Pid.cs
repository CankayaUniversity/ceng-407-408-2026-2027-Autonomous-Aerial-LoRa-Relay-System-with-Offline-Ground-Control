namespace RelaySim.Core.Control;

/// <summary>
/// Scalar PID with integral clamping (anti-windup), output saturation and an optional
/// first-order low-pass filter on the derivative term.
/// </summary>
public sealed class Pid
{
    public double Kp { get; set; }
    public double Ki { get; set; }
    public double Kd { get; set; }
    public double IntegralLimit { get; set; } = double.PositiveInfinity;
    public double OutputLimit { get; set; } = double.PositiveInfinity;
    /// <summary>Derivative filter time constant, s (0 = unfiltered).</summary>
    public double DerivativeFilterTau { get; set; }

    private double _integral;
    private double _prevError;
    private double _dFiltered;
    private bool _first = true;

    public Pid(double kp, double ki, double kd)
    {
        Kp = kp; Ki = ki; Kd = kd;
    }

    public double Integral => _integral;

    public void Reset()
    {
        _integral = 0;
        _prevError = 0;
        _dFiltered = 0;
        _first = true;
    }

    /// <summary>Update with the error; the derivative is computed from successive errors.</summary>
    public double Update(double error, double dt)
    {
        double raw = _first ? 0 : (error - _prevError) / dt;
        _first = false;
        _prevError = error;
        return Compute(error, raw, dt);
    }

    /// <summary>Update with an externally measured error rate (avoids derivative kick).</summary>
    public double Update(double error, double errorRate, double dt) => Compute(error, errorRate, dt);

    private double Compute(double error, double errorRate, double dt)
    {
        if (DerivativeFilterTau > 0)
        {
            double a = dt / (DerivativeFilterTau + dt);
            _dFiltered += a * (errorRate - _dFiltered);
        }
        else
        {
            _dFiltered = errorRate;
        }

        double candidateIntegral = System.Math.Clamp(_integral + error * dt, -IntegralLimit, IntegralLimit);
        double output = Kp * error + Ki * candidateIntegral + Kd * _dFiltered;
        double saturated = System.Math.Clamp(output, -OutputLimit, OutputLimit);

        // Conditional integration: only accept the new integral if it does not push further into saturation.
        if (saturated == output || System.Math.Sign(error) != System.Math.Sign(output))
            _integral = candidateIntegral;

        return saturated;
    }
}
