using RelaySim.Core.Math;

namespace RelaySim.Core.Physics;

/// <summary>
/// Physical parameters of the simulated X-configuration quadrotor carrying the relay payload.
/// Defaults describe a ~1.6 kg class multirotor (frame + battery + LoRa relay payload).
/// </summary>
public sealed class QuadrotorParams
{
    /// <summary>Frame + flight battery mass, kg.</summary>
    public double FrameMass { get; set; } = 1.40;
    /// <summary>Relay payload mass (PCB, 2S 18650 pack, antenna, housing), kg.</summary>
    public double PayloadMass { get; set; } = 0.20;
    public double Mass => FrameMass + PayloadMass;

    /// <summary>Distance from centre to each rotor, m.</summary>
    public double ArmLength { get; set; } = 0.25;

    /// <summary>Thrust coefficient: F = kF · ω², N/(rad/s)².</summary>
    public double ThrustCoefficient { get; set; } = 1.2e-5;
    /// <summary>Drag-torque coefficient: τ = kM · ω², N·m/(rad/s)².</summary>
    public double TorqueCoefficient { get; set; } = 1.9e-7;

    /// <summary>First-order motor time constant, s.</summary>
    public double MotorTimeConstant { get; set; } = 0.03;
    public double MotorMaxSpeed { get; set; } = 1100.0; // rad/s
    public double MotorMinSpeed { get; set; } = 0.0;

    /// <summary>Diagonal of the body inertia tensor (Ixx, Iyy, Izz), kg·m².</summary>
    public Vec3 Inertia { get; set; } = new(0.021, 0.021, 0.037);

    /// <summary>Translational drag: Cd · A (m²). Force = ½ρ·CdA·|v_rel|·v_rel.</summary>
    public double DragCoefficientArea { get; set; } = 0.06;
    /// <summary>Linear angular damping, N·m·s/rad (aerodynamic rotor damping approximation).</summary>
    public double AngularDamping { get; set; } = 0.004;

    public double AirDensity { get; set; } = 1.10; // kg/m³ (~900 m altitude, Ankara)
    public double Gravity { get; set; } = 9.80665;

    public double HoverMotorSpeed => System.Math.Sqrt(Mass * Gravity / (4 * ThrustCoefficient));
    public double MaxTotalThrust => 4 * ThrustCoefficient * MotorMaxSpeed * MotorMaxSpeed;
}
