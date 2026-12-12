namespace RelaySim.Core.Math;

/// <summary>
/// Unit quaternion (W + Xi + Yj + Zk) that rotates vectors from the body frame
/// (x forward, y left, z up) into the world ENU frame.
/// </summary>
public readonly record struct Quat(double W, double X, double Y, double Z)
{
    public static readonly Quat Identity = new(1, 0, 0, 0);

    public double Norm => System.Math.Sqrt(W * W + X * X + Y * Y + Z * Z);

    public Quat Normalized()
    {
        double n = Norm;
        return n > 1e-15 ? new Quat(W / n, X / n, Y / n, Z / n) : Identity;
    }

    public Quat Conjugate() => new(W, -X, -Y, -Z);

    public static Quat operator *(Quat a, Quat b) => new(
        a.W * b.W - a.X * b.X - a.Y * b.Y - a.Z * b.Z,
        a.W * b.X + a.X * b.W + a.Y * b.Z - a.Z * b.Y,
        a.W * b.Y - a.X * b.Z + a.Y * b.W + a.Z * b.X,
        a.W * b.Z + a.X * b.Y - a.Y * b.X + a.Z * b.W);

    public static Quat operator +(Quat a, Quat b) => new(a.W + b.W, a.X + b.X, a.Y + b.Y, a.Z + b.Z);
    public static Quat operator *(Quat a, double s) => new(a.W * s, a.X * s, a.Y * s, a.Z * s);

    /// <summary>Rotate a body-frame vector into the world frame.</summary>
    public Vec3 Rotate(Vec3 v)
    {
        // v' = v + 2w(q x v) + 2 q x (q x v)
        var q = new Vec3(X, Y, Z);
        var t = 2.0 * Vec3.Cross(q, v);
        return v + W * t + Vec3.Cross(q, t);
    }

    /// <summary>Rotate a world-frame vector into the body frame.</summary>
    public Vec3 RotateInverse(Vec3 v) => Conjugate().Rotate(v);

    /// <summary>Time derivative q̇ = ½ q ⊗ (0, ω) with ω in the body frame.</summary>
    public Quat Derivative(Vec3 omegaBody) => this * new Quat(0, omegaBody.X, omegaBody.Y, omegaBody.Z) * 0.5;

    /// <summary>ZYX (yaw-pitch-roll) Euler angles in radians.</summary>
    public static Quat FromEuler(double roll, double pitch, double yaw)
    {
        double cr = System.Math.Cos(roll / 2), sr = System.Math.Sin(roll / 2);
        double cp = System.Math.Cos(pitch / 2), sp = System.Math.Sin(pitch / 2);
        double cy = System.Math.Cos(yaw / 2), sy = System.Math.Sin(yaw / 2);
        return new Quat(
            cr * cp * cy + sr * sp * sy,
            sr * cp * cy - cr * sp * sy,
            cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy);
    }

    /// <summary>Returns (roll, pitch, yaw) in radians, ZYX convention.</summary>
    public (double Roll, double Pitch, double Yaw) ToEuler()
    {
        double roll = System.Math.Atan2(2 * (W * X + Y * Z), 1 - 2 * (X * X + Y * Y));
        double sinp = System.Math.Clamp(2 * (W * Y - Z * X), -1.0, 1.0);
        double pitch = System.Math.Asin(sinp);
        double yaw = System.Math.Atan2(2 * (W * Z + X * Y), 1 - 2 * (Y * Y + Z * Z));
        return (roll, pitch, yaw);
    }

    /// <summary>Quaternion from an orthonormal rotation matrix given by its columns (body axes in world).</summary>
    public static Quat FromAxes(Vec3 xb, Vec3 yb, Vec3 zb)
    {
        double m00 = xb.X, m01 = yb.X, m02 = zb.X;
        double m10 = xb.Y, m11 = yb.Y, m12 = zb.Y;
        double m20 = xb.Z, m21 = yb.Z, m22 = zb.Z;
        double tr = m00 + m11 + m22;
        Quat q;
        if (tr > 0)
        {
            double s = System.Math.Sqrt(tr + 1.0) * 2;
            q = new Quat(0.25 * s, (m21 - m12) / s, (m02 - m20) / s, (m10 - m01) / s);
        }
        else if (m00 > m11 && m00 > m22)
        {
            double s = System.Math.Sqrt(1.0 + m00 - m11 - m22) * 2;
            q = new Quat((m21 - m12) / s, 0.25 * s, (m01 + m10) / s, (m02 + m20) / s);
        }
        else if (m11 > m22)
        {
            double s = System.Math.Sqrt(1.0 + m11 - m00 - m22) * 2;
            q = new Quat((m02 - m20) / s, (m01 + m10) / s, 0.25 * s, (m12 + m21) / s);
        }
        else
        {
            double s = System.Math.Sqrt(1.0 + m22 - m00 - m11) * 2;
            q = new Quat((m10 - m01) / s, (m02 + m20) / s, (m12 + m21) / s, 0.25 * s);
        }
        return q.Normalized();
    }

    /// <summary>Tilt angle between the body z axis and world up, radians.</summary>
    public double TiltAngle()
    {
        var zb = Rotate(Vec3.UnitZ);
        return System.Math.Acos(System.Math.Clamp(zb.Z, -1.0, 1.0));
    }
}
