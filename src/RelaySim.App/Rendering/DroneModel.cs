using System.Windows.Media;
using System.Windows.Media.Media3D;

namespace RelaySim.App.Rendering;

/// <summary>
/// Quadrotor model in metres, body frame (x forward, y left, z up), X configuration with
/// 0.25 m arms: body, arms, motors, spinning propellers, landing skids, navigation LEDs, the
/// relay payload and its 868 MHz antenna along the −z body axis (the axis the RF dipole model uses).
/// </summary>
public sealed class DroneModel
{
    public Model3DGroup Model { get; } = new();
    private readonly AxisAngleRotation3D[] _props = new AxisAngleRotation3D[4];
    private double _propAngle;

    public DroneModel()
    {
        var bodyMat = Textures.Solid(Color.FromRgb(46, 50, 58), specular: 40);
        var shellMat = Textures.Solid(Color.FromRgb(214, 218, 224), specular: 60);
        var armMat = Textures.Solid(Color.FromRgb(36, 38, 44), specular: 30);
        var motorMat = Textures.Solid(Color.FromRgb(120, 126, 136), specular: 80);

        var body = new MeshBuilderLite();
        body.AddBox(new Point3D(0, 0, 0), 0.10, 0.065, 0.032, bottom: true);
        body.AddBox(new Point3D(0.115, 0, -0.035), 0.022, 0.022, 0.022, bottom: true); // camera gimbal
        Model.Children.Add(body.ToModel(bodyMat));

        var shell = new MeshBuilderLite();
        shell.AddEllipsoid(new Point3D(0.0, 0, 0.032), 0.085, 0.03, 12, 4);
        Model.Children.Add(shell.ToModel(shellMat));

        var arms = new MeshBuilderLite();
        var motors = new MeshBuilderLite();
        double d = 0.25 / System.Math.Sqrt(2);
        var rotors = new[] { (d, -d), (-d, d), (d, d), (-d, -d) }; // FR, RL, FL, RR
        foreach (var (x, y) in rotors)
        {
            arms.AddCylinder(new Point3D(x * 0.25, y * 0.25, 0.0), new Point3D(x, y, 0.0), 0.011, 8);
            motors.AddCylinder(new Point3D(x, y, -0.012), new Point3D(x, y, 0.03), 0.022, 12);
        }
        // Landing skids
        foreach (double sy in new[] { -0.07, 0.07 })
        {
            arms.AddCylinder(new Point3D(0.05, sy * 0.7, -0.03), new Point3D(0.06, sy, -0.13), 0.006, 6);
            arms.AddCylinder(new Point3D(-0.05, sy * 0.7, -0.03), new Point3D(-0.06, sy, -0.13), 0.006, 6);
            arms.AddCylinder(new Point3D(-0.11, sy, -0.13), new Point3D(0.11, sy, -0.13), 0.007, 6);
        }
        Model.Children.Add(arms.ToModel(armMat));
        Model.Children.Add(motors.ToModel(motorMat));

        // Propellers: two blades + translucent motion disc, each rotor with its own spin transform.
        var bladeMat = Textures.Solid(Color.FromRgb(28, 30, 34));
        var discMat = Textures.Solid(Color.FromArgb(46, 200, 210, 220));
        for (int i = 0; i < 4; i++)
        {
            var (x, y) = rotors[i];
            var blade = new MeshBuilderLite();
            blade.AddBox(new Point3D(0, 0, 0), 0.115, 0.011, 0.002, bottom: true);
            var disc = new MeshBuilderLite();
            disc.AddDisc(new Point3D(0, 0, 0.001), 0.122, 28);
            var g = new Model3DGroup();
            g.Children.Add(blade.ToModel(bladeMat, bladeMat));
            g.Children.Add(disc.ToModel(discMat, discMat));
            _props[i] = new AxisAngleRotation3D(new Vector3D(0, 0, 1), i * 37);
            var tg = new Transform3DGroup();
            tg.Children.Add(new RotateTransform3D(_props[i]));
            tg.Children.Add(new TranslateTransform3D(x, y, 0.034));
            g.Transform = tg;
            Model.Children.Add(g);
        }

        // Navigation LEDs: green front, red rear (emissive so they read at distance).
        var green = Textures.Solid(Color.FromRgb(30, 120, 50), emissive: Color.FromRgb(40, 255, 90));
        var red = Textures.Solid(Color.FromRgb(120, 30, 30), emissive: Color.FromRgb(255, 50, 50));
        var front = new MeshBuilderLite(); var rear = new MeshBuilderLite();
        foreach (var (x, y) in rotors)
            (x > 0 ? front : rear).AddEllipsoid(new Point3D(x, y, -0.02), 0.012, 0.012, 8, 4);
        Model.Children.Add(front.ToModel(green));
        Model.Children.Add(rear.ToModel(red));

        // Relay payload (PCB + 2S pack housing) and antenna along −z.
        var payload = new MeshBuilderLite();
        payload.AddBox(new Point3D(0, 0, -0.065), 0.06, 0.04, 0.03, bottom: true);
        Model.Children.Add(payload.ToModel(Textures.Solid(Color.FromRgb(230, 170, 30), specular: 30)));
        var antenna = new MeshBuilderLite();
        antenna.AddCylinder(new Point3D(0.035, 0, -0.08), new Point3D(0.035, 0, -0.31), 0.006, 6);
        antenna.AddEllipsoid(new Point3D(0.035, 0, -0.31), 0.01, 0.01, 6, 4);
        Model.Children.Add(antenna.ToModel(Textures.Solid(Color.FromRgb(20, 20, 22))));
    }

    /// <summary>Visual propeller spin (diagonal pairs counter-rotate).</summary>
    public void Spin(double dtSeconds, bool motorsOn)
    {
        if (!motorsOn) return;
        _propAngle = (_propAngle + 1500 * dtSeconds) % 360;
        for (int i = 0; i < 4; i++) _props[i].Angle = (i < 2 ? _propAngle : -_propAngle) + i * 37;
    }
}
