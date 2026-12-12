using System.Windows.Media.Media3D;
using HelixToolkit.Wpf;
using RelaySim.Core.Math;
using RelaySim.Core.World;

namespace RelaySim.App.Rendering;

public enum ViewMode { Orbit, TopDown, Chase }

/// <summary>
/// The three demo cameras:
/// <list type="bullet">
/// <item>Orbit: free perspective camera (Helix mouse controls), optional drone follow.</item>
/// <item>TopDown: orthographic bird's-eye view, north up, pan/zoom only.</item>
/// <item>Chase: third-person camera behind the drone along its direction of travel, smoothed.</item>
/// </list>
/// </summary>
public sealed class CameraRig
{
    private readonly HelixViewport3D _vp;
    private readonly CampusScene _scene;
    private Vector3D _heading = new(1, 0, 0);
    private Point3D _chaseCam;
    private bool _chaseInit;
    private Point3D _lastDrone;
    private bool _hasLastDrone;

    public ViewMode Mode { get; private set; } = ViewMode.Orbit;
    /// <summary>Chase camera distance behind the drone, m (mouse wheel).</summary>
    public double ChaseDistance { get; set; } = 10;
    public Vector3D Heading => _heading;

    public CameraRig(HelixViewport3D vp, CampusScene scene) { _vp = vp; _scene = scene; }

    public void SetMode(ViewMode mode, Point3D drone, Vector3D initialHeading)
    {
        Mode = mode;
        bool orbit = mode == ViewMode.Orbit, top = mode == ViewMode.TopDown;
        _vp.IsRotationEnabled = orbit;
        _vp.IsPanEnabled = !(mode == ViewMode.Chase);
        _vp.IsZoomEnabled = !(mode == ViewMode.Chase);
        _vp.ShowViewCube = orbit;
        _vp.ShowCoordinateSystem = !top;
        if (initialHeading.LengthSquared > 1e-6) { _heading = initialHeading; _heading.Z = 0; _heading.Normalize(); }
        _chaseInit = false;
        Reset(drone);
    }

    /// <summary>Points the orbit and top views frame (vehicles and where they are driving); defaults to the two nodes.</summary>
    public Func<IReadOnlyList<Vec3>>? FramePoints { get; set; }

    public void Reset(Point3D drone)
    {
        var pts = FramePoints?.Invoke() is { Count: > 0 } fp ? fp : [_scene.NodeA, _scene.NodeB];
        double minX = pts.Min(p => p.X), maxX = pts.Max(p => p.X), minY = pts.Min(p => p.Y), maxY = pts.Max(p => p.Y);
        var mid = new Vec3((minX + maxX) / 2, (minY + maxY) / 2, 0);
        double span = System.Math.Max(System.Math.Sqrt((maxX - minX) * (maxX - minX) + (maxY - minY) * (maxY - minY)), 200);
        switch (Mode)
        {
            case ViewMode.Orbit:
            {
                var offset = new Vector3D(-0.22 * span, -0.72 * span, 0.34 * span);
                var target = new Point3D(mid.X, mid.Y, 0);
                _vp.Camera = new PerspectiveCamera
                {
                    Position = target + offset, LookDirection = -offset, UpDirection = new Vector3D(0, 0, 1),
                    FieldOfView = 48, NearPlaneDistance = 0.5, FarPlaneDistance = 20000,
                };
                break;
            }
            case ViewMode.TopDown:
                _vp.Camera = new OrthographicCamera
                {
                    Position = new Point3D(mid.X, mid.Y, 3000), LookDirection = new Vector3D(0, 0, -3000), UpDirection = new Vector3D(0, 1, 0),
                    Width = span * 1.45, NearPlaneDistance = 1, FarPlaneDistance = 10000,
                };
                break;
            case ViewMode.Chase:
                _vp.Camera = new PerspectiveCamera { FieldOfView = 62, NearPlaneDistance = 0.1, FarPlaneDistance = 20000, UpDirection = new Vector3D(0, 0, 1) };
                _chaseInit = false;
                Update(drone, default, 0, false);
                break;
        }
        _lastDrone = drone; _hasLastDrone = true;
    }

    /// <summary>Per-frame camera update. <paramref name="velocity"/> is the drone's world velocity.</summary>
    public void Update(Point3D drone, Vector3D velocity, double dt, bool follow)
    {
        dt = System.Math.Clamp(dt, 0, 0.1);
        var delta = _hasLastDrone ? drone - _lastDrone : default;
        _lastDrone = drone; _hasLastDrone = true;

        switch (Mode)
        {
            case ViewMode.Orbit:
                if (follow && _vp.Camera is ProjectionCamera pc && delta.LengthSquared > 0) pc.Position += delta;
                break;

            case ViewMode.TopDown:
                if (follow && _vp.Camera is ProjectionCamera tc)
                    tc.Position = new Point3D(drone.X, drone.Y, tc.Position.Z);
                break;

            case ViewMode.Chase:
            {
                if (_vp.Camera is not PerspectiveCamera cam) return;
                var vh = new Vector3D(velocity.X, velocity.Y, 0);
                if (vh.Length > 1.2)
                {
                    vh.Normalize();
                    double k = 1 - System.Math.Exp(-dt / 0.7);
                    var h = _heading + (vh - _heading) * k;
                    if (h.LengthSquared > 1e-6) { h.Normalize(); _heading = h; }
                }
                double d = ChaseDistance;
                var desired = drone - _heading * d + new Vector3D(0, 0, d * 0.36);
                if (!_chaseInit) { _chaseCam = desired; _chaseInit = true; }
                else _chaseCam += (desired - _chaseCam) * (1 - System.Math.Exp(-dt / 0.2));

                // Keep the camera above ground and out of buildings.
                double ground = _scene.Terrain.HeightAt(_chaseCam.X, _chaseCam.Y) + 1.5;
                if (_chaseCam.Z < ground) _chaseCam.Z = ground;
                var cv = new Vec3(_chaseCam.X, _chaseCam.Y, _chaseCam.Z);
                foreach (var b in _scene.Buildings)
                    if (b.Contains(cv)) _chaseCam.Z = b.TopZ + 2.5;

                var look = drone + _heading * (d * 0.25) + new Vector3D(0, 0, 0.6);
                cam.Position = _chaseCam;
                cam.LookDirection = look - _chaseCam;
                cam.UpDirection = new Vector3D(0, 0, 1);
                break;
            }
        }
    }

    /// <summary>Metres per screen pixel in the top-down view (for the scale bar), else NaN.</summary>
    public double MetersPerPixel =>
        Mode == ViewMode.TopDown && _vp.Camera is OrthographicCamera oc && _vp.ActualWidth > 0 ? oc.Width / _vp.ActualWidth : double.NaN;
}
