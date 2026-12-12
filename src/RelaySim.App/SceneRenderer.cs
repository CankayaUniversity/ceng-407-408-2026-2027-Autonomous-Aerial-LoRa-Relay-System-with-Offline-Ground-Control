using System.Windows;
using System.Windows.Media;
using System.Windows.Media.Media3D;
using HelixToolkit.Wpf;
using RelaySim.App.Rendering;
using RelaySim.Core.Math;
using RelaySim.Core.Rf;
using RelaySim.Core.Sim;
using RelaySim.Core.World;

namespace RelaySim.App;

/// <summary>
/// Builds and updates the Helix Toolkit 3D scene: textured campus, nodes, UAV with spinning
/// propellers and ground shadow, glowing links coloured by margin, target and trail.
/// </summary>
public sealed class SceneRenderer
{
    private readonly HelixViewport3D _vp;
    private CampusScene _scene = null!;
    private readonly DroneModel _droneModel = new();
    private readonly ModelVisual3D _drone = new();
    private readonly ModelVisual3D _shadow = new();
    private readonly Material[] _shadowMats = new Material[8];
    private int _shadowLevel = -1;

    private readonly SphereVisual3D _targetMarker = new() { Radius = 1.3, ThetaDiv = 16, PhiDiv = 10 };
    private readonly PipeVisual3D _targetPole = new() { Diameter = 0.35, ThetaDiv = 8 };
    private readonly PipeVisual3D _targetRing = new() { Diameter = 13, InnerDiameter = 11, ThetaDiv = 40 };
    private readonly SphereVisual3D _waypointMarker = new() { Radius = 1.2, ThetaDiv = 12, PhiDiv = 8 };
    private readonly PipeVisual3D[] _links = [new() { ThetaDiv = 10 }, new() { ThetaDiv = 10 }, new() { ThetaDiv = 10 }];
    private readonly PipeVisual3D[] _halos = [new() { ThetaDiv = 10 }, new() { ThetaDiv = 10 }, new() { ThetaDiv = 10 }];
    private readonly TubeVisual3D _trail = new() { Diameter = 0.5, ThetaDiv = 6 };
    private readonly Point3DCollection _trailPoints = new();
    private readonly SphereVisual3D _accessibleHighlight = new() { Radius = 3.5 };
    private readonly Dictionary<Color, (Material Core, Material Halo)> _linkMats = new();
    private Vec3 _lastTrail = new(double.NaN, 0, 0);
    private bool _targetVisible;
    private bool _hideTargetBall;   // chase view: the target sphere/pole/waypoint would sit on top of the drone

    /// <summary>Node vehicle: van model (rebuilt/re-posed when the node moves) plus its label.</summary>
    private sealed class NodeVisual(ModelVisual3D model, BillboardTextVisual3D label, Color color)
    {
        public ModelVisual3D Model { get; } = model;
        public BillboardTextVisual3D Label { get; } = label;
        public Color Color { get; } = color;
        public Vec3 At { get; set; } = new(double.NaN, 0, 0);
        public Vec3 Facing { get; set; }
    }
    private NodeVisual? _nodeA, _nodeB;
    public static readonly Color NodeAColor = Color.FromRgb(37, 99, 235), NodeBColor = Color.FromRgb(234, 108, 10);

    // Route arrows (where each vehicle is driving) and the arrow being dragged by the operator.
    private readonly ModelVisual3D _routeA = new(), _routeB = new(), _dragArrow = new();
    private Material? _routeMatA, _routeMatB, _dragOk, _dragBad;
    private double _routeWidth = 1.8;
    private (Vec3[]? Route, int Next, Vec3 From) _routeAKey, _routeBKey;

    /// <summary>Visual scale of the UAV and thickness of links/trail; set per camera view.</summary>
    public double DroneScale { get; private set; } = 11;
    private double _linkScale = 1;
    private bool _haloOn = true;

    public Point3D DronePosition { get; private set; }

    public SceneRenderer(HelixViewport3D viewport) => _vp = viewport;

    public static Point3D P(Vec3 v) => new(v.X, v.Y, v.Z);

    public void Build(CampusScene scene)
    {
        _scene = scene;
        double z0 = scene.Terrain.FlatHeight;

        // Lights: warm sun from the south-west, cool fill, ambient sky.
        var lights = new Model3DGroup();
        lights.Children.Add(new AmbientLight(Color.FromRgb(92, 98, 108)));
        lights.Children.Add(new DirectionalLight(Color.FromRgb(255, 246, 228), new Vector3D(0.45, 0.6, -0.66)));
        lights.Children.Add(new DirectionalLight(Color.FromRgb(70, 82, 100), new Vector3D(-0.5, -0.4, -0.35)));
        _vp.Children.Add(new ModelVisual3D { Content = lights });

        _vp.Children.Add(new ModelVisual3D { Content = CampusModelBuilder.Build(scene) });

        // Unnamed OSM structures stay unlabelled to keep the view readable.
        foreach (var b in scene.Buildings.Where(b => !b.Name.StartsWith("İsimsiz", StringComparison.Ordinal)))
            _vp.Children.Add(Label($"{ShortName(b.Name)} ({(b.HeightEstimated ? "~" : "")}{b.HeightAboveGround:F0} m)", new Point3D(b.Center.X, b.Center.Y, b.TopZ + 5),
                                   Color.FromArgb(215, 30, 35, 43), Colors.White, 11));

        _nodeA = AddNode(scene.NodeA, "Node A (komuta)", NodeAColor);
        _nodeB = AddNode(scene.NodeB, "Node B (saha)", NodeBColor);

        var apMat = Textures.Solid(Color.FromRgb(147, 51, 234), emissive: Color.FromRgb(110, 40, 180));
        foreach (var ap in scene.AccessiblePoints)
        {
            var m = new MeshBuilderLite();
            m.AddEllipsoid(P(ap.Position), 1.3, 1.3, 12, 8);
            _vp.Children.Add(new ModelVisual3D { Content = m.ToModel(apMat) });
            _vp.Children.Add(Label(ap.Name, P(ap.Position + new Vec3(0, 0, 4)), Color.FromArgb(200, 88, 28, 135), Colors.White, 10));
        }

        _drone.Content = _droneModel.Model;
        _vp.Children.Add(_drone);

        // Transparent items last so they blend over the opaque scene.
        for (int i = 0; i < 8; i++)
        {
            var mat = new DiffuseMaterial(new SolidColorBrush(Color.FromArgb((byte)(110 - i * 12), 10, 14, 10)));
            mat.Freeze();
            _shadowMats[i] = mat;
        }
        _vp.Children.Add(_shadow);
        _trail.Fill = new SolidColorBrush(Color.FromArgb(140, 147, 197, 253));
        _vp.Children.Add(_trail);
        _routeMatA = Textures.Solid(Color.FromArgb(175, 96, 165, 250), emissive: Color.FromArgb(150, 37, 99, 235));
        _routeMatB = Textures.Solid(Color.FromArgb(215, 234, 88, 12), emissive: Color.FromArgb(170, 194, 65, 12));
        _dragOk = Textures.Solid(Color.FromArgb(200, 255, 255, 255), emissive: Color.FromArgb(160, 220, 230, 255));
        _dragBad = Textures.Solid(Color.FromArgb(200, 239, 68, 68), emissive: Color.FromArgb(160, 239, 68, 68));
        _vp.Children.Add(_routeA); _vp.Children.Add(_routeB); _vp.Children.Add(_dragArrow);
        foreach (var l in _links) _vp.Children.Add(l);
        foreach (var l in _halos) _vp.Children.Add(l);

        _targetMarker.Material = Textures.Solid(Color.FromArgb(110, 239, 68, 68), emissive: Color.FromArgb(90, 200, 30, 30));
        _targetPole.Fill = new SolidColorBrush(Color.FromArgb(130, 239, 68, 68));
        _targetRing.Material = Textures.Solid(Color.FromArgb(200, 239, 68, 68), emissive: Color.FromArgb(160, 239, 68, 68));
        _waypointMarker.Fill = new SolidColorBrush(Color.FromArgb(140, 251, 191, 36));
        _accessibleHighlight.Fill = new SolidColorBrush(Color.FromArgb(90, 168, 85, 247));
        ApplyView(ViewMode.Orbit);
        UpdateNodes(scene.NodeA, scene.HeadingA, scene.NodeB, scene.HeadingB);
    }

    private static BillboardTextVisual3D Label(string text, Point3D at, Color background, Color foreground, double size) => new()
    {
        Text = text, Position = at, FontSize = size, Foreground = new SolidColorBrush(foreground),
        Background = new SolidColorBrush(background), Padding = new Thickness(5, 2, 5, 2),
        BorderBrush = new SolidColorBrush(Color.FromArgb(90, 255, 255, 255)), BorderThickness = new Thickness(1),
    };

    /// <summary>"L Blok (Mühendislik Fakültesi)" → "L Blok"; long names are shortened for labels.</summary>
    private static string ShortName(string name)
    {
        int i = name.IndexOf(" (", StringComparison.Ordinal);
        string n = i > 0 ? name[..i] : name;
        n = n.Replace("Çankaya Üniversitesi ", "");
        return n.Length > 28 ? n[..27] + "…" : n;
    }

    private NodeVisual AddNode(Vec3 p, string label, Color color)
    {
        var model = new ModelVisual3D();
        _vp.Children.Add(model);
        var lbl = Label(label, P(p + new Vec3(0, 0, 7)), color, Colors.White, 12);
        lbl.FontWeight = FontWeights.SemiBold;
        _vp.Children.Add(lbl);
        var nv = new NodeVisual(model, lbl, color);
        return nv;
    }

    /// <summary>
    /// Van in its own frame (x forward, y left, z up, origin on the ground at the vehicle centre):
    /// body in the node colour, glazing, wheels, the UAV landing pad on the rear roof (where
    /// <see cref="CampusScene.Home"/> is) and the LoRa whip antenna at the front with its tip at
    /// the node's antenna height used by the RF model. A ground ring marks it from far away.
    /// </summary>
    private Model3DGroup BuildVehicle(Color color, double antennaAgl)
    {
        double roof = _scene.VehicleRoofM;
        var body = new MeshBuilderLite();
        body.AddBox(new Point3D(-0.2, 0, (0.35 + roof - 0.15) / 2), 2.3, 1.0, (roof - 0.15 - 0.35) / 2);
        body.AddBox(new Point3D(2.45, 0, 0.85), 0.35, 0.95, 0.5);
        var glass = new MeshBuilderLite();
        glass.AddBox(new Point3D(2.115, 0, 1.6), 0.02, 0.9, 0.25);
        foreach (double y in new[] { -1.005, 1.005 }) glass.AddBox(new Point3D(0.9, y, 1.6), 0.95, 0.01, 0.22);
        var wheels = new MeshBuilderLite();
        foreach (double x in new[] { -1.6, 1.6 })
            foreach (double y in new[] { -0.92, 0.92 })
                wheels.AddCylinder(new Point3D(x, y - 0.14, 0.38), new Point3D(x, y + 0.14, 0.38), 0.38, 12);
        var pad = new MeshBuilderLite();
        pad.AddBox(new Point3D(-1.3, 0, roof - 0.075), 0.8, 0.8, 0.075);
        var mast = new MeshBuilderLite();
        mast.AddCylinder(new Point3D(1.6, 0, roof - 0.15), new Point3D(1.6, 0, System.Math.Max(antennaAgl, roof + 0.3)), 0.02, 6);
        var tip = new MeshBuilderLite();
        tip.AddEllipsoid(new Point3D(1.6, 0, System.Math.Max(antennaAgl, roof + 0.3)), 0.2, 0.2, 10, 6);
        var ring = new MeshBuilderLite();
        ring.AddRing(new Point3D(0, 0, 0.07), 6.0, 7.0, 48);

        var g = new Model3DGroup();
        g.Children.Add(body.ToModel(Textures.Solid(color, specular: 40)));
        g.Children.Add(glass.ToModel(Textures.Solid(Color.FromRgb(30, 40, 52), specular: 80)));
        g.Children.Add(wheels.ToModel(Textures.Solid(Color.FromRgb(24, 24, 26))));
        g.Children.Add(pad.ToModel(Textures.Solid(Color.FromRgb(70, 74, 80))));
        g.Children.Add(mast.ToModel(Textures.Solid(Color.FromRgb(20, 20, 22))));
        g.Children.Add(tip.ToModel(Textures.Solid(color, emissive: color)));
        g.Children.Add(ring.ToModel(Textures.Solid(Color.FromArgb(150, color.R, color.G, color.B), emissive: Color.FromArgb(110, color.R, color.G, color.B))));
        return g;
    }

    /// <summary>Re-poses the vehicles (interpolated positions and headings; they drive or were moved by the UI/GCS).</summary>
    public void UpdateNodes(Vec3 a, Vec3 headingA, Vec3 b, Vec3 headingB)
    {
        foreach (var (nv, p, f) in new[] { (_nodeA, a, headingA), (_nodeB, b, headingB) })
        {
            if (nv is null || (nv.At == p && nv.Facing == f)) continue;
            double ground = _scene.Terrain.HeightAt(p.X, p.Y);
            if (nv.At.Z - _scene.Terrain.HeightAt(nv.At.X, nv.At.Y) != p.Z - ground || double.IsNaN(nv.At.X))
                nv.Model.Content = BuildVehicle(nv.Color, p.Z - ground);
            nv.At = p; nv.Facing = f;
            var tg = new Transform3DGroup();
            tg.Children.Add(new RotateTransform3D(new AxisAngleRotation3D(new Vector3D(0, 0, 1), System.Math.Atan2(f.Y, f.X) * 180 / System.Math.PI)));
            tg.Children.Add(new TranslateTransform3D(p.X, p.Y, ground));
            nv.Model.Transform = tg;
            nv.Label.Position = P(p with { Z = ground } + new Vec3(0, 0, 7));
        }
    }

    /// <summary>Per-view sizes: big drone and thick links when far away, near-real size in the chase view.</summary>
    public void ApplyView(ViewMode mode)
    {
        (DroneScale, _linkScale, _routeWidth) = mode switch
        {
            ViewMode.TopDown => (34.0, 3.0, 4.5),
            ViewMode.Chase => (2.4, 0.2, 0.9),
            _ => (16.0, 1.0, 1.8),
        };
        _routeAKey = _routeBKey = (null, 0, default); // rebuild arrows at the new width
        _haloOn = mode != ViewMode.Chase;   // a halo next to the chase camera would cover the drone
        bool hide = mode == ViewMode.Chase;
        if (hide != _hideTargetBall && _targetVisible)
        {
            foreach (var v in new Visual3D[] { _targetPole, _targetMarker, _waypointMarker })
                if (hide) _vp.Children.Remove(v); else _vp.Children.Add(v);
        }
        _hideTargetBall = hide;
        // The trail runs back towards the chase camera; hide it there.
        _trail.Diameter = mode == ViewMode.Chase ? 0.001 : 0.5 * _linkScale;
        _shadowLevel = -1;
        var sm = new MeshBuilderLite();
        sm.AddDisc(new Point3D(0, 0, 0), 0.24, 24);
        _shadow.Content = new GeometryModel3D(sm.ToMesh(), _shadowMats[0]);
    }

    /// <summary>Draws the UAV at the given (interpolated) pose.</summary>
    public void UpdateDrone(Point3D pos, Quaternion attitude, double dt, bool motorsOn)
    {
        var m = Matrix3D.Identity;
        m.Scale(new Vector3D(DroneScale, DroneScale, DroneScale));
        m.Rotate(attitude);
        m.Translate(new Vector3D(pos.X, pos.Y, pos.Z));
        _drone.Transform = new MatrixTransform3D(m);
        DronePosition = pos;
        double ground = _scene.Terrain.HeightAt(pos.X, pos.Y);
        _droneModel.Spin(dt, motorsOn || pos.Z > ground + 0.2);

        // Fake ground shadow: fades and widens with altitude.
        double agl = System.Math.Max(0, pos.Z - ground);
        int level = System.Math.Clamp((int)(agl / 8), 0, 7);
        if (level != _shadowLevel && _shadow.Content is GeometryModel3D gm)
        {
            _shadowLevel = level;
            gm.Material = _shadowMats[level];
        }
        double r = DroneScale * (1 + agl * 0.01);
        var sh = Matrix3D.Identity;
        sh.Scale(new Vector3D(r, r, 1));
        sh.Translate(new Vector3D(pos.X, pos.Y, ground + 0.08));
        _shadow.Transform = new MatrixTransform3D(sh);
    }

    public void UpdateTarget(SimSnapshot snap, Vec3 waypoint)
    {
        if (snap.HasTarget && !_targetVisible)
        {
            _vp.Children.Add(_targetRing);
            if (!_hideTargetBall) { _vp.Children.Add(_targetPole); _vp.Children.Add(_targetMarker); _vp.Children.Add(_waypointMarker); }
            _targetVisible = true;
        }
        else if (!snap.HasTarget && _targetVisible)
        {
            _vp.Children.Remove(_targetRing); _vp.Children.Remove(_targetPole); _vp.Children.Remove(_targetMarker); _vp.Children.Remove(_waypointMarker);
            _targetVisible = false;
        }
        if (!snap.HasTarget) return;
        var t = P(snap.Target);
        if (_targetMarker.Center != t)
        {
            double z0 = _scene.Terrain.HeightAt(t.X, t.Y);
            _targetMarker.Center = t;
            _targetPole.Point1 = new Point3D(t.X, t.Y, z0);
            _targetPole.Point2 = t;
            _targetRing.Point1 = new Point3D(t.X, t.Y, z0 + 0.05);
            _targetRing.Point2 = new Point3D(t.X, t.Y, z0 + 0.25);
        }
        var w = P(waypoint);
        if (_waypointMarker.Center != w) _waypointMarker.Center = w;
    }

    public void UpdateLinks(Vec3 nodeA, Vec3 headingA, Vec3 nodeB, Vec3 headingB, Vec3 relay, ChannelTable? ct)
    {
        if (ct is null) return;
        // Links start at the vehicles' antenna tips (the node positions used by the RF model).
        var a = AntennaTip(nodeA, headingA); var b = AntennaTip(nodeB, headingB);
        SetLink(0, a, b, ct.AB);
        SetLink(1, a, relay, ct.AR);
        SetLink(2, relay, b, ct.RB);
    }

    /// <summary>Draws the remaining route of each moving vehicle as a flat arrow on the ground (from the drawn vehicle position).</summary>
    public void UpdateRoutes(NodeSnapshot? a, Vec3 drawnA, NodeSnapshot? b, Vec3 drawnB)
    {
        UpdateRoute(_routeA, ref _routeAKey, a, drawnA, _routeMatA!);
        UpdateRoute(_routeB, ref _routeBKey, b, drawnB, _routeMatB!);
    }

    private void UpdateRoute(ModelVisual3D visual, ref (Vec3[]? Route, int Next, Vec3 From) key, NodeSnapshot? n, Vec3 drawn, Material mat)
    {
        if (n is null || !n.Moving)
        {
            if (key.Route is not null) { visual.Content = null; key = (null, 0, default); }
            return;
        }
        // Rebuild only when the vehicle moved a visible amount (or the route changed).
        if (ReferenceEquals(key.Route, n.Route) && key.Next == n.Next && Vec3.Distance(key.From, drawn) < 0.25 * _routeWidth) return;
        key = (n.Route, n.Next, drawn);
        var pts = new List<Vec3> { drawn };
        for (int i = n.Next; i < n.Route.Length; i++) pts.Add(n.Route[i]);
        visual.Content = ArrowModel(pts, _routeWidth, mat);
    }

    /// <summary>Operator dragging a destination arrow from a vehicle (null = hide). Red when the end point is not drivable.</summary>
    public void SetDragArrow(Vec3? from, Vec3? to, bool valid)
    {
        if (from is not { } f || to is not { } t || Vec3.Distance(new Vec3(f.X, f.Y, 0), new Vec3(t.X, t.Y, 0)) < 1) { _dragArrow.Content = null; return; }
        _dragArrow.Content = ArrowModel([f, t], _routeWidth * 1.15, valid ? _dragOk! : _dragBad!);
    }

    /// <summary>Flat ribbon along the polyline (just above the ground) with an arrow head at the end.</summary>
    private GeometryModel3D? ArrowModel(IReadOnlyList<Vec3> pts, double width, Material mat)
    {
        var m = new MeshBuilderLite();
        double hw = width / 2, head = width * 3.2;
        Point3D G(double x, double y) => new(x, y, _scene.Terrain.HeightAt(x, y) + 0.3);
        // Split long legs so the flat ribbon follows the low-poly ground instead of cutting through hills.
        var fine = new List<Vec3> { pts[0] };
        for (int i = 0; i + 1 < pts.Count; i++)
        {
            var p0 = pts[i]; var p1 = pts[i + 1];
            double l = System.Math.Sqrt((p1.X - p0.X) * (p1.X - p0.X) + (p1.Y - p0.Y) * (p1.Y - p0.Y));
            int k = _scene.Terrain.Heights is null ? 1 : System.Math.Max(1, (int)System.Math.Ceiling(l / 5));
            for (int s = 1; s <= k; s++) fine.Add(p0 + (p1 - p0) * (s / (double)k));
        }
        pts = fine;
        for (int i = 0; i + 1 < pts.Count; i++)
        {
            var p = pts[i]; var q = pts[i + 1];
            double dx = q.X - p.X, dy = q.Y - p.Y, len = System.Math.Sqrt(dx * dx + dy * dy);
            if (len < 1e-6) continue;
            double ux = dx / len, uy = dy / len, nx = -uy * hw, ny = ux * hw;
            bool last = i + 2 == pts.Count;
            double end = last ? System.Math.Max(len - head, 0) : len;
            var qx = p.X + ux * end; var qy = p.Y + uy * end;
            if (end > 0) m.AddQuad(G(p.X + nx, p.Y + ny), G(p.X - nx, p.Y - ny), G(qx - nx, qy - ny), G(qx + nx, qy + ny));
            if (!last) m.AddDisc(G(q.X, q.Y), hw, 12);
            else
            {
                double hx = -uy * hw * 2.4, hy = ux * hw * 2.4;
                var tip = G(q.X, q.Y);
                m.AddQuad(G(qx + hx, qy + hy), G(qx - hx, qy - hy), tip, tip);
            }
        }
        // End marker: ring around the destination.
        var d = pts[^1];
        m.AddRing(G(d.X, d.Y), width * 2.2, width * 2.9, 28);
        return m.ToModel(mat, mat);
    }

    /// <summary>Drawn antenna tip: 1.6 m forward of the node centre (where the whip is), at the node height.</summary>
    private Vec3 AntennaTip(Vec3 node, Vec3 facing) =>
        new(node.X + facing.X * 1.6, node.Y + facing.Y * 1.6, System.Math.Max(node.Z, _scene.Terrain.HeightAt(node.X, node.Y) + _scene.VehicleRoofM + 0.3));

    private void SetLink(int i, Vec3 a, Vec3 b, ChannelLink l)
    {
        var p1 = P(a); var p2 = P(b);
        var core = _links[i]; var halo = _halos[i];
        if (core.Point1 != p1) { core.Point1 = p1; halo.Point1 = p1; }
        if (core.Point2 != p2) { core.Point2 = p2; halo.Point2 = p2; }
        double dia = (l.LineOfSight ? 0.7 : 0.28) * _linkScale;
        double hd = l.LineOfSight && _haloOn ? 2.4 * _linkScale : 0.001;
        if (core.Diameter != dia) core.Diameter = dia;
        if (halo.Diameter != hd) halo.Diameter = hd;
        var c = MarginColor(l.MarginDb);
        if (!_linkMats.TryGetValue(c, out var mats))
        {
            mats = (Textures.Solid(c, emissive: Color.FromArgb(255, (byte)(c.R * 0.45), (byte)(c.G * 0.45), (byte)(c.B * 0.45))),
                    Textures.Solid(Color.FromArgb(28, c.R, c.G, c.B), emissive: Color.FromArgb(70, c.R, c.G, c.B)));
            _linkMats[c] = mats;
        }
        if (core.Material != mats.Core) core.Material = mats.Core;
        if (halo.Material != mats.Halo) halo.Material = mats.Halo;
    }

    /// <summary>
    /// Link colour by link margin: green = margin ≥ 10 dB, yellow = 0–10 dB, red = below 0 dB (no signal).
    /// The Fresnel state (clear / partial / blocked) is shown as text in the channel rows, not as colour.
    /// </summary>
    public static Color MarginColor(double marginDb) =>
        marginDb >= 10 ? Color.FromRgb(34, 197, 94)
        : marginDb >= 0 ? Color.FromRgb(250, 204, 21)
        : Color.FromRgb(239, 68, 68);

    /// <summary>Adds a trail point when the UAV moved more than 1 m (called at a low rate).</summary>
    public void UpdateTrail(Vec3 p)
    {
        if (!double.IsNaN(_lastTrail.X) && Vec3.Distance(p, _lastTrail) < 1.0) return;
        _lastTrail = p;
        _trailPoints.Add(P(p));
        if (_trailPoints.Count > 2000) _trailPoints.RemoveAt(0);
        if (_trailPoints.Count >= 2) _trail.Path = new Point3DCollection(_trailPoints);
    }

    public void ClearTrail()
    {
        _trailPoints.Clear();
        _trail.Path = new Point3DCollection();
        _lastTrail = new Vec3(double.NaN, 0, 0);
    }

    public void HighlightAccessible(Vec3? p)
    {
        _vp.Children.Remove(_accessibleHighlight);
        if (p is { } v)
        {
            _accessibleHighlight.Center = P(v);
            _vp.Children.Add(_accessibleHighlight);
        }
    }
}
