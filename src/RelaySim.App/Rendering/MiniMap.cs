using System.Windows;
using System.Windows.Controls;
using System.Windows.Media;
using System.Windows.Shapes;
using RelaySim.Core.Math;
using RelaySim.Core.Rf;
using RelaySim.Core.Sim;
using RelaySim.Core.World;

namespace RelaySim.App.Rendering;

/// <summary>2D bird's-eye inset (north up) used beside the 3D and chase views: footprints, vehicles and their routes, links, drone.</summary>
public sealed class MiniMap
{
    private readonly Canvas _c;
    private readonly double _scale, _ox, _oy;
    private readonly Line[] _links = new Line[3];
    private readonly Polygon _drone;
    private readonly Ellipse _target;
    private readonly RotateTransform _droneRot = new();
    private readonly TranslateTransform _droneMove = new();
    private readonly (Ellipse Dot, TextBlock Label)[] _nodes = new (Ellipse, TextBlock)[2];
    private readonly Vec3[] _nodeAt = new Vec3[2];
    private readonly Polyline[] _routes = new Polyline[2];
    private readonly (Vec3[]? Route, int Next)[] _routeKey = new (Vec3[]?, int)[2];

    public MiniMap(Canvas canvas, CampusScene scene)
    {
        _c = canvas;
        // Frame the campus and the vehicles (they drive, so the whole area is shown).
        var pts = scene.Buildings.SelectMany(b => new[] { new Point(b.Bounds.Min.X, b.Bounds.Min.Y), new Point(b.Bounds.Max.X, b.Bounds.Max.Y) })
                       .Concat(new[] { scene.NodeA, scene.NodeB }.Select(v => new Point(v.X, v.Y))).ToList();
        double pad = 30;
        double minX = pts.Min(p => p.X) - pad, maxX = pts.Max(p => p.X) + pad, minY = pts.Min(p => p.Y) - pad, maxY = pts.Max(p => p.Y) + pad;
        _scale = System.Math.Min(_c.Width / (maxX - minX), _c.Height / (maxY - minY));
        _ox = (_c.Width - (maxX - minX) * _scale) / 2 - minX * _scale;
        _oy = (_c.Height - (maxY - minY) * _scale) / 2 + maxY * _scale;

        _c.Children.Add(new Rectangle { Width = _c.Width, Height = _c.Height, Fill = new SolidColorBrush(Color.FromRgb(38, 54, 40)), RadiusX = 3, RadiusY = 3 });
        var bFill = new SolidColorBrush(Color.FromRgb(170, 176, 186));
        foreach (var b in scene.Buildings)
            _c.Children.Add(new Polygon { Points = new PointCollection(CampusModelBuilder.Footprint(b).Select(Map)), Fill = bFill });

        for (int i = 0; i < 3; i++)
        {
            _links[i] = new Line { StrokeThickness = i == 0 ? 1.2 : 2, StrokeDashArray = i == 0 ? new DoubleCollection { 3, 2 } : null };
            _c.Children.Add(_links[i]);
        }
        _target = new Ellipse { Width = 9, Height = 9, Stroke = new SolidColorBrush(Color.FromRgb(248, 113, 113)), StrokeThickness = 1.5, Visibility = Visibility.Collapsed };
        _c.Children.Add(_target);
        for (int i = 0; i < 2; i++)
        {
            _routes[i] = new Polyline { StrokeThickness = 1.6, StrokeDashArray = new DoubleCollection { 2, 1.5 },
                                        Stroke = new SolidColorBrush(i == 0 ? Color.FromRgb(96, 165, 250) : Color.FromRgb(251, 146, 60)) };
            _c.Children.Add(_routes[i]);
        }
        _nodes[0] = Dot(Color.FromRgb(59, 130, 246), "A");
        _nodes[1] = Dot(Color.FromRgb(249, 115, 22), "B");
        PlaceNode(0, scene.NodeA);
        PlaceNode(1, scene.NodeB);

        _drone = new Polygon
        {
            Points = new PointCollection { new(7, 0), new(-5, -5), new(-2, 0), new(-5, 5) },
            Fill = Brushes.White, Stroke = new SolidColorBrush(Color.FromRgb(23, 27, 33)), StrokeThickness = 1,
            RenderTransform = new TransformGroup { Children = { _droneRot, _droneMove } },
        };
        _c.Children.Add(_drone);
    }

    private Point Map(Point p) => new(_ox + p.X * _scale, _oy - p.Y * _scale);
    private Point Map(Vec3 v) => Map(new Point(v.X, v.Y));

    private (Ellipse, TextBlock) Dot(Color c, string label)
    {
        var e = new Ellipse { Width = 9, Height = 9, Fill = new SolidColorBrush(c), Stroke = Brushes.White, StrokeThickness = 1 };
        var t = new TextBlock { Text = label, FontSize = 10, FontWeight = FontWeights.Bold, Foreground = new SolidColorBrush(c) };
        _c.Children.Add(e); _c.Children.Add(t);
        return (e, t);
    }

    private void PlaceNode(int i, Vec3 v)
    {
        _nodeAt[i] = v;
        var p = Map(v);
        Canvas.SetLeft(_nodes[i].Dot, p.X - 4.5); Canvas.SetTop(_nodes[i].Dot, p.Y - 4.5);
        Canvas.SetLeft(_nodes[i].Label, p.X + 5); Canvas.SetTop(_nodes[i].Label, p.Y - 14);
    }

    /// <summary>Updates drone pose, target and link lines. <paramref name="headingRad"/> is CCW from East.</summary>
    public void Update(Vec3 drone, double headingRad, Vec3? target, Vec3 nodeA, Vec3 nodeB, NodeSnapshot? routeA, NodeSnapshot? routeB, ChannelTable? ct)
    {
        if (nodeA != _nodeAt[0]) PlaceNode(0, nodeA);
        if (nodeB != _nodeAt[1]) PlaceNode(1, nodeB);
        UpdateRoute(0, routeA);
        UpdateRoute(1, routeB);
        var p = Map(drone);
        _droneMove.X = p.X; _droneMove.Y = p.Y;
        _droneRot.Angle = -headingRad * 180 / System.Math.PI;

        if (target is { } t)
        {
            var tp = Map(t);
            Canvas.SetLeft(_target, tp.X - 4.5); Canvas.SetTop(_target, tp.Y - 4.5);
            _target.Visibility = Visibility.Visible;
        }
        else _target.Visibility = Visibility.Collapsed;

        if (ct is null) return;
        SetLine(_links[0], Map(nodeA), Map(nodeB), ct.AB);
        SetLine(_links[1], Map(nodeA), p, ct.AR);
        SetLine(_links[2], p, Map(nodeB), ct.RB);
    }

    private void UpdateRoute(int i, NodeSnapshot? n)
    {
        var key = (n is { Moving: true } ? n.Route : null, n?.Next ?? 0);
        if (ReferenceEquals(key.Item1, _routeKey[i].Route) && key.Item2 == _routeKey[i].Next)
        {
            if (_routes[i].Points.Count > 0) _routes[i].Points[0] = Map(_nodeAt[i]); // follow the vehicle
            return;
        }
        _routeKey[i] = key;
        var pc = new PointCollection();
        if (key.Item1 is { } r)
        {
            pc.Add(Map(_nodeAt[i]));
            for (int k = n!.Next; k < r.Length; k++) pc.Add(Map(r[k]));
        }
        _routes[i].Points = pc;
    }

    private static void SetLine(Line l, Point a, Point b, ChannelLink link)
    {
        l.X1 = a.X; l.Y1 = a.Y; l.X2 = b.X; l.Y2 = b.Y;
        var c = SceneRenderer.MarginColor(link.MarginDb);
        if (l.Stroke is not SolidColorBrush sb || sb.Color != c) l.Stroke = new SolidColorBrush(c);
        l.Opacity = link.LineOfSight ? 1.0 : 0.65;
    }
}
