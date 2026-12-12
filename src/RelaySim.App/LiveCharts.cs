using OxyPlot;
using OxyPlot.Annotations;
using OxyPlot.Axes;
using OxyPlot.Legends;
using OxyPlot.Series;
using RelaySim.Core.Sim;

namespace RelaySim.App;

/// <summary>
/// Scrolling OxyPlot charts of the simulated RSSI: one chart per link (A↔B, A↔Relay, Relay↔B and
/// the end-to-end relay path), then all four together. Each chart shows the threshold levels as
/// dashed lines; their values are listed in the panel beside the charts. Position, attitude and wind are not charted; they are in flight.csv.
/// </summary>
public sealed class LiveCharts
{
    public const double WindowSeconds = 90;

    public PlotModel Ab { get; }
    public PlotModel Ar { get; }
    public PlotModel Rb { get; }
    public PlotModel Relay { get; }
    public PlotModel All { get; }

    private static readonly OxyColor AbColor = OxyColor.FromRgb(248, 113, 113);
    private static readonly OxyColor ArColor = OxyColor.FromRgb(96, 165, 250);
    private static readonly OxyColor RbColor = OxyColor.FromRgb(74, 222, 128);
    private static readonly OxyColor RelayColor = OxyColor.FromRgb(241, 245, 249);

    // Each link is drawn twice: in its own chart and in the combined one.
    private readonly (string Name, PlotModel Model, LineSeries Own, LineSeries InAll)[] _links;
    private readonly PlotModel[] _models;
    private double _lastChannelTime = -1;
    private double _sensitivity = -129.5, _launch = -119.5, _return = -114.5;

    public LiveCharts()
    {
        Ab = MakeModel(legend: false);
        Ar = MakeModel(legend: false);
        Rb = MakeModel(legend: false);
        Relay = MakeModel(legend: false);
        All = MakeModel(legend: true);
        All.Title = "Hepsi";
        _models = [Ab, Ar, Rb, Relay, All];
        // End-to-end through the relay: a store-and-forward chain is limited by its weaker hop.
        _links =
        [
            ("A↔B", Ab, Add(Ab, "A↔B", AbColor), Add(All, "A↔B", AbColor)),
            ("A↔Röle", Ar, Add(Ar, "A↔Röle", ArColor), Add(All, "A↔Röle", ArColor)),
            ("Röle↔B", Rb, Add(Rb, "Röle↔B", RbColor), Add(All, "Röle↔B", RbColor)),
            ("A→Röle→B", Relay, Add(Relay, "A→Röle→B", RelayColor), Add(All, "A→Röle→B (zayıf hop)", RelayColor)),
        ];
        _links[3].InAll.LineStyle = LineStyle.Dash;
        _links[3].InAll.StrokeThickness = 2.0;
        foreach (var l in _links) l.Model.Title = l.Name;
        SetThresholds(_sensitivity, _launch, _return);
    }

    /// <summary>
    /// Threshold levels in dBm: receiver sensitivity (below it there is no signal, margin 0 dB),
    /// the launch level (margin 10 dB: the direct link counts as weak, and the FR4 minimum for the
    /// relay links) and the return level (margin 15 dB, direct link only).
    /// </summary>
    public void SetThresholds(double sensitivityDbm, double launchDbm, double returnDbm)
    {
        (_sensitivity, _launch, _return) = (sensitivityDbm, launchDbm, returnDbm);
        var red = OxyColor.FromRgb(239, 68, 68); var yellow = OxyColor.FromRgb(250, 204, 21); var green = OxyColor.FromRgb(34, 197, 94);
        foreach (var m in _models)
        {
            m.Annotations.Clear();
            bool direct = m == Ab || m == All; // launch and return are decided on the direct link
            m.Annotations.Add(Level(sensitivityDbm, red));
            m.Annotations.Add(Level(launchDbm, yellow));
            if (direct) m.Annotations.Add(Level(returnDbm, green));
        }
    }

    // The values are written in the panel beside the charts; text on the lines would cover the curves.
    private static LineAnnotation Level(double dbm, OxyColor c) => new()
    {
        Type = LineAnnotationType.Horizontal, Y = dbm, Color = c, LineStyle = LineStyle.Dash, StrokeThickness = 1.2,
    };

    // Dark theme colours (match Themes/Dark.xaml).
    private static readonly OxyColor Fg = OxyColor.FromRgb(0xDC, 0xE2, 0xEA);
    private static readonly OxyColor Muted = OxyColor.FromRgb(0x8B, 0x95, 0xA5);
    private static readonly OxyColor Grid = OxyColor.FromRgb(0x2E, 0x35, 0x40);
    private static readonly OxyColor AxisLine = OxyColor.FromRgb(0x46, 0x50, 0x5E);

    private static PlotModel MakeModel(bool legend)
    {
        var m = new PlotModel
        {
            TitleFontSize = 11.5, TitleFontWeight = OxyPlot.FontWeights.Bold, TitleColor = Fg, TextColor = Muted,
            PlotAreaBorderColor = AxisLine, PlotAreaBorderThickness = new OxyThickness(1, 0, 0, 1),
            Background = OxyColors.Transparent, PlotMargins = new OxyThickness(44, 4, 10, 32),
        };
        foreach (var pos in new[] { AxisPosition.Bottom, AxisPosition.Left })
            m.Axes.Add(new LinearAxis
            {
                Position = pos, Title = pos == AxisPosition.Bottom ? "t (s)" : "dBm", FontSize = 10,
                MajorGridlineStyle = LineStyle.Solid, MajorGridlineColor = Grid, TicklineColor = AxisLine, AxislineColor = AxisLine,
                TextColor = Muted, TitleColor = Muted,
            });
        if (legend)
            m.Legends.Add(new Legend
            {
                LegendPosition = LegendPosition.TopRight, LegendFontSize = 9, LegendTextColor = Fg,
                LegendBackground = OxyColor.FromAColor(200, OxyColor.FromRgb(0x1D, 0x22, 0x2A)), LegendBorder = AxisLine,
            });
        return m;
    }

    private static LineSeries Add(PlotModel m, string title, OxyColor c)
    {
        var s = new LineSeries { Title = title, Color = c, StrokeThickness = 1.4 };
        m.Series.Add(s);
        return s;
    }

    public void Clear()
    {
        foreach (var l in _links) { l.Own.Points.Clear(); l.InAll.Points.Clear(); l.Model.Title = l.Name; }
        _lastChannelTime = -1;
        Invalidate(0);
    }

    public void Add(SimSnapshot s)
    {
        if (s.Channel is { } ct && ct.SimTime > _lastChannelTime)
        {
            _lastChannelTime = ct.SimTime;
            double[] v = [ct.AB.RssiDbm, ct.AR.RssiDbm, ct.RB.RssiDbm, System.Math.Min(ct.AR.RssiDbm, ct.RB.RssiDbm)];
            for (int i = 0; i < _links.Length; i++)
            {
                var p = new DataPoint(ct.SimTime, v[i]);
                _links[i].Own.Points.Add(p);
                _links[i].InAll.Points.Add(p);
            }
        }
        double min = s.SimTime - WindowSeconds;
        foreach (var m in _models)
            foreach (var series in m.Series.OfType<LineSeries>())
            {
                int n = 0;
                while (n < series.Points.Count && series.Points[n].X < min) n++;
                if (n > 0) series.Points.RemoveRange(0, n);
            }
    }

    public void Invalidate(double t)
    {
        // Current value in the title of each single-link chart.
        foreach (var l in _links)
            l.Model.Title = l.Own.Points.Count > 0
                ? $"{l.Name} · {l.Own.Points[^1].Y.ToString("F1", System.Globalization.CultureInfo.InvariantCulture)} dBm"
                : l.Name;
        foreach (var m in _models)
        {
            var x = m.Axes[0];
            x.Minimum = System.Math.Max(0, t - WindowSeconds);
            x.Maximum = System.Math.Max(10, t);
            // Keep the threshold lines in view whatever the signal level is.
            double lo = _sensitivity, hi = _return;
            foreach (var series in m.Series.OfType<LineSeries>())
                foreach (var p in series.Points)
                {
                    if (p.Y < lo) lo = p.Y;
                    if (p.Y > hi) hi = p.Y;
                }
            var y = m.Axes[1];
            y.Minimum = System.Math.Floor((lo - 6) / 10) * 10;
            y.Maximum = System.Math.Ceiling((hi + 6) / 10) * 10;
            m.InvalidatePlot(true);
        }
    }
}
