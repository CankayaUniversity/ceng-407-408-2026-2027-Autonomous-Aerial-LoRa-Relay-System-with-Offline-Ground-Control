using System.Windows;
using System.Windows.Media;
using System.Windows.Media.Imaging;
using System.Windows.Media.Media3D;

namespace RelaySim.App.Rendering;

/// <summary>
/// Procedurally generated textures (no image files, nothing downloaded): grass, paving, roof
/// gravel, building facades with window bays. All are tiled in world units by using
/// absolute texture coordinates (1.0 = one tile).
/// </summary>
public static class Textures
{
    /// <summary>One facade tile = one window bay this wide (m) and one floor high.</summary>
    public const double BayWidthM = 3.2;
    public const double FloorHeightM = 3.5;

    public static DiffuseMaterial Tiled(BitmapSource bmp, double brightness = 1.0)
    {
        var brush = new ImageBrush(bmp)
        {
            TileMode = TileMode.Tile,
            ViewportUnits = BrushMappingMode.Absolute,
            Viewport = new Rect(0, 0, 1, 1),
            Stretch = Stretch.Fill,
        };
        RenderOptions.SetCachingHint(brush, CachingHint.Cache);
        brush.Freeze();
        var m = new DiffuseMaterial(brush);
        if (brightness != 1.0)
        {
            byte b = (byte)System.Math.Clamp(255 * brightness, 0, 255);
            m.AmbientColor = Color.FromRgb(b, b, b);
        }
        m.Freeze();
        return m;
    }

    public static Material Solid(Color c, double specular = 0, Color? emissive = null)
    {
        var g = new MaterialGroup();
        g.Children.Add(new DiffuseMaterial(new SolidColorBrush(c)));
        if (specular > 0) g.Children.Add(new SpecularMaterial(new SolidColorBrush(Color.FromArgb(255, 200, 200, 200)), specular));
        if (emissive is { } e) g.Children.Add(new EmissiveMaterial(new SolidColorBrush(e)));
        g.Freeze();
        return g;
    }

    // ------------------------------------------------------------------ pixel helpers

    private static BitmapSource FromPixels(int w, int h, Func<int, int, Color> pixel)
    {
        var px = new byte[w * h * 4];
        for (int y = 0; y < h; y++)
            for (int x = 0; x < w; x++)
            {
                var c = pixel(x, y);
                int i = (y * w + x) * 4;
                px[i] = c.B; px[i + 1] = c.G; px[i + 2] = c.R; px[i + 3] = c.A;
            }
        var bmp = BitmapSource.Create(w, h, 96, 96, PixelFormats.Bgra32, null, px, w * 4);
        bmp.Freeze();
        return bmp;
    }

    /// <summary>Tileable value noise in [0,1] (periodic in x and y with the given cell count).</summary>
    private sealed class TileNoise
    {
        private readonly double[,] _g;
        private readonly int _n;
        public TileNoise(int cells, int seed)
        {
            _n = cells; _g = new double[cells, cells];
            var r = new Random(seed);
            for (int i = 0; i < cells; i++) for (int j = 0; j < cells; j++) _g[i, j] = r.NextDouble();
        }
        public double At(double u, double v) // u,v in [0,1)
        {
            double x = u * _n, y = v * _n;
            int x0 = (int)x, y0 = (int)y;
            double fx = x - x0, fy = y - y0;
            fx = fx * fx * (3 - 2 * fx); fy = fy * fy * (3 - 2 * fy);
            int x1 = (x0 + 1) % _n, y1 = (y0 + 1) % _n; x0 %= _n; y0 %= _n;
            double a = _g[x0, y0] + (_g[x1, y0] - _g[x0, y0]) * fx;
            double b = _g[x0, y1] + (_g[x1, y1] - _g[x0, y1]) * fx;
            return a + (b - a) * fy;
        }
    }

    private static Color Shade(Color c, double k, byte a = 255) =>
        Color.FromArgb(a, (byte)System.Math.Clamp(c.R * k, 0, 255), (byte)System.Math.Clamp(c.G * k, 0, 255), (byte)System.Math.Clamp(c.B * k, 0, 255));

    private static Color Mix(Color a, Color b, double t) =>
        Color.FromRgb((byte)(a.R + (b.R - a.R) * t), (byte)(a.G + (b.G - a.G) * t), (byte)(a.B + (b.B - a.B) * t));

    // ------------------------------------------------------------------ textures

    public static BitmapSource Grass()
    {
        var n1 = new TileNoise(6, 11); var n2 = new TileNoise(24, 12); var n3 = new TileNoise(96, 13);
        var r = new Random(14);
        var dark = Color.FromRgb(78, 112, 58); var light = Color.FromRgb(122, 150, 82);
        return FromPixels(256, 256, (x, y) =>
        {
            double u = x / 256.0, v = y / 256.0;
            double t = 0.5 * n1.At(u, v) + 0.3 * n2.At(u, v) + 0.2 * n3.At(u, v);
            return Shade(Mix(dark, light, t), 0.94 + 0.12 * r.NextDouble());
        });
    }

    /// <summary>Concrete paving slabs, 4 × 4 slabs per tile.</summary>
    public static BitmapSource Paving()
    {
        var n = new TileNoise(16, 21); var r = new Random(22);
        var baseC = Color.FromRgb(184, 181, 172);
        return FromPixels(128, 128, (x, y) =>
        {
            bool joint = x % 32 == 0 || y % 32 == 0;
            double k = (joint ? 0.78 : 1.0) * (0.93 + 0.08 * n.At(x / 128.0, y / 128.0)) * (0.97 + 0.06 * r.NextDouble());
            return Shade(baseC, k);
        });
    }

    public static BitmapSource Asphalt()
    {
        var n = new TileNoise(12, 31); var r = new Random(32);
        var baseC = Color.FromRgb(74, 76, 80);
        return FromPixels(128, 128, (x, y) => Shade(baseC, (0.9 + 0.12 * n.At(x / 128.0, y / 128.0)) * (0.9 + 0.2 * r.NextDouble())));
    }

    public static BitmapSource RoofGravel()
    {
        var n = new TileNoise(10, 41); var r = new Random(42);
        var baseC = Color.FromRgb(142, 145, 148);
        return FromPixels(128, 128, (x, y) => Shade(baseC, (0.9 + 0.14 * n.At(x / 128.0, y / 128.0)) * (0.88 + 0.22 * r.NextDouble())));
    }

    /// <summary>Facade colour schemes (wall, glass, frame).</summary>
    public static readonly (Color Wall, Color Glass, Color Frame)[] FacadeSchemes =
    [
        (Color.FromRgb(214, 206, 190), Color.FromRgb(70, 96, 118), Color.FromRgb(236, 234, 228)),   // light stone
        (Color.FromRgb(226, 228, 229), Color.FromRgb(58, 88, 104), Color.FromRgb(160, 166, 172)),   // white render
        (Color.FromRgb(200, 184, 158), Color.FromRgb(66, 84, 100), Color.FromRgb(232, 226, 214)),   // warm sand
        (Color.FromRgb(190, 194, 200), Color.FromRgb(48, 70, 92), Color.FromRgb(120, 126, 134)),    // grey concrete
    ];

    /// <summary>One window bay × one floor: wall, slab band, framed window with sky reflection.</summary>
    public static BitmapSource Facade(int scheme)
    {
        var (wall, glass, frame) = FacadeSchemes[scheme % FacadeSchemes.Length];
        var n = new TileNoise(8, 51 + scheme); var r = new Random(52 + scheme);
        const int W = 96, H = 105; // ≈ 3.2 m × 3.5 m
        int wx0 = 16, wx1 = W - 16, wy0 = 24, wy1 = H - 22;
        return FromPixels(W, H, (x, y) =>
        {
            double grain = 0.95 + 0.05 * n.At(x / (double)W, y / (double)H) + 0.03 * (r.NextDouble() - 0.5);
            if (y >= H - 8) return Shade(wall, 0.84 * grain);                     // floor slab band
            bool inFrame = x >= wx0 - 3 && x < wx1 + 3 && y >= wy0 - 3 && y < wy1 + 3;
            bool inGlass = x >= wx0 && x < wx1 && y >= wy0 && y < wy1;
            if (inGlass)
            {
                if (x == W / 2 || x == W / 2 - 1) return frame;                      // mullion
                if (y == wy0 + (wy1 - wy0) / 3) return Shade(frame, 0.9);          // transom
                double t = (double)(y - wy0) / (wy1 - wy0);
                double refl = 0.25 * System.Math.Max(0, 1 - System.Math.Abs((x - wx0) - (y - wy0) * 0.8 - 14) / 10.0); // diagonal sky glint
                var g = Mix(Shade(glass, 1.25), Shade(glass, 0.75), t);
                return Mix(g, Color.FromRgb(200, 220, 235), refl);
            }
            if (inFrame) return frame;
            if (y >= wy1 + 3 && y < wy1 + 6 && x >= wx0 - 5 && x < wx1 + 5) return Shade(wall, 0.78); // sill shadow
            return Shade(wall, grain);
        });
    }
}
