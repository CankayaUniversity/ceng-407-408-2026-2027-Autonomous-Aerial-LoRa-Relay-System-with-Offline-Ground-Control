using System.Globalization;
using System.Text.Json;
using RelaySim.Core.Math;
using RelaySim.Core.Rf;

namespace RelaySim.Core.World;

/// <summary>
/// Loads a <see cref="CampusScene"/> from the project's JSON scene format, and imports OSM
/// building footprints from GeoJSON. Building footprints are reduced to their ENU bounding
/// box (the RF model and renderer work with axis-aligned boxes). Missing heights are taken
/// as floors × <see cref="FloorHeightM"/> (default 3.5 m).
/// </summary>
public static class SceneLoader
{
    public const double FloorHeightM = 3.5;
    public const int DefaultFloors = 3;

    private static readonly JsonDocumentOptions DocOptions = new()
    {
        CommentHandling = JsonCommentHandling.Skip,
        AllowTrailingCommas = true,
    };

    public static CampusScene Load(string path)
    {
        using var doc = JsonDocument.Parse(File.ReadAllText(path), DocOptions);
        var root = doc.RootElement;

        var o = root.GetProperty("origin");
        var geo = new GeoReference(o.GetProperty("lat").GetDouble(), o.GetProperty("lon").GetDouble(), Opt(o, "alt") ?? 0);

        var terrain = new Terrain { FlatHeight = 0 };
        if (root.TryGetProperty("terrain", out var t))
            terrain = ReadTerrain(t, Path.GetDirectoryName(path)!);

        var buildings = new List<Building>();
        if (root.TryGetProperty("buildings", out var bArr))
            foreach (var b in bArr.EnumerateArray())
                buildings.Add(ReadBuilding(b, geo, terrain));

        if (root.TryGetProperty("campusCsv", out var cc))
            buildings.AddRange(ImportCampusCsv(cc, Path.GetDirectoryName(path)!, geo, terrain));

        if (root.TryGetProperty("osmGeoJson", out var osm))
        {
            string osmPath = Path.Combine(Path.GetDirectoryName(path)!, osm.GetString()!);
            buildings.AddRange(ImportOsmGeoJson(osmPath, geo, terrain));
        }

        var nodes = root.GetProperty("nodes");
        var accessible = new List<AccessiblePoint>();
        if (root.TryGetProperty("accessiblePoints", out var aps))
            foreach (var ap in aps.EnumerateArray())
                accessible.Add(new AccessiblePoint(
                    ap.GetProperty("name").GetString()!,
                    Enum.Parse<AccessiblePointKind>(ap.GetProperty("kind").GetString()!, ignoreCase: true),
                    ReadAccessiblePoint(ap, geo, terrain, buildings)));

        return new CampusScene
        {
            Name = root.TryGetProperty("name", out var n) ? n.GetString()! : Path.GetFileNameWithoutExtension(path),
            Geo = geo,
            Terrain = terrain,
            Buildings = buildings,
            NodeA = ReadPoint(nodes.GetProperty("A"), geo, terrain),
            NodeB = ReadPoint(nodes.GetProperty("B"), geo, terrain),
            DefaultTarget = root.TryGetProperty("defaultTarget", out var dt) ? ReadPoint(dt, geo, terrain) : null,
            AccessiblePoints = accessible,
            Extent = Opt(root, "extent") ?? 400,
        };
    }

    /// <summary>Point given as {e, n, agl} (ENU metres) or {lat, lon, agl}; z = terrain + agl.</summary>
    public static Vec3 ReadPoint(JsonElement e, GeoReference geo, Terrain terrain)
    {
        double east, north;
        if (e.TryGetProperty("lat", out var lat))
        {
            var enu = geo.ToEnu(lat.GetDouble(), e.GetProperty("lon").GetDouble(), geo.OriginAlt);
            (east, north) = (enu.X, enu.Y);
        }
        else
        {
            east = e.GetProperty("e").GetDouble();
            north = e.GetProperty("n").GetDouble();
        }
        double agl = Opt(e, "agl") ?? 0;
        return new Vec3(east, north, terrain.HeightAt(east, north) + agl);
    }

    /// <summary>
    /// Accessible point: either a normal point, or {"building": name, "aboveRoof": 1.5} for a
    /// rooftop spot at the building centre (follows the building height if floors change).
    /// </summary>
    private static Vec3 ReadAccessiblePoint(JsonElement e, GeoReference geo, Terrain terrain, List<Building> buildings)
    {
        if (e.TryGetProperty("building", out var bn))
        {
            string name = bn.GetString()!;
            var b = buildings.FirstOrDefault(x => x.Name.Equals(name, StringComparison.OrdinalIgnoreCase))
                    ?? buildings.FirstOrDefault(x => x.Name.StartsWith(name, StringComparison.OrdinalIgnoreCase))
                    ?? throw new InvalidDataException($"Accessible point refers to unknown building '{name}'");
            return new Vec3(b.Center.X, b.Center.Y, b.TopZ + (Opt(e, "aboveRoof") ?? 1.5));
        }
        return ReadPoint(e, geo, terrain);
    }

    private static Building ReadBuilding(JsonElement b, GeoReference geo, Terrain terrain)
    {
        var pts = new List<(double E, double N)>();
        if (b.TryGetProperty("footprint", out var fp))
            foreach (var p in fp.EnumerateArray()) pts.Add((p[0].GetDouble(), p[1].GetDouble()));
        else if (b.TryGetProperty("footprintLatLon", out var fll))
            foreach (var p in fll.EnumerateArray())
            {
                var enu = geo.ToEnu(p[0].GetDouble(), p[1].GetDouble(), geo.OriginAlt);
                pts.Add((enu.X, enu.Y));
            }
        else
        {
            var min = b.GetProperty("min"); var max = b.GetProperty("max");
            pts.Add((min[0].GetDouble(), min[1].GetDouble()));
            pts.Add((max[0].GetDouble(), max[1].GetDouble()));
        }

        double height = Opt(b, "height") ?? (Opt(b, "floors") ?? DefaultFloors) * FloorHeightM;
        return MakeBuilding(b.TryGetProperty("name", out var n) ? n.GetString()! : "building", pts, height, terrain, Opt(b, "lossDb"));
    }

    private static Building MakeBuilding(string name, List<(double E, double N)> pts, double height, Terrain terrain, double? lossDb)
    {
        double minE = pts.Min(p => p.E), maxE = pts.Max(p => p.E);
        double minN = pts.Min(p => p.N), maxN = pts.Max(p => p.N);
        // Seat on sloping ground: walls from the lowest point, roof `height` above the mean ground.
        var hs = new[] { (minE, minN), (maxE, minN), (maxE, maxN), (minE, maxN), ((minE + maxE) / 2, (minN + maxN) / 2) }
            .Select(c => terrain.HeightAt(c.Item1, c.Item2)).ToArray();
        double baseZ = terrain.Heights is null ? hs[4] : hs.Min() - 0.3, ground = terrain.Heights is null ? hs[4] : hs.Average();
        return new Building
        {
            Name = name,
            Box = new Aabb(new Vec3(minE, minN, baseZ), new Vec3(maxE, maxN, ground + height)),
            LossDb = lossDb,
            GroundZ = ground,
        };
    }

    /// <summary>
    /// Imports building polygons from an OSM GeoJSON export (e.g. made once with an OSM
    /// export tool and cached locally). Uses "height" or "building:levels" properties.
    /// </summary>
    public static List<Building> ImportOsmGeoJson(string path, GeoReference geo, Terrain terrain)
    {
        using var doc = JsonDocument.Parse(File.ReadAllText(path), DocOptions);
        var result = new List<Building>();
        foreach (var f in doc.RootElement.GetProperty("features").EnumerateArray())
        {
            var g = f.GetProperty("geometry");
            string type = g.GetProperty("type").GetString()!;
            JsonElement ring;
            if (type == "Polygon") ring = g.GetProperty("coordinates")[0];
            else if (type == "MultiPolygon") ring = g.GetProperty("coordinates")[0][0];
            else continue;

            var props = f.TryGetProperty("properties", out var pr) ? pr : default;
            if (props.ValueKind == JsonValueKind.Object && !props.TryGetProperty("building", out _)) continue;

            var pts = new List<(double E, double N)>();
            foreach (var c in ring.EnumerateArray())
            {
                var enu = geo.ToEnu(c[1].GetDouble(), c[0].GetDouble(), geo.OriginAlt); // GeoJSON is [lon, lat]
                pts.Add((enu.X, enu.Y));
            }
            double? height = props.ValueKind == JsonValueKind.Object ? ParseNumber(props, "height") : null;
            double? levels = props.ValueKind == JsonValueKind.Object ? ParseNumber(props, "building:levels") : null;
            string name = props.ValueKind == JsonValueKind.Object && props.TryGetProperty("name", out var nm) ? nm.GetString() ?? "osm" : "osm";
            result.Add(MakeBuilding(name, pts, height ?? (levels ?? DefaultFloors) * FloorHeightM, terrain, null));
        }
        return result;
    }

    /// <summary>
    /// Imports oriented building footprints from the campus building CSV (one row per OSM
    /// building: ad, merkez_lat, merkez_lon, uzunluk_m, genislik_m, yon_derece, kat_sayisi,
    /// yukseklik_m, taban_alani_m2). <c>yon_derece</c> is the compass bearing of the long axis
    /// (clockwise from North). Height priority: yukseklik_m → kat_sayisi × floor height →
    /// "floorOverrides" in the scene → default (flagged as estimated; ≤ 1 floor for structures
    /// under 60 m² such as kiosks and sheds).
    /// Scene JSON: "campusCsv": { "file": "x.csv", "defaultFloors": 3, "floorHeightM": 3.5, "floorOverrides": { "name": 4 } }
    /// </summary>
    public static List<Building> ImportCampusCsv(JsonElement spec, string baseDir, GeoReference geo, Terrain terrain)
    {
        string file = spec.ValueKind == JsonValueKind.String ? spec.GetString()! : spec.GetProperty("file").GetString()!;
        double defaultFloors = Opt(spec, "defaultFloors") ?? DefaultFloors;
        double floorH = Opt(spec, "floorHeightM") ?? FloorHeightM;
        var overrides = new Dictionary<string, double>(StringComparer.OrdinalIgnoreCase);
        if (spec.ValueKind == JsonValueKind.Object && spec.TryGetProperty("floorOverrides", out var fo))
            foreach (var p in fo.EnumerateObject()) overrides[p.Name] = p.Value.GetDouble();

        var lines = File.ReadAllLines(Path.Combine(baseDir, file));
        var header = SplitCsv(lines[0]).Select(h => h.Trim().TrimStart('﻿')).ToList();
        int Col(string n) => header.IndexOf(n);
        int cName = Col("ad"), cId = Col("osm_id"), cLat = Col("merkez_lat"), cLon = Col("merkez_lon"), cLen = Col("uzunluk_m"),
            cWid = Col("genislik_m"), cDir = Col("yon_derece"), cFloors = Col("kat_sayisi"), cH = Col("yukseklik_m"), cArea = Col("taban_alani_m2");
        if (cLat < 0 || cLon < 0 || cLen < 0 || cWid < 0 || cDir < 0)
            throw new InvalidDataException("campus CSV needs merkez_lat, merkez_lon, uzunluk_m, genislik_m, yon_derece columns");

        double? Num(List<string> r, int c) =>
            c >= 0 && c < r.Count && double.TryParse(r[c], NumberStyles.Float, CultureInfo.InvariantCulture, out double v) ? v : null;

        var result = new List<Building>();
        foreach (var line in lines.Skip(1))
        {
            if (string.IsNullOrWhiteSpace(line)) continue;
            var r = SplitCsv(line);
            if (Num(r, cLat) is not { } lat || Num(r, cLon) is not { } lon || Num(r, cLen) is not { } len || Num(r, cWid) is not { } wid) continue;
            string name = cName >= 0 && r[cName].Trim().Length > 0 ? r[cName].Trim() : cId >= 0 ? r[cId] : "building";
            double bearing = Num(r, cDir) ?? 0;

            bool estimated = false;
            double height;
            if (Num(r, cH) is { } h && h > 0) height = h;
            else if (Num(r, cFloors) is { } f && f > 0) height = f * floorH;
            else if (overrides.TryGetValue(name, out double of)) height = of * floorH;
            else
            {
                estimated = true;
                double area = Num(r, cArea) ?? len * wid;
                height = (area < 60 ? 1 : defaultFloors) * floorH;
            }

            var c = geo.ToEnu(lat, lon, geo.OriginAlt);
            result.Add(Building.OnTerrain(name, c.X, c.Y, len, wid, bearing, height, terrain, estimated));
        }
        return result;
    }

    /// <summary>Splits one CSV line, honouring double-quoted fields.</summary>
    private static List<string> SplitCsv(string line)
    {
        var res = new List<string>();
        var sb = new System.Text.StringBuilder();
        bool q = false;
        for (int i = 0; i < line.Length; i++)
        {
            char ch = line[i];
            if (q)
            {
                if (ch == '"' && i + 1 < line.Length && line[i + 1] == '"') { sb.Append('"'); i++; }
                else if (ch == '"') q = false;
                else sb.Append(ch);
            }
            else if (ch == '"') q = true;
            else if (ch == ',') { res.Add(sb.ToString()); sb.Clear(); }
            else sb.Append(ch);
        }
        res.Add(sb.ToString());
        return res;
    }

    /// <summary>Terrain: {"flatHeight": h} or {"gridCsv": file, "cellSize": 30, "originE": .., "originN": ..}.</summary>
    private static Terrain ReadTerrain(JsonElement t, string baseDir)
    {
        if (t.TryGetProperty("gridCsv", out var g))
        {
            var lines = File.ReadAllLines(Path.Combine(baseDir, g.GetString()!)).Where(l => l.Trim().Length > 0).ToList();
            var rows = lines.Select(l => l.Split(',').Select(x => double.Parse(x, CultureInfo.InvariantCulture)).ToArray()).ToList();
            var h = new double[rows.Count, rows[0].Length];
            for (int r = 0; r < rows.Count; r++)
                for (int c = 0; c < rows[0].Length; c++) h[r, c] = rows[r][c];
            return new Terrain
            {
                Heights = h,
                CellSize = Opt(t, "cellSize") ?? 30,
                OriginEast = Opt(t, "originE") ?? 0,
                OriginNorth = Opt(t, "originN") ?? 0,
            };
        }
        return new Terrain { FlatHeight = Opt(t, "flatHeight") ?? 0 };
    }

    private static double? Opt(JsonElement e, string name) =>
        e.ValueKind == JsonValueKind.Object && e.TryGetProperty(name, out var v) && v.ValueKind == JsonValueKind.Number ? v.GetDouble() : null;

    private static double? ParseNumber(JsonElement e, string name)
    {
        if (!e.TryGetProperty(name, out var v)) return null;
        if (v.ValueKind == JsonValueKind.Number) return v.GetDouble();
        if (v.ValueKind == JsonValueKind.String)
        {
            var s = v.GetString()!.Replace("m", "").Trim();
            if (double.TryParse(s, NumberStyles.Float, CultureInfo.InvariantCulture, out double d)) return d;
        }
        return null;
    }
}
