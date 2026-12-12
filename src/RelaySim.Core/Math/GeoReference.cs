namespace RelaySim.Core.Math;

/// <summary>
/// Local tangent-plane (ENU) conversion around a scene origin. An equirectangular
/// approximation is accurate to well under a metre over a campus-sized (~2 km) area.
/// </summary>
public sealed class GeoReference
{
    private const double EarthRadius = 6_378_137.0; // WGS-84 equatorial radius, m

    public double OriginLat { get; }
    public double OriginLon { get; }
    public double OriginAlt { get; }

    private readonly double _cosLat;

    public GeoReference(double originLat, double originLon, double originAlt = 0)
    {
        OriginLat = originLat;
        OriginLon = originLon;
        OriginAlt = originAlt;
        _cosLat = System.Math.Cos(originLat * System.Math.PI / 180.0);
    }

    public Vec3 ToEnu(double lat, double lon, double alt)
    {
        double east = (lon - OriginLon) * System.Math.PI / 180.0 * EarthRadius * _cosLat;
        double north = (lat - OriginLat) * System.Math.PI / 180.0 * EarthRadius;
        return new Vec3(east, north, alt - OriginAlt);
    }

    public (double Lat, double Lon, double Alt) ToGeo(Vec3 enu)
    {
        double lat = OriginLat + enu.Y / EarthRadius * 180.0 / System.Math.PI;
        double lon = OriginLon + enu.X / (EarthRadius * _cosLat) * 180.0 / System.Math.PI;
        return (lat, lon, enu.Z + OriginAlt);
    }
}
