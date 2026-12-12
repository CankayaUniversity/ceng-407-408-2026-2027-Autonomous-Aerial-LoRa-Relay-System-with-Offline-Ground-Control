using RelaySim.Core.Math;
using RelaySim.Core.World;

namespace RelaySim.Core.Sim;

/// <summary>
/// A node (A or B) as a ground vehicle: drives along its route at constant speed, keeping its
/// antenna height above ground. <see cref="Start"/> is the operator's initial position, restored
/// on reset; <see cref="Destination"/> is kept so a reset replays the same drive.
/// </summary>
public sealed class NodeVehicle(string name, Vec3 start)
{
    public string Name { get; } = name;
    public Vec3 Start { get; set; } = start;
    public Vec3 Position { get; set; } = start;
    public Vec3 Heading { get; set; } = Vec3.UnitX;
    public Vec3? Destination { get; set; }
    public Vec3[] Route { get; set; } = [];
    public int Next { get; set; }
    public double SpeedMps { get; set; } = 5;
    public bool Moving => Next < Route.Length;

    public double RemainingM => Moving ? GroundRoutePlanner.Length(Position, Route.Skip(Next)) : 0;

    /// <summary>Moves along the route for <paramref name="dt"/> s. Returns true when the destination is reached in this step.</summary>
    public bool Advance(double dt, Terrain terrain)
    {
        if (!Moving) return false;
        double agl = Position.Z - terrain.HeightAt(Position.X, Position.Y);
        double x = Position.X, y = Position.Y, left = SpeedMps * dt;
        while (left > 1e-12 && Next < Route.Length)
        {
            var w = Route[Next];
            double dx = w.X - x, dy = w.Y - y, len = System.Math.Sqrt(dx * dx + dy * dy);
            if (len > 1e-9) Heading = new Vec3(dx / len, dy / len, 0);
            if (len <= left) { x = w.X; y = w.Y; left -= len; Next++; }
            else { x += dx / len * left; y += dy / len * left; left = 0; }
        }
        Position = new Vec3(x, y, terrain.HeightAt(x, y) + agl);
        return !Moving;
    }

    public NodeSnapshot ToSnapshot() => new(Position, Heading, Destination, Route, Next, SpeedMps);
}

/// <summary>Immutable view of a node vehicle for the UI and UDP output.</summary>
public sealed record NodeSnapshot(Vec3 Position, Vec3 Heading, Vec3? Destination, Vec3[] Route, int Next, double SpeedMps)
{
    public bool Moving => Next < Route.Length;
    public double RemainingM => Moving ? GroundRoutePlanner.Length(Position, Route.Skip(Next)) : 0;
}
