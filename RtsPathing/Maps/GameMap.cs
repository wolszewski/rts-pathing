using System.Numerics;
using RtsPathing.Geometry;

namespace RtsPathing.Maps;

public sealed record GameMap(IReadOnlyList<Segment> Obstacles, IReadOnlyList<Vector2> UnitSpawns);
