using System.Numerics;

namespace RtsPathing.Formations;

/// <summary>
/// Roughly square block of rows and columns. Each row is as tall, and each column as wide,
/// as the largest unit in it (plus spacing).
/// </summary>
public sealed class GridFormation(float spacing) : IFormation
{
    public Vector2[] Calculate(Vector2 center, IReadOnlyList<float> unitRadii)
    {
        int count = unitRadii.Count;
        if (count == 0) return [];
        if (count == 1) return [center];

        int cols = (int)MathF.Ceiling(MathF.Sqrt(count));
        int rows = (int)MathF.Ceiling((float)count / cols);
        var (rowHeights, colWidths) = MeasureCells(unitRadii, rows, cols);

        var positions = new Vector2[count];
        float y = -rowHeights.Sum() * 0.5f;
        for (int row = 0, idx = 0; row < rows; row++)
        {
            float x = -colWidths.Sum() * 0.5f;
            for (int col = 0; col < cols && idx < count; col++, idx++)
            {
                positions[idx] = center + new Vector2(x + colWidths[col] * 0.5f, y + rowHeights[row] * 0.5f);
                x += colWidths[col];
            }
            y += rowHeights[row];
        }

        return positions;
    }

    private (float[] RowHeights, float[] ColWidths) MeasureCells(IReadOnlyList<float> radii, int rows, int cols)
    {
        var maxRadiusInRow = new float[rows];
        var maxRadiusInCol = new float[cols];

        for (int idx = 0; idx < radii.Count; idx++)
        {
            int row = idx / cols, col = idx % cols;
            maxRadiusInRow[row] = MathF.Max(maxRadiusInRow[row], radii[idx]);
            maxRadiusInCol[col] = MathF.Max(maxRadiusInCol[col], radii[idx]);
        }

        return (maxRadiusInRow.Select(ToCellSize).ToArray(), maxRadiusInCol.Select(ToCellSize).ToArray());
    }

    private float ToCellSize(float maxRadius) => maxRadius * 2f + spacing;
}
