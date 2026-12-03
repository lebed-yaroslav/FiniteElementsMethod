using Model.Fem.Contours;
using Model.Fem.Splines;
using Telma;

namespace App.Visualization;

/// <summary>
/// Готовые к отрисовке данные одного временно́го слоя поля u(x,y).
/// </summary>
/// <param name="Field">Дроблёная треугольная сетка со значениями поля (цветная заливка).</param>
/// <param name="ElementEdges">Рёбра исходной КЭ-сетки.</param>
/// <param name="Boundaries">Рёбра границы с номером граничного условия.</param>
/// <param name="MinValue">Минимум поля по слою.</param>
/// <param name="MaxValue">Максимум поля по слою.</param>
/// <param name="LayerIndex">Индекс временного слоя.</param>
/// <param name="LayerTime">Время слоя.</param>
public sealed record FieldFrame(
    VisualizationMesh2D Field,
    IReadOnlyList<(Vector2D A, Vector2D B)> ElementEdges,
    IReadOnlyList<(Vector2D A, Vector2D B, int BoundaryIndex)> Boundaries,
    IReadOnlyList<ContourPolyline> Contours,
    double MinValue,
    double MaxValue,
    int LayerIndex,
    double LayerTime);

/// <summary>Опции отрисовки поля.</summary>
public sealed record FieldRenderOptions
{
    public ColorMapKind ColorMap { get; init; } = ColorMapKind.Jet;
    public bool ShowMesh { get; init; } = true;
    public bool ShowBoundaries { get; init; } = true;
    public bool ShowContours { get; init; } = true;
    public int ContourCount { get; init; } = 10;
}

/// <summary>Камера: масштаб и сдвиг для зума поверх вписывающего преобразования.</summary>
public sealed class Viewport2D
{
    public double Zoom { get; set; } = 1.0;
    public double PanX { get; set; }
    public double PanY { get; set; }

    public void Reset()
    {
        Zoom = 1.0;
        PanX = 0;
        PanY = 0;
    }
}
