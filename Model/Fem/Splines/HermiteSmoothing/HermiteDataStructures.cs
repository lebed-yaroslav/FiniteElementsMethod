namespace Model.Fem.Splines;

/// <summary>
/// Данные в вершине исходной сетки.
/// </summary>
public readonly record struct HermiteNodeData2D
(
    double Value,
    double Ux,
    double Uy
);

/// <summary>
/// Данные угла четырехугольного эрмитова элемента.
/// </summary>
public readonly record struct HermiteQuadrangleCornerData2D
(
    double Value,
    double Uξ,
    double Uη,
    double Uξη
);

/// <summary>
/// Данные вершины треугольного эрмитова элкемента.
/// </summary>
public readonly record struct HermiteTriangleCornerData2D
(
    double Value,
    double Uξ,
    double Uη
);

/// <summary>
/// Локальные производные в вершине элемента.
/// </summary>
public readonly record struct HermiteLocalDerivatives
(
    double Uξ,
    double Uη
);

/// <summary>
/// Общий интерфейс эрмитовых данных одного элемента.
/// </summary>
public interface IHermiteElementData2D
{
    double EvaluateValue(double ξ, double η);
}

/// <summary>
/// Накопитель значений в одной вершине сетки.
/// </summary>
public sealed class HermiteNodeDataCollector
{
    private double _valueSum;
    private double _uxSum;
    private double _uySum;
    private int _count;

    /// <summary>
    /// Добавляет очередное значение из соседнего элемента.
    /// </summary>
    public void Add(double value, double ux, double uy)
    {
        _valueSum += value;
        _uxSum += ux;
        _uySum += uy;
        _count++;
    }

    /// <summary>
    /// Возвращает усредненные данные в вершине.
    /// </summary>
    public HermiteNodeData2D ToNodeData()
    {
        if (_count == 0)
        {
            throw new InvalidOperationException("Нельзя получить среднее значение из пустого накопителя.");
        }

        return new HermiteNodeData2D(
            Value: _valueSum / _count,
            Ux: _uxSum / _count,
            Uy: _uySum / _count);
    }
}
