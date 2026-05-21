using Telma;
using static Model.Fem.Basis.TriangleBasis;

namespace Model.Fem.Splines;

/// <summary>
/// Эрмитовы данные одного треугольного элемента.
/// </summary>
public sealed class HermiteTriangleElementData2D : IHermiteElementData2D
{
    private static int CoefficientCount => Hermite.P3.Length;
    private readonly double[] _coefficients;

    /// <summary>
    /// Создает массив коэффициентов в том порядке, который ожидает TriangleBasis.Hermite.P3:
    /// u, uξ, uη в каждой вершине и значение в центре.
    /// </summary>
    public HermiteTriangleElementData2D(HermiteTriangleCornerData2D[] corners, double centerValue)
    {
        if (corners is null)
        {
            throw new ArgumentNullException(nameof(corners));
        }

        if (corners.Length != 3)
        {
            throw new ArgumentException("Для треугольного эрмитова патча нужно ровно 3 вершины.", nameof(corners));
        }

        _coefficients = CreateCoefficients(corners, centerValue);
    }

    /// <summary>
    /// Считает значение сглаженного эрмитова поля в точке (ξ, η) внутри шаблонного треугольника
    /// </summary>
    /// <param name="ξ">Локальная координата ξ (от 0 до 1).</param>
    /// <param name="η">Локальная координата η (от 0 до 1).</param>
    /// <returns>Значение сглаженного эрмитова поля в точке (ξ, η).</returns>
    public double EvaluateValue(double ξ, double η)
    {
        ValidateTriangleLocalPoint(ξ, η);

        var point = new Vector2D(ξ, η);

        double value = 0.0;

        for (int i = 0; i < CoefficientCount; i++)
        {
            value += _coefficients[i] * Hermite.P3[i].Value(point);
        }

        return value;
    }

    /// <summary>
    /// Создает массив коэффициентов для эрмитова элеменат на основе данных вершин и центрального значения.
    /// </summary>
    /// <param name="corners">Массив данных вершин треугольного элемента.</param>
    /// <param name="centerValue">Значение в центре треугольного элемента.</param>
    /// <returns>Массив коэффициентов для эрмитова элемента.</returns>
    private static double[] CreateCoefficients(HermiteTriangleCornerData2D[] corners, double centerValue)
    {
        return
        [
            corners[0].Value,
            corners[0].Uξ,
            corners[0].Uη,

            corners[1].Value,
            corners[1].Uξ,
            corners[1].Uη,

            corners[2].Value,
            corners[2].Uξ,
            corners[2].Uη,

            centerValue
        ];
    }

    /// <summary>
    /// Возвращает локальные координаты вершины треугольного элемента.
    /// </summary>
    /// <param name="localVertex">Номер вершины (0, 1 или 2).</param>
    /// <returns>Локальные координаты вершины в виде Vector2D.</returns>
    public static Vector2D GetTriangleCorner(int localVertex)
    {
        return localVertex switch
        {
            0 => new Vector2D(0.0, 0.0),
            1 => new Vector2D(1.0, 0.0),
            2 => new Vector2D(0.0, 1.0),
            _ => throw new ArgumentOutOfRangeException(nameof(localVertex))
        };
    }

    /// <summary>
    /// Проверяет, что локальная точка (ξ, η) принадлежит шаблонному треугольнику.
    /// </summary>
    /// <param name="ξ">Локальная координата ξ (от 0 до 1).</param>
    /// <param name="η">Локальная координата η (от 0 до 1).</param>
    private static void ValidateTriangleLocalPoint(double ξ, double η)
    {
        const double eps = 1e-12;

        if (double.IsNaN(ξ) || double.IsNaN(η) ||
            ξ < -eps ||
            η < -eps ||
            ξ + η > 1.0 + eps)
        {
            throw new ArgumentOutOfRangeException($"Локальная точка ({ξ}, {η}) должна принадлежать шаблонному треугольнику.");
        }
    }
}
