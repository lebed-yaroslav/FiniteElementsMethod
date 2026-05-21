using Model.Fem.Basis;
using Telma;

namespace Model.Fem.Splines.HermiteElementData2D;

/// <summary>
/// Данные для эрмитова четырехугольного элемента, который используется для сглаживания сплайна.
/// </summary>
public sealed class HermiteQuadrangleElementData2D : IHermiteElementData2D
{
    private readonly double[] _coefficients;

    public HermiteQuadrangleElementData2D(HermiteQuadrangleCornerData2D[] corners)
    {
        if (corners is null)
        {
            throw new ArgumentNullException(nameof(corners));
        }

        if (corners.Length != 4)
        {
            throw new ArgumentException("Для эрмитова четырехугольного элемента нужно ровно 4 угла.", nameof(corners));
        }

        _coefficients = CreateCoefficients(corners);
    }

    /// <summary>
    /// Считает значение сглаженного эрмитова поля в точке (ξ, η) внутри шаблонного квадрата
    /// </summary>
    /// <param name="ξ">Локальная координата ξ (от 0 до 1).</param>
    /// <param name="η">Локальная координата η (от 0 до 1).</param>
    /// <returns>Значение сглаженного эрмитова поля в точке (ξ, η).</returns>
    public double EvaluateValue(double ξ, double η)
    {
        ValidateQuadrangleLocalPoint(ξ, η);

        var localPoint = new Vector2D(ξ, η);
        var basisValues = QuadrangleBasis.Q3_Hermite;

        double value = 0.0;

        for (int i = 0; i < 16; i++)
        {
            value += _coefficients[i] * basisValues[i].Value(localPoint);
        }

        return value;
    }

    /// <summary>
    /// перекладывает данные из структур углов в один массив.
    /// то есть он делает порядок коэффициентов таким, какой ожидает QuadrangleBasis.Q3_Hermite
    /// </summary>
    /// <param name="corners">Массив угловых данных эрмитова элемента.</param>
    /// <returns>Массив коэффициентов для эрмитова элемента.</returns>
    private static double[] CreateCoefficients(HermiteQuadrangleCornerData2D[] corners)
    {
        var coefficients = new double[16];

        for (int angle = 0; angle < 4; angle++)
        {
            int offset = angle * 4;

            coefficients[offset + 0] = corners[angle].Value;
            coefficients[offset + 1] = corners[angle].Uξ;
            coefficients[offset + 2] = corners[angle].Uη;
            coefficients[offset + 3] = corners[angle].Uξη;
        }

        return coefficients;
    }

    /// <summary>
    /// Возвращает локальные координаты вершины четырехугольного элемента.
    /// </summary>
    /// <param name="localVertex">Номер вершины (0, 1, 2 или 3).</param>
    /// <returns>Локальные координаты вершины.</returns>
    public static Vector2D GetQuadrangleCorner(int localVertex)
    {
        return localVertex switch
        {
            0 => new Vector2D(0.0, 0.0),
            1 => new Vector2D(1.0, 0.0),
            2 => new Vector2D(1.0, 1.0),
            3 => new Vector2D(0.0, 1.0),
            _ => throw new ArgumentOutOfRangeException(nameof(localVertex))
        };
    }

    /// <summary>
    /// Проверяет, что локальная точка (ξ, η) находится внутри шаблонного квадрата [0; 1] x [0; 1].
    /// </summary>
    /// <param name="ξ">Локальная координата ξ (от 0 до 1).</param>
    /// <param name="η">Локальная координата η (от 0 до 1).</param>
    private static void ValidateQuadrangleLocalPoint(double ξ, double η)
    {
        const double eps = 1e-12;

        if (double.IsNaN(ξ) || double.IsNaN(η) ||
            ξ < -eps || ξ > 1.0 + eps ||
            η < -eps || η > 1.0 + eps)
        {
            throw new ArgumentOutOfRangeException($"Локальная точка ({ξ}, {η}) должна принадлежать [0; 1] x [0; 1].");
        }
    }
}

