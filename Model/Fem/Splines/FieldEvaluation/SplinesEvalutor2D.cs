using Model.Fem.Elements;
using Telma;

namespace Model.Fem.Splines;

/// <summary>
/// Значение сплайна в локальной точке элемента и соответствующей точке сетке.
/// ξ, η координаты шаблонного квадрата [0; 1] x [0; 1].
/// X, Y — координаты в сетке.
/// Value — значение u^h в этой точке.
/// </summary>
public readonly record struct SplineSample2D
(
    double ξ,
    double η,
    double X,
    double Y,
    double Value
);

/// <summary>
/// Вычисление значений сплайна в локальных точках элемента и соответствующих точках сетки
/// с помощью эрмитовых элементов на четырехугольных конечных элементах.
/// </summary>
public sealed class FiniteElementFieldEvaluator2D
{
    /// <summary>
    /// Вычисляем значение u^h(ξ, η) внутри элемента
    /// </summary>
    /// <param name="ξ">Координата ξ в локальной системе элемента</param>
    /// <param name="η">Координата η в локальной системе элемента</param>
    /// <param name="solution">Массив значений решения для всех степеней свободы</param>
    /// <param name="element">Элемент конечного элемента, в котором вычисляется значение</param>
    /// <returns>Значение u^h(ξ, η) в указанной точке</returns>
    /// <exception cref="InvalidOperationException"></exception>
    /// <exception cref="ArgumentOutOfRangeException"></exception>
    public double Evaluate(double ξ, double η, ReadOnlySpan<double> solution, IFiniteElement<Vector2D> element)
    {
        if (element is null)
        {
            throw new ArgumentNullException(nameof(element));
        }

        ValidateLocalPoint(ξ, η, element);

        var localPoint = new Vector2D(ξ, η);
        var basis = element.BasisSet.Basis;
        var dof = element.DOF.Dof;

        if(basis.Length != dof.Length)
        {
            throw new InvalidOperationException($"Количество базисных функций ({basis.Length}) не совпадает с количеством степеней свободы ({dof.Length}).");
        }

        double value = 0.0;

        for (int localDof = 0; localDof < dof.Length; localDof++)
        {
            int globalDof = dof[localDof];

            if(globalDof < 0 || globalDof >= solution.Length)
            {
                throw new ArgumentOutOfRangeException(nameof(solution), $"Глобальный индекс степени свободы ({globalDof}) выходит за пределы массива решения (длина {solution.Length}).");
            }

            double q = solution[globalDof];
            double ψ = basis[localDof].Value(localPoint);

            value += q * ψ;
        }
        return value;
    }

    /// <summary>
    /// Вычисляет градиент сплайн-функции в локальной точке (ξ, η) внутри элемента.
    /// </summary>
    /// <param name="ξ">Локальная координата ξ в пределах элемента.</param>
    /// <param name="η">Локальная координата η в пределах элемента.</param>
    /// <param name="solution">Вектор коэффициентов решения, используемый для вычисления значений сплайна.</param>
    /// <param name="element">Конечный элемент, в котором производится вычисление градиента сплайна.</param>
    /// <returns>Градиент сплайн-функции в физических координатах.</returns>
    public Vector2D EvaluateGradient(double ξ, double η, ReadOnlySpan<double> solution, IFiniteElement<Vector2D> element)
    {
        if (element is null)
        {
            throw new ArgumentNullException(nameof(element));
        }

        ValidateLocalPoint(ξ, η, element);

        var localPoint = new Vector2D(ξ, η);
        var basis = element.BasisSet.Basis;
        var dof = element.DOF.Dof;

        if (basis.Length != dof.Length)
        {
            throw new InvalidOperationException($"Количество базисных функций ({basis.Length}) не совпадает с количеством степеней свободы ({dof.Length}).");
        }

        Vector2D localGradient = Vector2D.Zero;

        for (int localDof = 0; localDof < dof.Length; localDof++)
        {
            int globalDof = dof[localDof];

            if (globalDof >= solution.Length || globalDof < 0)
            {
                throw new ArgumentOutOfRangeException(nameof(solution), $"Глобальный индекс степени свободы ({globalDof}) выходит за пределы массива решения (длина {solution.Length}).");
            }

            double q = solution[globalDof];

            // производные базисной функции по локлаьным координатам
            // basisDerivative.X = dψ/dξ
            // basisDerivative.Y = dψ/dη
            Vector2D basisDerivative = basis[localDof].Derivatives(localPoint);

            localGradient += q * basisDerivative;
        }

        // localGradient.X = du/dξ
        // localGradient.Y = du/dη
        double uξ = localGradient.X;
        double uη = localGradient.Y;

        var inverseJacoby = element.Geometry.MasterElementCoordinateSystem.InverseJacoby();

        // производные локлаьных координат по физическим:
        // ξx = dξ/dx, ξy = dξ/dy
        // ηx = dη/dx, ηy = dη/dy
        double ξx = inverseJacoby[0, 0, localPoint];
        double ξy = inverseJacoby[0, 1, localPoint];
        double ηx = inverseJacoby[1, 0, localPoint];
        double ηy = inverseJacoby[1, 1, localPoint];

        double ux = uξ * ξx + uη * ηx;
        double uy = uξ * ξy + uη * ηy;

        return new Vector2D(ux, uy);
    }

    /// <summary>
    /// Вычисляет смешанную производную исходного КЭ-решения
    /// по локальным координатам элемента: uξη = d^2(u)/dξdη.
    /// </summary>
    /// <remarks>
    /// Этот метод нужен для построения эрмитова сглажевания :).
    /// </remarks>
    public double EvaluateLocalMixedDerivative(double ξ, double η, ReadOnlySpan<double> solution, IFiniteElement<Vector2D> element)
    {
        if (element is null)
        {
            throw new ArgumentNullException(nameof(element));
        }

        ValidateLocalPoint(ξ, η, element);

        if (element.Geometry.Vertices.Length != 4)
        {
            throw new NotSupportedException("Вычисление uξη сейчас поддерживается только для четырехугольных элементов.");
        }

        const double h = 1e-5;

        bool canUseCentralDifference =
            ξ - h >= 0.0 &&
            ξ + h <= 1.0 &&
            η - h >= 0.0 &&
            η + h <= 1.0;

        if (canUseCentralDifference)
        {
            double uPlusPlus = Evaluate(ξ + h, η + h, solution, element);
            double uPlusMinus = Evaluate(ξ + h, η - h, solution, element);
            double uMinusPlus = Evaluate(ξ - h, η + h, solution, element);
            double uMinusMinus = Evaluate(ξ - h, η - h, solution, element);

            return (uPlusPlus - uPlusMinus - uMinusPlus + uMinusMinus) / (4.0 * h * h);
        }

        double ξDirection = ξ <= h ? 1.0 : -1.0;
        double ηDirection = η <= h ? 1.0 : -1.0;

        double ξShifted = ξ + ξDirection * h;
        double ηShifted = η + ηDirection * h;

        double u11 = Evaluate(ξShifted, ηShifted, solution, element);
        double u10 = Evaluate(ξShifted, η, solution, element);
        double u01 = Evaluate(ξ, ηShifted, solution, element);
        double u00 = Evaluate(ξ, η, solution, element);

        return (u11 - u10 - u01 + u00) / (ξDirection * ηDirection * h * h);
    }

    /// <summary>
    /// Вычисляет сплайновое решение по указанным локальным координатам в пределах одного конечного элемента
    /// </summary>
    /// <remarks>
    /// Возвращаемая SplineSample2D содержит как локальные (ξ, η), так и глобальные (X, Y) координаты, а также
    /// вычисленное значение решения в этой точке. Этот метод потмо будет использоан в обработке и визуализации решений.
    /// </remarks>
    /// <param name="ξ">Координата ξ в локальной системе элемента</param>
    /// <param name="η">Координата η в локальной системе элемента</param>
    /// <param name="solution">Массив значений решения для всех степеней свободы</param>
    /// <param name="element">Элемент конечного элемента, в котором вычисляется значение</param>
    /// <returns>
    /// Экземпляр SplineSample2D, содержащий локальные координаты, соответствующие глобальные координаты и вычисленное значение
    /// solution в указанной точке.
    /// </returns>
    public SplineSample2D EvaluateSample(double ξ, double η, ReadOnlySpan<double> solution, IFiniteElement<Vector2D> element)
    {
        ValidateLocalPoint(ξ, η, element); // он вызывается еще Evaluate, но пусть будет, от ошибок в globalPoint.
        var localPoint = new Vector2D(ξ, η);
        var globalPoint = element.Geometry.MasterElementCoordinateSystem.InverseTransform(localPoint);
        double value = Evaluate(ξ, η, solution, element);

        return new SplineSample2D(
            ξ: ξ,
            η: η,
            X: globalPoint.X,
            Y: globalPoint.Y,
            Value: value
        );
            
    }

    /// <summary>
    /// Вычисляет значения двумерной сплайн-функции на равномерной сетке внутри конечного элемента.
    /// </summary>
    /// <remarks>
    /// в будущем пир отрисовке будет (вероятно) рисоватья градиент(цветом) и для верного перехода можно разбивать КЭ
    /// на более мелкие части, а не рисовать по узлам КЭ. 
    /// </remarks>
    /// <param name="solution">Вектор коэффициентов решения, используемый для вычисления значений сплайна.</param>
    /// <param name="element">Конечный элемент, в котором производится вычисление значений сплайна.</param>
    /// <param name="subdivision">Количество разбиений по каждой координате для построения сетки. Должно быть положительным целым числом.</param>
    /// <returns>
    /// Список образцов сплайна, вычисленных в узлах равномерной сетки внутри элемента.
    /// Размер списка равен (subdivision + 1) × (subdivision + 1).
    /// </returns>
    /// <exception cref="ArgumentOutOfRangeException">Выбрасывается, если значение параметра subdivision меньше или равно нулю.</exception>
    public List<SplineSample2D> EvaluateGrid(ReadOnlySpan<double> solution, IFiniteElement<Vector2D> element, int subdivision)
    {
        if (element is null)
        {
            throw new ArgumentNullException(nameof(element));
        }

        if (subdivision <= 0)
        {
            throw new ArgumentOutOfRangeException(nameof(subdivision), "Деление должно быть положительным целым числом.");
        }

        int vertexCount = element.Geometry.Vertices.Length;

        return vertexCount switch
        {
            3 => EvaluateTriangleGrid(solution, element, subdivision),
            4 => EvaluateQuadrangleGrid(solution, element, subdivision),
            _ => throw new NotSupportedException($"Поддерживаются только треугольные и четырехугольные элементы. Количество вершин: {vertexCount}.")
        };
    }

    private List<SplineSample2D> EvaluateQuadrangleGrid(ReadOnlySpan<double> solution, IFiniteElement<Vector2D> element, int subdivision)
    {
        var samples = new List<SplineSample2D>((subdivision + 1) * (subdivision + 1));

        for (int j = 0; j <= subdivision; j++)
        {
            double η = (double)j / subdivision;

            for (int i = 0; i <= subdivision; i++)
            {
                double ξ = (double)i / subdivision;
                samples.Add(EvaluateSample(ξ, η, solution, element));
            }
        }

        return samples;
    }

    private List<SplineSample2D> EvaluateTriangleGrid(ReadOnlySpan<double> solution, IFiniteElement<Vector2D> element, int subdivision)
    {
        int pointCount = (subdivision + 1) * (subdivision + 2) / 2;
        var samples = new List<SplineSample2D>(pointCount);

        for (int j = 0; j <= subdivision; j++)
        {
            double η = (double)j / subdivision;

            for (int i = 0; i <= subdivision - j; i++)
            {
                double ξ = (double)i / subdivision;
                samples.Add(EvaluateSample(ξ, η, solution, element));
            }
        }

        return samples;
    }

    /// <summary>
    /// Валидация локальных координат (ξ, η) для шаблонного квадрата [0; 1] x [0; 1].
    /// </summary>
    /// <param name="ξ">Локальная координата ξ в пределах элемента.</param>
    /// <param name="η">Локальная координата η в пределах элемента.</param>
    /// <exception cref="ArgumentOutOfRangeException">Выбрасывается, если локальная точка находится за пределами [0; 1] x [0; 1].</exception>
    private static void ValidateLocalPoint(double ξ, double η, IFiniteElement<Vector2D> element)
    {
        const double eps = 1e-12;

        if (double.IsNaN(ξ) || double.IsNaN(η))
        {
            throw new ArgumentOutOfRangeException($"Локальная точка ({ξ}, {η}) содержит NaN.");
        }

        int vertexCount = element.Geometry.Vertices.Length;

        if (vertexCount == 3)
        {
            if (ξ < -eps || η < -eps || ξ + η > 1.0 + eps)
            {
                throw new ArgumentOutOfRangeException($"Локальная точка ({ξ}, {η}) должна принадлежать шаблонному треугольнику.");
            }

            return;
        }

        if (vertexCount == 4)
        {
            if (ξ < -eps || ξ > 1.0 + eps || η < -eps || η > 1.0 + eps)
            {
                throw new ArgumentOutOfRangeException($"Локальная точка ({ξ}, {η}) должна принадлежать [0; 1] x [0; 1].");
            }

            return;
        }

        throw new NotSupportedException($"Поддерживаются только треугольные и четырехугольные элементы. Количество вершин: {vertexCount}.");
    }
}
