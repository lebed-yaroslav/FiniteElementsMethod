using Model.Fem.Elements;
using Model.Fem.Mesh;
using Model.Fem.Splines.HermiteElementData2D;
using Telma;
using static Model.Fem.Splines.FiniteElementAddingToMesh;

namespace Model.Fem.Splines;

/// <summary>
/// Строит сглаженное представление конечноэлементного решения через эрмитовы патчи.
/// </summary>
/// <remarks>
/// Исходное решение может быть получено на другом базисе. Builder берет значения и
/// производные исходного КЭ-решения в вершинах, после чего строит сглаженное
/// эрмитово представление и дискретизирует его в треугольную визуализационную сетку.
/// </remarks>
public sealed class HermiteSmoothingBuilder2D // такое смешное слово, этот ваш смузинг
{
    private readonly FiniteElementFieldEvaluator2D _fieldEvaluator;
    // потом нормальные xml-комментарий сделаю. пока заглушки <summary>
    /// <summary>
    /// Builder со стандартным вычислителем КЭ-поля.
    /// </summary>
    public HermiteSmoothingBuilder2D() : this(new FiniteElementFieldEvaluator2D())
    {
    }

    /// <summary>
    /// Builder с переданным вычислителем КЭ-поля.
    /// </summary>
    public HermiteSmoothingBuilder2D(FiniteElementFieldEvaluator2D fieldEvaluator)
    {
        _fieldEvaluator = fieldEvaluator ?? throw new ArgumentNullException(nameof(fieldEvaluator));
    }

    /// <summary>
    /// Строит сглаженную эрмитову визуализационную сетку по исходной КЭ-сетке.
    /// </summary>
    public VisualizationMesh2D BuildMesh(IMesh<Vector2D> mesh, ReadOnlySpan<double> solution, int subdivision)
    {
        if (mesh is null)
        {
            throw new ArgumentNullException(nameof(mesh));
        }

        return BuildMesh(mesh.FiniteElements, solution, subdivision);
    }

    /// <summary>
    /// Строит сглаженную эрмитову визуализационную сетку по набору конечных элементов.
    /// </summary>
    public VisualizationMesh2D BuildMesh(IEnumerable<IFiniteElement<Vector2D>> elements, ReadOnlySpan<double> solution, int subdivision)
    {
        if (elements is null)
        {
            throw new ArgumentNullException(nameof(elements));
        }

        if (subdivision <= 0)
        {
            throw new ArgumentOutOfRangeException(nameof(subdivision), "Деление должно быть положительным целым числом.");
        }

        var elementList = elements.ToList();
        Dictionary<int, HermiteNodeData2D> nodeData = BuildNodeData(elementList, solution);

        var result = new VisualizationMesh2D
        {
            Subdivision = subdivision
        };

        for (int sourceElementId = 0; sourceElementId < elementList.Count; sourceElementId++)
        {
            IFiniteElement<Vector2D> element = elementList[sourceElementId];
            IHermiteElementData2D hermiteElementData = BuildHermiteDataForElement(element, nodeData, solution);

            AddSmoothedElementToMesh(
                result,
                sourceElementId,
                element,
                subdivision,
                hermiteElementData.EvaluateValue);
        }

        return result;
    }

    /// <summary>
    /// Собирает значения u, ux, uy в вершинах исходной сетки.
    /// </summary>
    private Dictionary<int, HermiteNodeData2D> BuildNodeData( IEnumerable<IFiniteElement<Vector2D>> elements, ReadOnlySpan<double> solution)
    {
        var collect = new Dictionary<int, HermiteNodeDataCollector>();

        foreach (IFiniteElement<Vector2D> element in elements)
        {
            int vertexCount = element.Geometry.Vertices.Length;

            if (vertexCount is not 3 and not 4)
            {
                throw new NotSupportedException(
                    $"Эрмитово сглаживание поддерживает только треугольные и четырехугольные элементы. Количество вершин: {vertexCount}.");
            }

            for (int localVertex = 0; localVertex < vertexCount; localVertex++)
            {
                int globalVertex = element.Geometry.Vertices[localVertex];
                Vector2D localPoint = GetElementCorner(element, localVertex);

                double value = _fieldEvaluator.Evaluate(localPoint.X, localPoint.Y, solution, element);
                Vector2D gradient = _fieldEvaluator.EvaluateGradient(localPoint.X, localPoint.Y, solution, element);

                if (!collect.TryGetValue(globalVertex, out HermiteNodeDataCollector? accumulator))
                {
                    accumulator = new HermiteNodeDataCollector();
                    collect.Add(globalVertex, accumulator);
                }

                accumulator.Add(value, gradient.X, gradient.Y);
            }
        }

        var result = new Dictionary<int, HermiteNodeData2D>();

        foreach ((int vertexId, HermiteNodeDataCollector accumulator) in collect)
        {
            result.Add(vertexId, accumulator.ToNodeData());
        }

        return result;
    }

    /// <summary>
    /// Строит эрмитовы данные для одного элемента.
    /// </summary>
    private IHermiteElementData2D BuildHermiteDataForElement( IFiniteElement<Vector2D> element, IReadOnlyDictionary<int, HermiteNodeData2D> nodeData, ReadOnlySpan<double> solution)
    {
        int vertexCount = element.Geometry.Vertices.Length;

        return vertexCount switch
        {
            3 => BuildHermiteDataForTriangleElement(element, nodeData, solution),
            4 => BuildHermiteDataForQuadrangleElement(element, nodeData, solution),
            _ => throw new NotSupportedException(
                $"Эрмитово сглаживание поддерживает только треугольные и четырехугольные элементы. Количество вершин: {vertexCount}.")
        };
    }

    /// <summary>
    /// Строит эрмитовы данные для четырехугольного элемента.
    /// </summary>
    private HermiteQuadrangleElementData2D BuildHermiteDataForQuadrangleElement(IFiniteElement<Vector2D> element, IReadOnlyDictionary<int, HermiteNodeData2D> nodeData,  ReadOnlySpan<double> solution)
    {
        var angles = new HermiteQuadrangleCornerData2D[4];

        for (int localVertex = 0; localVertex < 4; localVertex++)
        {
            int globalVertex = element.Geometry.Vertices[localVertex];

            if (!nodeData.TryGetValue(globalVertex, out HermiteNodeData2D data))
            {
                throw new InvalidOperationException($"Не найдены эрмитовы данные для вершины {globalVertex}.");
            }

            Vector2D localPoint = HermiteQuadrangleElementData2D.GetQuadrangleCorner(localVertex);

            HermiteLocalDerivatives localDerivatives = ConvertGlobalGradientToLocalDerivatives(
                element,
                localPoint,
                data.Ux,
                data.Uy);

            double uξη = _fieldEvaluator.EvaluateLocalMixedDerivative(
                localPoint.X,
                localPoint.Y,
                solution,
                element);

            angles[localVertex] = new HermiteQuadrangleCornerData2D(
                Value: data.Value,
                Uξ: localDerivatives.Uξ,
                Uη: localDerivatives.Uη,
                Uξη: uξη);
        }

        return new HermiteQuadrangleElementData2D(angles);
    }

    /// <summary>
    /// Строит эрмитовы данные для треугольного элемента.
    /// </summary>
    private HermiteTriangleElementData2D BuildHermiteDataForTriangleElement(IFiniteElement<Vector2D> element, IReadOnlyDictionary<int, HermiteNodeData2D> nodeData,  ReadOnlySpan<double> solution)
    {
        var corners = new HermiteTriangleCornerData2D[3];

        for (int localVertex = 0; localVertex < 3; localVertex++)
        {
            int globalVertex = element.Geometry.Vertices[localVertex];

            if (!nodeData.TryGetValue(globalVertex, out HermiteNodeData2D data))
            {
                throw new InvalidOperationException($"Не найдены эрмитовы данные для вершины {globalVertex}.");
            }

            Vector2D localPoint = HermiteTriangleElementData2D.GetTriangleCorner(localVertex);

            HermiteLocalDerivatives localDerivatives = ConvertGlobalGradientToLocalDerivatives(
                element,
                localPoint,
                data.Ux,
                data.Uy);

            corners[localVertex] = new HermiteTriangleCornerData2D(
                Value: data.Value,
                Uξ: localDerivatives.Uξ,
                Uη: localDerivatives.Uη);
        }

        const double centerCoordinate = 1.0 / 3.0;
        double centerValue = _fieldEvaluator.Evaluate(centerCoordinate, centerCoordinate, solution, element);

        return new HermiteTriangleElementData2D(corners, centerValue);
    }

    /// <summary>
    /// Переводит глобальные производные ux, uy в локальные производные uξ, uη.
    /// </summary>
    private static HermiteLocalDerivatives ConvertGlobalGradientToLocalDerivatives( IFiniteElement<Vector2D> element,  Vector2D localPoint,  double ux,  double uy)
    {
        var inverseJacoby = element.Geometry.MasterElementCoordinateSystem.InverseJacoby();

        double ξx = inverseJacoby[0, 0, localPoint];
        double ξy = inverseJacoby[0, 1, localPoint];
        double ηx = inverseJacoby[1, 0, localPoint];
        double ηy = inverseJacoby[1, 1, localPoint];

        double determinant = ξx * ηy - ξy * ηx;

        if (Math.Abs(determinant) < 1e-14)
        {
            throw new InvalidOperationException("Вырожденное отображение элемента.");
        }

        double xξ = ηy / determinant;
        double xη = -ξy / determinant;
        double yξ = -ηx / determinant;
        double yη = ξx / determinant;

        double uξ = ux * xξ + uy * yξ;
        double uη = ux * xη + uy * yη;

        return new HermiteLocalDerivatives(Uξ: uξ, Uη: uη);
    }

    /// <summary>
    /// Возвращает локальные координаты вершины элемента.
    /// </summary>
    private static Vector2D GetElementCorner(IFiniteElement<Vector2D> element, int localVertex)
    {
        return element.Geometry.Vertices.Length switch
        {
            3 => HermiteTriangleElementData2D.GetTriangleCorner(localVertex),
            4 => HermiteQuadrangleElementData2D.GetQuadrangleCorner(localVertex),
            _ => throw new NotSupportedException(
                $"Поддерживаются только треугольные и четырехугольные элементы. Количество вершин: {element.Geometry.Vertices.Length}.")
        };
    }
   
}
