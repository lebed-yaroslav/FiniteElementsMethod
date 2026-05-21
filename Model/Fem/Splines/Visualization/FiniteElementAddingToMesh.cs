using Model.Fem.Elements;
using Telma;

namespace Model.Fem.Splines;

/// <summary>
/// Добавляет конечные элементы в визуализационную треугольную сетку.
/// </summary>
public static class FiniteElementAddingToMesh
{
    /// <summary>
    /// Добавляет обычное конечноэлементное поле на четырехугольном элементе.
    /// Значения считаются через исходный базис элемента.
    /// </summary>
    public static void AddQuadrangleElement(VisualizationMesh2D mesh,
        int sourceElementId, IFiniteElement<Vector2D> element,
        ReadOnlySpan<double> solution, int subdivision,
        FiniteElementFieldEvaluator2D evaluator)
    {
        if (evaluator is null)
        {
            throw new ArgumentNullException(nameof(evaluator));
        }

        double[] solutionValues = solution.ToArray(); // не очень хорошо с копированием, потоп может быть придумаю что-тьо получшей

        AddQuadrangleSamples(
            mesh,
            sourceElementId,
            subdivision,
            (ξ, η) => evaluator.EvaluateSample(ξ, η, solutionValues, element));
    }

    /// <summary>
    /// Добавляет конечноэлементное поле на треугольном элементе.
    /// Значения считаются через исходный базис элемента.
    /// </summary>
    public static void AddTriangleElement(VisualizationMesh2D mesh,
        int sourceElementId, IFiniteElement<Vector2D> element,
        ReadOnlySpan<double> solution, int subdivision,
        FiniteElementFieldEvaluator2D evaluator)
    {
        if (evaluator is null)
        {
            throw new ArgumentNullException(nameof(evaluator));
        }

        double[] solutionValues = solution.ToArray(); // костыль.com

        AddTriangleSamples(
            mesh,
            sourceElementId,
            subdivision,
            (ξ, η) => evaluator.EvaluateSample(ξ, η, solutionValues, element));
    }

    /// <summary>
    /// Добавляет сглаженное эрмитово представление одного элемента.
    /// </summary>
    public static void AddSmoothedElementToMesh( VisualizationMesh2D mesh,
        int sourceElementId, IFiniteElement<Vector2D> element,
        int subdivision, Func<double, double, double> valueFactory)
    {
        int vertexCount = element.Geometry.Vertices.Length;

        switch (vertexCount)
        {
            case 3:
                AddSmoothedTriangleElementToMesh(mesh, sourceElementId, element, subdivision, valueFactory);
                break;

            case 4:
                AddSmoothedQuadrangleElementToMesh(mesh, sourceElementId, element, subdivision, valueFactory);
                break;

            default:
                throw new NotSupportedException(
                    $"Эрмитово сглаживание поддерживает только треугольные и четырехугольные элементы. Количество вершин: {vertexCount}.");
        }
    }

    /// <summary>
    /// Добавляет сглаженное эрмитово представление четырехугольного элемента.
    /// </summary>
    public static void AddSmoothedQuadrangleElementToMesh(VisualizationMesh2D mesh,
        int sourceElementId, IFiniteElement<Vector2D> element,
        int subdivision, Func<double, double, double> valueFactory)
    {
        AddQuadrangleSamples(
            mesh,
            sourceElementId,
            subdivision,
            (ξ, η) => CreateSmoothedSample(element, valueFactory, ξ, η));
    }

    /// <summary>
    /// Добавляет сглаженное эрмитово представление треугольного элемента.
    /// </summary>
    public static void AddSmoothedTriangleElementToMesh(VisualizationMesh2D mesh,
        int sourceElementId,IFiniteElement<Vector2D> element,
        int subdivision, Func<double, double, double> valueFactory)
    {
        AddTriangleSamples(
            mesh,
            sourceElementId,
            subdivision,
            (ξ, η) => CreateSmoothedSample(element, valueFactory, ξ, η));
    }

    /// <summary>
    /// Добавляет в сетку дискретизацию четырехугольника.
    /// Каждая маленькая ячейка делится на четыре треугольника через центр.
    /// </summary>
    private static void AddQuadrangleSamples( VisualizationMesh2D mesh,
        int sourceElementId, int subdivision,
        Func<double, double, SplineSample2D> sampleFactory)
    {
        int[,] grid = new int[subdivision + 1, subdivision + 1];

        for (int j = 0; j <= subdivision; j++)
        {
            double η = (double)j / subdivision;

            for (int i = 0; i <= subdivision; i++)
            {
                double ξ = (double)i / subdivision;
                SplineSample2D sample = sampleFactory(ξ, η);

                grid[j, i] = AddVertex(mesh, sourceElementId, sample);
            }
        }

        for (int j = 0; j < subdivision; j++)
        {
            for (int i = 0; i < subdivision; i++)
            {
                int v00 = grid[j, i];
                int v10 = grid[j, i + 1];
                int v01 = grid[j + 1, i];
                int v11 = grid[j + 1, i + 1];

                double ξCenter = (i + 0.5) / subdivision;
                double ηCenter = (j + 0.5) / subdivision;
                SplineSample2D centerSample = sampleFactory(ξCenter, ηCenter);
                int center = AddVertex(mesh, sourceElementId, centerSample);

                AddTriangle(mesh, sourceElementId, v00, v10, center);
                AddTriangle(mesh, sourceElementId, v10, v11, center);
                AddTriangle(mesh, sourceElementId, v11, v01, center);
                AddTriangle(mesh, sourceElementId, v01, v00, center);
            }
        }
    }

    /// <summary>
    /// Добавляет в сетку дискретизацию треугольника.
    /// </summary>
    private static void AddTriangleSamples(VisualizationMesh2D mesh,
        int sourceElementId,int subdivision,
        Func<double, double, SplineSample2D> sampleFactory)
    {
        int[,] grid = new int[subdivision + 1, subdivision + 1];

        for (int j = 0; j <= subdivision; j++)
        {
            double η = (double)j / subdivision;

            for (int i = 0; i <= subdivision - j; i++)
            {
                double ξ = (double)i / subdivision;
                SplineSample2D sample = sampleFactory(ξ, η);

                grid[j, i] = AddVertex(mesh, sourceElementId, sample);
            }
        }

        for (int j = 0; j < subdivision; j++)
        {
            for (int i = 0; i < subdivision - j; i++)
            {
                int v00 = grid[j, i];
                int v10 = grid[j, i + 1];
                int v01 = grid[j + 1, i];

                AddTriangle(mesh, sourceElementId, v00, v10, v01);

                if (i + j < subdivision - 1)
                {
                    int v11 = grid[j + 1, i + 1];
                    AddTriangle(mesh, sourceElementId, v10, v11, v01);
                }
            }
        }
    }

    /// <summary>
    /// Считает координаты и значение сглаженного поля в локальной точке элемента.
    /// </summary>
    private static SplineSample2D CreateSmoothedSample( IFiniteElement<Vector2D> element, Func<double, double, double> valueFactory, double ξ, double η)
    {
        if (valueFactory is null)
        {
            throw new ArgumentNullException(nameof(valueFactory));
        }

        var localPoint = new Vector2D(ξ, η);
        Vector2D globalPoint = element.Geometry.MasterElementCoordinateSystem.InverseTransform(localPoint);
        double value = valueFactory(ξ, η);

        return new SplineSample2D(
            ξ: ξ,
            η: η,
            X: globalPoint.X,
            Y: globalPoint.Y,
            Value: value);
    }

    /// <summary>
    /// Добавляет одну вершину в визуализационную сетку.
    /// </summary>
    private static int AddVertex(VisualizationMesh2D mesh, int sourceElementId, SplineSample2D sample)
    {
        int id = mesh.Vertices.Count;

        mesh.Vertices.Add(new VisualizationVertex2D(
            Id: id,
            SourceElementId: sourceElementId,
            X: sample.X,
            Y: sample.Y,
            Value: sample.Value));

        return id;
    }

    /// <summary>
    /// Добавляет треугольник в визуализационную сетку.
    /// </summary>
    private static void AddTriangle(VisualizationMesh2D mesh, int sourceElementId, int v0, int v1, int v2)
    {
        int id = mesh.Triangles.Count;

        mesh.Triangles.Add(new VisualizationTriangle2D(
            Id: id,
            SourceElementId: sourceElementId,
            V0: v0,
            V1: v1,
            V2: v2));
    }
}
