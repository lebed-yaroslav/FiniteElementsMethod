using Model.Fem.Elements;
using Model.Fem.Splines;
using Telma;

namespace UnitTests.Spline;

public sealed class HermiteSmoothingQuadrangleTests
{
    private const double Eps = 1e-6;

    [Fact]
    public void BuildMesh_для_четырехугольника_при_разбиении_1_создает_5_вершин_и_4_треугольника()
    {
        IFiniteElement2D element = CreateBilinearElement(
            new Vector2D(0.0, 0.0),
            new Vector2D(1.0, 0.0),
            new Vector2D(1.0, 1.0),
            new Vector2D(0.0, 1.0));

        double[] solution = CreateSolutionFor(element, LinearFunction);
        var builder = new HermiteSmoothingBuilder2D();

        VisualizationMesh2D mesh = builder.BuildMesh([element], solution, subdivision: 1);

        Assert.Equal(1, mesh.Subdivision);
        Assert.Equal(5, mesh.Vertices.Count);
        Assert.Equal(4, mesh.Triangles.Count);
    }

    [Fact]
    public void BuildMesh_для_четырехугольника_при_разбиении_2_создает_13_вершин_и_16_треугольников()
    {
        IFiniteElement2D element = CreateBilinearElement(
            new Vector2D(0.0, 0.0),
            new Vector2D(1.0, 0.0),
            new Vector2D(1.0, 1.0),
            new Vector2D(0.0, 1.0));

        double[] solution = CreateSolutionFor(element, LinearFunction);
        var builder = new HermiteSmoothingBuilder2D();

        VisualizationMesh2D mesh = builder.BuildMesh([element], solution, subdivision: 2);

        Assert.Equal(2, mesh.Subdivision);
        Assert.Equal(13, mesh.Vertices.Count);
        Assert.Equal(16, mesh.Triangles.Count);
    }

    [Fact]
    public void BuildMesh_для_четырехугольника_при_разбиении_1_создает_ожидаемые_треугольники()
    {
        IFiniteElement2D element = CreateBilinearElement(
            new Vector2D(0.0, 0.0),
            new Vector2D(1.0, 0.0),
            new Vector2D(1.0, 1.0),
            new Vector2D(0.0, 1.0));

        double[] solution = CreateSolutionFor(element, LinearFunction);
        var builder = new HermiteSmoothingBuilder2D();

        VisualizationMesh2D mesh = builder.BuildMesh([element], solution, subdivision: 1);

        Assert.Equal(new VisualizationTriangle2D(0, 0, 0, 1, 4), mesh.Triangles[0]);
        Assert.Equal(new VisualizationTriangle2D(1, 0, 1, 3, 4), mesh.Triangles[1]);
        Assert.Equal(new VisualizationTriangle2D(2, 0, 3, 2, 4), mesh.Triangles[2]);
        Assert.Equal(new VisualizationTriangle2D(3, 0, 2, 0, 4), mesh.Triangles[3]);
    }

    [Fact]
    public void BuildMesh_на_билинейном_четырехугольнике_воспроизводит_линейное_поле()
    {
        IFiniteElement2D element = CreateBilinearElement(
            new Vector2D(0.0, 0.0),
            new Vector2D(1.0, 0.0),
            new Vector2D(1.0, 1.0),
            new Vector2D(0.0, 1.0));

        double[] solution = CreateSolutionFor(element, LinearFunction);
        var builder = new HermiteSmoothingBuilder2D();

        VisualizationMesh2D mesh = builder.BuildMesh([element], solution, subdivision: 2);

        foreach (VisualizationVertex2D vertex in mesh.Vertices)
        {
            AssertClose(LinearFunction(vertex.X, vertex.Y), vertex.Value);
        }
    }

    [Fact]
    public void BuildMesh_на_растянутом_четырехугольнике_правильно_переводит_производные_в_локальные()
    {
        IFiniteElement2D element = CreateBilinearElement(
            new Vector2D(2.0, 3.0),
            new Vector2D(6.0, 3.0),
            new Vector2D(6.0, 5.0),
            new Vector2D(2.0, 5.0));

        double[] solution = CreateSolutionFor(element, LinearFunction);
        var builder = new HermiteSmoothingBuilder2D();

        VisualizationMesh2D mesh = builder.BuildMesh([element], solution, subdivision: 1);

        VisualizationVertex2D center = mesh.Vertices[4];

        AssertClose(4.0, center.X);
        AssertClose(4.0, center.Y);
        AssertClose(LinearFunction(center.X, center.Y), center.Value);
    }

    [Fact]
    public void BuildMesh_индексы_треугольников_не_выходят_за_границы_списка_вершин()
    {
        IFiniteElement2D element = CreateBilinearElement(
            new Vector2D(0.0, 0.0),
            new Vector2D(1.0, 0.0),
            new Vector2D(1.0, 1.0),
            new Vector2D(0.0, 1.0));

        double[] solution = CreateSolutionFor(element, LinearFunction);
        var builder = new HermiteSmoothingBuilder2D();

        VisualizationMesh2D mesh = builder.BuildMesh([element], solution, subdivision: 2);

        foreach (VisualizationTriangle2D triangle in mesh.Triangles)
        {
            Assert.True(triangle.V0 >= 0 && triangle.V0 < mesh.Vertices.Count);
            Assert.True(triangle.V1 >= 0 && triangle.V1 < mesh.Vertices.Count);
            Assert.True(triangle.V2 >= 0 && triangle.V2 < mesh.Vertices.Count);
        }
    }

    [Fact]
    public void BuildMesh_для_двух_четырехугольников_сохраняет_SourceElementId()
    {
        Vector2D[] points =
        [
            new(0.0, 0.0),
            new(1.0, 0.0),
            new(2.0, 0.0),
            new(0.0, 1.0),
            new(1.0, 1.0),
            new(2.0, 1.0)
        ];

        var mesh = new Mesh2D();

        foreach (Vector2D point in points)
        {
            mesh.AddVertex(point);
        }

        IFiniteElement2D firstElement = mesh.AddElement(
            FiniteElements.Quadrangle.Bilinear,
            vertices: [0, 1, 4, 3],
            materialIndex: 0);

        IFiniteElement2D secondElement = mesh.AddElement(
            FiniteElements.Quadrangle.Bilinear,
            vertices: [1, 2, 5, 4],
            materialIndex: 0);

        SetVertexDofsByGlobalVertex(firstElement);
        SetVertexDofsByGlobalVertex(secondElement);

        double[] solution = CreateSolutionFor(points, LinearFunction);
        var builder = new HermiteSmoothingBuilder2D();

        VisualizationMesh2D visualizationMesh = builder.BuildMesh(
            [firstElement, secondElement],
            solution,
            subdivision: 1);

        Assert.Equal(10, visualizationMesh.Vertices.Count);
        Assert.Equal(8, visualizationMesh.Triangles.Count);

        Assert.All(visualizationMesh.Vertices.Take(5), vertex => Assert.Equal(0, vertex.SourceElementId));
        Assert.All(visualizationMesh.Vertices.Skip(5), vertex => Assert.Equal(1, vertex.SourceElementId));

        Assert.All(visualizationMesh.Triangles.Take(4), triangle => Assert.Equal(0, triangle.SourceElementId));
        Assert.All(visualizationMesh.Triangles.Skip(4), triangle => Assert.Equal(1, triangle.SourceElementId));
    }

    [Fact]
    public void BuildMesh_выбрасывает_исключение_если_разбиение_не_положительное()
    {
        IFiniteElement2D element = CreateBilinearElement(
            new Vector2D(0.0, 0.0),
            new Vector2D(1.0, 0.0),
            new Vector2D(1.0, 1.0),
            new Vector2D(0.0, 1.0));

        double[] solution = CreateSolutionFor(element, LinearFunction);
        var builder = new HermiteSmoothingBuilder2D();

        Assert.Throws<ArgumentOutOfRangeException>(
            () => builder.BuildMesh([element], solution, subdivision: 0));
    }

    private static IFiniteElement2D CreateBilinearElement(
        Vector2D p00,
        Vector2D p10,
        Vector2D p11,
        Vector2D p01)
    {
        var mesh = new Mesh2D();

        mesh.AddVertex(p00);
        mesh.AddVertex(p10);
        mesh.AddVertex(p11);
        mesh.AddVertex(p01);

        IFiniteElement2D element = mesh.AddElement(
            FiniteElements.Quadrangle.Bilinear,
            vertices: [0, 1, 2, 3],
            materialIndex: 0);

        SetVertexDofsByGlobalVertex(element);

        return element;
    }

    private static void SetVertexDofsByGlobalVertex(IFiniteElement2D element)
    {
        for (int localVertex = 0; localVertex < 4; localVertex++)
        {
            int globalVertex = element.Geometry.Vertices[localVertex];
            element.DOF.SetVertexDof(localVertex, 0, globalVertex);
        }
    }

    private static double[] CreateSolutionFor(IFiniteElement2D element, Func<double, double, double> u)
    {
        double[] solution = new double[element.Geometry.Mesh.VertexCount];

        for (int vertex = 0; vertex < element.Geometry.Mesh.VertexCount; vertex++)
        {
            Vector2D point = element.Geometry.Mesh[vertex];
            solution[vertex] = u(point.X, point.Y);
        }

        return solution;
    }

    private static double[] CreateSolutionFor(Vector2D[] points, Func<double, double, double> u)
    {
        var solution = new double[points.Length];

        for (int i = 0; i < points.Length; i++)
        {
            solution[i] = u(points[i].X, points[i].Y);
        }

        return solution;
    }

    private static void AssertClose(double expected, double actual)
    {
        Assert.True(
            Math.Abs(expected - actual) <= Eps,
            $"Expected {expected}, actual {actual}, difference {Math.Abs(expected - actual)}.");
    }

    private static double LinearFunction(double x, double y) => 3.0 + 2.0 * x - y;
}
