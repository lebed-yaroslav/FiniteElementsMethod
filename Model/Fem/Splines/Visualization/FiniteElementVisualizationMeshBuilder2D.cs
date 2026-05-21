using Model.Fem.Elements;
using Model.Fem.Mesh;
using static Model.Fem.Splines.FiniteElementAddingToMesh;
using Telma;

namespace Model.Fem.Splines;

/// <summary>
/// "Разбиватель четырехугольников 3000"
/// v01 ----- v11
///  | \     / |
///  |  \   /  |
///  |    S    |
///  |  /   \  |
///  | /     \ |
/// v00 ----- v10
/// 
/// треугольники 
/// (v00, v10, S)
/// (v10, v11, S)
/// (v11, v01, S)
/// (v01, v00, S)
/// 
/// строит треугольную сетку для визуализации сплайна
/// </summary> 
public sealed class FiniteElementVisualizationMeshBuilder2D
{
    private readonly FiniteElementFieldEvaluator2D _evaluator;

    /// <summary>
    /// builder со стандартным вычислителем сплайна
    /// </summary>
    public FiniteElementVisualizationMeshBuilder2D() : this(new FiniteElementFieldEvaluator2D())
    {
    }

    /// <summary>
    /// builder с переданным вычислителем сплайна
    /// </summary>
    /// <param name="evaluator"> Объект, который считает значение поля в локальной точке конечного элемента. </param>
    public FiniteElementVisualizationMeshBuilder2D(FiniteElementFieldEvaluator2D evaluator)
    {
        _evaluator = evaluator ?? throw new ArgumentNullException(nameof(evaluator));
    }

    /// <summary>
    /// строит визуализационную треугольную сетку по исходной КЭ сетке
    /// </summary>
    /// <param name="mesh">сетка </param>
    /// <param name="solution"> Вектор решения, полученный после решения СЛАУ </param>
    /// <param name="subdivision">количество разбиений каждого конечного элемента по локальным координатам </param>
    /// <returns>Визуализационная сетка, содержащая вершины и треугольники.</returns>
    public VisualizationMesh2D BuildMesh(IMesh<Vector2D> mesh, ReadOnlySpan<double> solution, int subdivision)
    {
        if (mesh is null)
        {
            throw new ArgumentNullException(nameof(mesh));
        }

        return BuildMesh(mesh.FiniteElements, solution, subdivision);
    }
    /// <summary> Строит визуализационную треугольную сетку по набору КЭ</summary>
    /// <param name="elements">Набор КЭ </param>
    /// <param name="solution"> Вектор решения, полученный после решения СЛАУ </param>
    /// <param name="subdivision">количество разбиений каждого конечного элемента по локальным координатам </param>
    /// <returns>Визуализационная сетка, содержащая вершины и треугольники.</returns>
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

        var result = new VisualizationMesh2D
        {
            Subdivision = subdivision,
        };
        int sourceElementId = 0;

        foreach (var element in elements)
        {
            AddElement(result, sourceElementId, element, solution, subdivision);
            sourceElementId++;
        }

        return result;
    }

    /// <summary>
    /// Добавляет в визуализационную сетку вершины и треугольники одного конечного элемента.
    /// </summary>
    /// <param name="mesh"> Визуализационная сетка, в которую добавляются новые данные </param>
    /// <param name="sourceElementId"> Номер исходного конечного элемента. </param>
    /// <param name="element">Конечный элемент, который разбивается на треугольники.</param>
    /// <param name="solution"> Вектор решения, по которому вычисляются значения поля. </param>
    /// <param name="subdivision"> Количество разбиений элемента по локальным координатам.</param>
    private void AddElement(VisualizationMesh2D mesh, int sourceElementId, IFiniteElement<Vector2D> element, ReadOnlySpan<double> solution, int subdivision)
    {
        int vertexCount = element.Geometry.Vertices.Length;

        switch (vertexCount)
        {
            case 3:
                AddTriangleElement(mesh, sourceElementId, element, solution, subdivision, _evaluator);
                break;

            case 4:
                AddQuadrangleElement(mesh, sourceElementId, element, solution, subdivision, _evaluator);
                break;

            default:
                throw new NotSupportedException($"Поддерживаются только треугольные и четырехугольные элементы. Количество вершин: {vertexCount}.");
        }
    }
}
