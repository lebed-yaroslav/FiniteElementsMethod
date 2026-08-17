using Model.Fem.Splines;
using Telma;

namespace Model.Fem.Contours
{
    /// <summary>
    /// Класс для построения контурных линий на основе визуализационной сетки.
    /// </summary>
    public static class ContourBuilder
    {
        /// <summary>
        /// Строит контурные линии для заданного уровня на основе визуализационной сетки.
        /// </summary>
        /// <param name="mesh">Визуализационная сетка</param>
        /// <param name="level">Уровень контура</param>
        /// <returns>Список сегментов контура</returns>
        public static IReadOnlyList<ContourSegment> Build(VisualizationMesh2D mesh, double level)
        {
            var contourSegments = new List<ContourSegment>();

            foreach (var triangles in mesh.Triangles)
            {
                // A, B, C = вершины треугольника
                var A = mesh.Vertices[triangles.V0];
                var B = mesh.Vertices[triangles.V1];
                var C = mesh.Vertices[triangles.V2];

                // uA, uB, uC = значения поля в вершинах
                var uA = A.Value;
                var uB = B.Value;
                var uC = C.Value;

                // если min(uA, uB, uC) < L < max(uA, uB, uC):
                var min = Math.Min(uA, Math.Min(uB, uC));
                var max = Math.Max(uA, Math.Max(uB, uC));

                if (min < level && level < max)
                {
                    // вычисляем точки пересечения отрезков треугольника с линией уровня
                    var intersectionPoints = new List<Vector2D>();
                    TryGetIntersection(A, B, level, intersectionPoints);
                    TryGetIntersection(B, C, level, intersectionPoints);
                    TryGetIntersection(C, A, level, intersectionPoints);
                    // если найдено две точки пересечения, создаем сегмент контура
                    if (intersectionPoints.Count == 2)
                    {
                        contourSegments.Add(new ContourSegment(
                            level,
                            intersectionPoints[0],
                            intersectionPoints[1]
                        ));
                    }
                }
            }
            return contourSegments;
        }
        
        private const double Eps = 1e-10;
        /// <summary>
        /// Проверяет, пересекает ли отрезок между вершинами v1 и v2 линию уровня level, и если да, добавляет точку пересечения в список intersectionPoints.
        /// </summary>
        /// <param name="v1">Первая вершина отрезка</param>
        /// <param name="v2">Вторая вершина отрезка</param>
        /// <param name="level">Уровень контура</param>
        /// <param name="intersectionPoints">Список точек пересечения</param>
        private static void TryGetIntersection(
            VisualizationVertex2D v1,
            VisualizationVertex2D v2,
            double level,
            List<Vector2D> intersectionPoints)
        {
            var u1 = v1.Value;
            var u2 = v2.Value;

            var d1 = u1 - level; // Расстояние от значения в первой вершине до уровня
            var d2 = u2 - level; // Расстояние от значения во второй вершине до уровня

            var p1 = new Vector2D(v1.X, v1.Y); 
            var p2 = new Vector2D(v2.X, v2.Y);

            // Всё ребро лежит на уровне
            if (Math.Abs(d1) < Eps && Math.Abs(d2) < Eps)
            {
                AddUniquePoint(intersectionPoints, p1);
                AddUniquePoint(intersectionPoints, p2);
                return;
            }

            // Первая вершина лежит на уровне
            if (Math.Abs(d1) < Eps)
            {
                AddUniquePoint(intersectionPoints, p1);
                return;
            }

            // Вторая вершина лежит на уровне
            if (Math.Abs(d2) < Eps)
            {
                AddUniquePoint(intersectionPoints, p2);
                return;
            }

            // Уровень строго между значениями на концах ребра
            if (d1 * d2 < 0)
            {
                var t = (level - u1) / (u2 - u1);

                var x = v1.X + t * (v2.X - v1.X);
                var y = v1.Y + t * (v2.Y - v1.Y);

                AddUniquePoint(intersectionPoints, new Vector2D(x, y));
            }
        }
        /// <summary>
        /// Добавляет точку в список points, если такой точки там ещё нет (с учётом погрешности Eps).
        /// </summary>
        /// <param name="points">Список точек</param>
        /// <param name="point">Точка для добавления</param>
        private static void AddUniquePoint(
            List<Vector2D> points,
            Vector2D point)
        {
            foreach (var existing in points)
            {
                var dx = existing.X - point.X;
                var dy = existing.Y - point.Y;
               
                if (dx * dx + dy * dy < Eps * Eps) return;
            }

            points.Add(point);
        }
    }
}
