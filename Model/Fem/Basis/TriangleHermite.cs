using Telma;

namespace Model.Fem.Basis;

public static partial class TriangleBasis
{
    public static class Hermite
    {
        /// <summary>
        /// Кубический эрмитов базис на шаблонном треугольнике.
        ///
        /// Локальные координаты вершин:
        /// v0 = (0, 0), v1 = (1, 0), v2 = (0, 1).
        ///
        /// Барицентрические координаты:
        /// L1 = ξ, L2 = η, L3 = 1 - ξ - η.
        /// Для вершины v0 используется L3, для v1 — L1, для v2 — L2.
        ///
        /// Порядок функций:
        /// 0: u  в вершине v0 = (0, 0)
        /// 1: uξ в вершине v0 = (0, 0)
        /// 2: uη в вершине v0 = (0, 0)
        /// 3: u  в вершине v1 = (1, 0)
        /// 4: uξ в вершине v1 = (1, 0)
        /// 5: uη в вершине v1 = (1, 0)
        /// 6: u  в вершине v2 = (0, 1)
        /// 7: uξ в вершине v2 = (0, 1)
        /// 8: uη в вершине v2 = (0, 1)
        /// 9: u  в центре треугольника = (1/3, 1/3)
        /// </summary>
        public static readonly IBasisFunction2D[] P3 =
        [
            new TriangleHermiteP3(0),
            new TriangleHermiteP3(1),
            new TriangleHermiteP3(2),
            new TriangleHermiteP3(3),
            new TriangleHermiteP3(4),
            new TriangleHermiteP3(5),
            new TriangleHermiteP3(6),
            new TriangleHermiteP3(7),
            new TriangleHermiteP3(8),
            new TriangleHermiteP3(9)
        ];
    }

    /// <summary>
    /// Одна функция кубического эрмитова базиса треугольника.
    /// Формулы записаны через L1, L2, L3.
    /// </summary>
    private readonly struct TriangleHermiteP3 : IBasisFunction2D
    {
        private const int FunctionCount = 10;

        private readonly int _index;

        public TriangleHermiteP3(int index)
        {
            if (index < 0 || index >= FunctionCount)
            {
                throw new ArgumentOutOfRangeException(nameof(index));
            }

            _index = index;
        }

        public double Value(Vector2D localCoords)
        {
            double l1 = L1.Value(localCoords); // ξ
            double l2 = L2.Value(localCoords); // η
            double l3 = L3.Value(localCoords); // 1 - ξ - η

            return _index switch
            {   // тут формулы короче, т.к на x = {0;1} или y = {0;1} многие члены обнуляются
                0 => VertexValue(l3, l1, l2),
                1 => l3 * l1 * (l3 - l2),
                2 => l3 * l2 * (l3 - l1),

                3 => VertexValue(l1, l2, l3),
                4 => l1 * (l2 * (l3 - l1) + l3 * (l2 - l1)),
                5 => l1 * l2 * (l1 - l3),

                6 => VertexValue(l2, l3, l1),
                7 => l1 * l2 * (l2 - l3),
                8 => l2 * (l3 * (l1 - l2) + l1 * (l3 - l2)),

                9 => 27.0 * l1 * l2 * l3,

                _ => throw new ArgumentOutOfRangeException(nameof(_index))
            };
        }

        public Vector2D Derivatives(Vector2D localCoords)
        {
            (double ξ, double η) = localCoords;

            double ξ2 = ξ * ξ;
            double η2 = η * η;
            double ξη = ξ * η;

            return _index switch
            {
                // эт расписанные через ξ, η формулы для производных от функции в вершине v0, т.е. от VertexValue(l3, l1, l2) и так дальше для кажлй вершиын
                0 => new(
                    -6.0 * ξ - 13.0 * η + 6.0 * ξ2 + 26.0 * ξη + 13.0 * η2,
                    -13.0 * ξ - 6.0 * η + 13.0 * ξ2 + 26.0 * ξη + 6.0 * η2),

                1 => new(
                    1.0 - 4.0 * ξ - 3.0 * η + 3.0 * ξ2 + 6.0 * ξη + 2.0 * η2,
                    -3.0 * ξ + 3.0 * ξ2 + 4.0 * ξη),

                2 => new(
                    -3.0 * η + 4.0 * ξη + 3.0 * η2,
                    1.0 - 3.0 * ξ - 4.0 * η + 2.0 * ξ2 + 6.0 * ξη + 3.0 * η2),

                3 => new(
                    6.0 * ξ - 7.0 * η - 6.0 * ξ2 + 14.0 * ξη + 7.0 * η2,
                    -7.0 * ξ + 7.0 * ξ2 + 14.0 * ξη),

                4 => new(
                    -2.0 * ξ + 2.0 * η + 3.0 * ξ2 - 4.0 * ξη - 2.0 * η2,
                    2.0 * ξ - 2.0 * ξ2 - 4.0 * ξη),

                5 => new(
                    -η + 4.0 * ξη + η2,
                    -ξ + 2.0 * ξ2 + 2.0 * ξη),

                6 => new(
                    -7.0 * η + 14.0 * ξη + 7.0 * η2,
                    -7.0 * ξ + 6.0 * η + 7.0 * ξ2 + 14.0 * ξη - 6.0 * η2),

                7 => new(
                    -η + 2.0 * ξη + 2.0 * η2,
                    -ξ + ξ2 + 4.0 * ξη),

                8 => new(
                    2.0 * η - 4.0 * ξη - 2.0 * η2,
                    2.0 * ξ - 2.0 * η - 2.0 * ξ2 - 4.0 * ξη + 3.0 * η2),

                9 => new(
                    27.0 * η - 54.0 * ξη - 27.0 * η2,
                    27.0 * ξ - 27.0 * ξ2 - 54.0 * ξη),

                _ => throw new ArgumentOutOfRangeException(nameof(_index))
            };
        }

        /// <summary>
        /// Базисная функция значения в вершине:
        /// H_i = Li * (3Li - 2Li^2 - 7LjLk).
        /// </summary>
        private static double VertexValue(double li, double lj, double lk)
        {
            return li * (3.0 * li - 2.0 * li * li - 7.0 * lj * lk);
        }
    }
}
