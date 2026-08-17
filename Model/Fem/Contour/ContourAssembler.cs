using Telma;

namespace Model.Fem.Contours
{
    // FIX: вышло очень громоздко, нужно придумать, как упростить
    /// <summary>
    /// Класс для сборки контурных линий из сегментов контура.
    /// </summary>
    public static class ContourAssembler
    {
        /// <summary>
        /// Собирает контурные линии из сегментов контура, группируя их по уровню и формируя полилинии.
        /// </summary>
        /// <param name="segments">Список сегментов контура</param>
        /// <returns>Список собранных контурных линий</returns>
        public static IReadOnlyList<ContourPolyline> Assemble(IReadOnlyList<ContourSegment> segments)
        {

            var groups = segments.GroupBy(segment => segment.Level);

            var result = new List<ContourPolyline>();
            int polylineId = 0;

            foreach (var group in groups)
            { 
                double level = group.Key;
                List<ContourSegment> levelSegments = group.ToList();

                Dictionary<PointKey, List<int>> pointToSegments = new();
                
                // этот цикл формирует словраь, где ключ - точка, список - сегменты к котроым принадлежит эта точка
                for(int i = 0; i < levelSegments.Count; i++)
                {
                    ContourSegment segment = levelSegments[i];

                    var keyA = CreateKey(segment.A);
                    var keyB = CreateKey(segment.B);

                    if(!pointToSegments.ContainsKey(keyA))
                    {
                        pointToSegments[keyA] = new List<int>();
                    }

                    if(!pointToSegments.ContainsKey(keyB))
                    {
                        pointToSegments[keyB] = new List<int>();
                    }

                    pointToSegments[keyA].Add(i);
                    pointToSegments[keyB].Add(i);
                }

                var used = new bool[levelSegments.Count];

                while(true)
                {
                    int startIndex = FindUnusedSegment(levelSegments, used);

                    if(startIndex == -1)
                    {
                        break;
                    }

                    ContourSegment startSegment = levelSegments[startIndex];

                    var points = new List<Vector2D> 
                    { 
                        startSegment.A,
                        startSegment.B
                    };
                    used[startIndex] = true;

                    ExtendForward(points, levelSegments, pointToSegments, used);
                    ExtendBackward(points, levelSegments, pointToSegments, used);

                    var firstKey = CreateKey(points[0]);
                    var lastKey = CreateKey(points[^1]);

                    var isClosed = firstKey.Equals(lastKey);

                    if (isClosed) // надо удалить последнюю, если замкнуто
                    {
                        points.RemoveAt(points.Count - 1);
                    }

                    result.Add(new ContourPolyline(
                        polylineId,
                        level,
                        points,
                        isClosed
                    ));

                    polylineId++; // почему-то я не удивлен, что забыл эту важную строчку и потратил довольно не мало времени, чтоыб понять, почему же список битый получается 
                }
            }
            


            return result;
        }


        private const double Eps = 1e-10;
        /// <summary>
        /// Создает ключ для точки с учетом точности Eps.
        /// </summary>
        /// <param name="point">Начальная точка</param>
        /// <returns>Ключ точки</returns>
        private static PointKey CreateKey(Vector2D point)
        {
            return new PointKey(
                (long)Math.Round(point.X / Eps),
                (long)Math.Round(point.Y / Eps)
            );
        }
        /// <summary>
        /// Ищит первый сегмент который еще не был использован.
        /// </summary>
        /// <param name="segments">Список сегментов</param>
        /// <param name="used">Массив использованных сегментов</param>
        /// <returns>Индекс первого неиспользованного сегмента</returns>
        private static int FindUnusedSegment(
            IReadOnlyList<ContourSegment> segments,
            bool[] used)
        {
            for (int i = 0; i < segments.Count; i++)
            {
                if (!used[i])
                    return i;
            }

            return -1;
        }
        /// <summary>
        /// Расширяет полилинию вперед, добавляя сегменты, которые соединяются с последней точкой.
        /// </summary>
        /// <param name="points">Список точек полилинии</param>
        /// <param name="segments">Список сегментов</param>
        /// <param name="pointToSegments">Словарь, связывающий точки с индексами сегментов</param>
        /// <param name="used">Массив использованных сегментов</param>
        private static void ExtendForward(
            List<Vector2D> points,
            IReadOnlyList<ContourSegment> segments,
            Dictionary<PointKey, List<int>> pointToSegments,
            bool[] used)
        {
            Extend(points, segments, pointToSegments, used, forward: true);
        }
        /// <summary>
        /// Расширяет полилинию назад, добавляя сегменты, которые соединяются с первой точкой.
        /// </summary>
        /// <param name="points">Список точек полилинии</param>
        /// <param name="segments">Список сегментов</param>
        /// <param name="pointToSegments">Словарь, связывающий точки с индексами сегментов</param>
        /// <param name="used">Массив использованных сегментов</param>
        private static void ExtendBackward(
            List<Vector2D> points,
            IReadOnlyList<ContourSegment> segments,
            Dictionary<PointKey, List<int>> pointToSegments,
            bool[] used)
        {
            Extend(points, segments, pointToSegments, used, forward: false);
        }
        /// <summary>
        /// Расширяет полилинию в указанном направлении (вперед или назад), добавляя сегменты, которые соединяются с текущей точкой.
        /// </summary>
        /// <param name="points">Список точек полилинии</param>
        /// <param name="segments">Список сегментов</param>
        /// <param name="pointToSegments">Словарь, связывающий точки с индексами сегментов</param>
        /// <param name="used">Массив использованных сегментов</param>
        /// <param name="forward">Направление расширения (true - вперед, false - назад)</param>
        private static void Extend(
            List<Vector2D> points,
            IReadOnlyList<ContourSegment> segments,
            Dictionary<PointKey, List<int>> pointToSegments,
            bool[] used,
            bool forward)
        {
            while (true)
            {
                var currentPoint = forward ? points[^1] : points[0];
                var currentKey = CreateKey(currentPoint);
                // Получаем список сегментов, соединенных с текущей точкой
                if (!pointToSegments.TryGetValue(currentKey, out var connectedSegments))
                {
                    break;
                }

                int nextSegmentIndex = FindNextUnusedSegment(connectedSegments, used);

                if (nextSegmentIndex == -1)
                {
                    break;
                }

                var nextSegment = segments[nextSegmentIndex];
                var nextPoint = GetOtherPoint(nextSegment, currentKey);

                used[nextSegmentIndex] = true;

                if (forward)
                {
                    points.Add(nextPoint);
                }
                else
                {
                    points.Insert(0, nextPoint);
                }
            }
        }
        /// <summary>
        /// Ищет следующий неиспользованный сегмент из списка соединенных сегментов.
        /// </summary>
        /// <param name="connectedSegments">Список индексов сегментов, соединенных с текущей точкой</param>
        /// <param name="used">Массив использованных сегментов</param>
        /// <returns>Индекс следующего неиспользованного сегмента или -1, если таких нет</returns>
        private static int FindNextUnusedSegment(
            List<int> connectedSegments,
            bool[] used)
        {
            foreach (var segmentIndex in connectedSegments)
            {
                if (!used[segmentIndex])
                {
                    return segmentIndex;
                }
            }

            return -1;
        }
        /// <summary>
        /// Возвращает другую точку сегмента, которая соединена с текущей точкой.
        /// </summary>
        /// <param name="segment">Сегмент</param>
        /// <param name="currentKey">Ключ текущей точки</param>
        /// <returns>Другая точка сегмента</returns>
        private static Vector2D GetOtherPoint(
            ContourSegment segment,
            PointKey currentKey)
        {
            var keyA = CreateKey(segment.A);
            var keyB = CreateKey(segment.B);

            if (currentKey.Equals(keyA))
            {
                return segment.B;
            }

            if (currentKey.Equals(keyB))
            {
                return segment.A;
            }

            throw new InvalidOperationException("Сегмент не соединен с текущей точкой.");
        }
    }
}
