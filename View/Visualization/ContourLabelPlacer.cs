using System.Globalization;
using Avalonia;
using Avalonia.Controls.Shapes;
using Avalonia.Media;
using Model.Fem.Contours;
using Telma;

namespace App.Visualization;

/// <summary>
/// Выбирает места для подписей на изолиниях.
/// </summary>
public static class ContourLabelPlacer
{
    private sealed record LabelCandidate(
        Point Position,
        double Angle,
        LabelBounds Bounds,
        double DistanceOnPolyline,
        double BendAngle
    );
    /// <summary>
    /// Экранное представление одной контурной полилинии.
    /// </summary>
    internal sealed record ScreenPolylineData(
        int Id,
        double Level,
        IReadOnlyList<Point> Points,
        IReadOnlyList<double> CumulativeLengths,
        double TotalLength,
        bool IsClosed
    );

    /// <summary>
    /// Строит экранные подписи для набора контурных полилиний.
    /// </summary>
    public static IReadOnlyList<ContourLabel> Place(
        IReadOnlyList<ContourPolyline> polylines,
        FieldMapper mapper,
        Size viewport,
        Typeface typeface,
        int contourCount)
    {
        var screenPolylines = new List<ScreenPolylineData>();
        
        foreach(var polyline in polylines)
        {
            var screenPolyline = BuildScreenPolyline(polyline, mapper);

            if (screenPolyline is not null)
            {
                screenPolylines.Add(screenPolyline);
            } 
        }

        var labels = new List<ContourLabel>();

        const double fontSize = 12.0;
        const double horizontalPadding = 4.0;
        const double viewportMargin = 6.0;
        const double labelSpacing = 4.0;

        // при одинаковом качестве подпись останется на 50%
        double[] candidateFractions = { 0.50, 0.25, 0.75 };

        foreach (var polyline in screenPolylines)
        {
            if (polyline.TotalLength <= 1e-12)
            {
                continue;
            }

            string text = polyline.Level.ToString(
                "E4",
                CultureInfo.InvariantCulture);

            var formattedText = new FormattedText(
                text,
                CultureInfo.InvariantCulture,
                FlowDirection.LeftToRight,
                typeface,
                fontSize,
                Brushes.Black);

            double textWidth = formattedText.Width;
            double textHeight = formattedText.Height;
            double gapLength = textWidth + 2.0 * horizontalPadding;

            if (polyline.TotalLength < gapLength + 2.0 * horizontalPadding)
            {
                continue;
            }
            double sampleRadius = Math.Clamp(polyline.TotalLength * 0.03, 8.0, 24.0);

            LabelCandidate? bestCandidate = null;

            foreach (double fraction in candidateFractions)
            {
                double distanceOnPolyline = polyline.TotalLength * fraction;

                // На незамкнутой линии оставляем видимые участки с обеих сторон
                double minimumDistance = gapLength * 0.5 + horizontalPadding;
                if (!polyline.IsClosed && 
                    (distanceOnPolyline < minimumDistance || polyline.TotalLength - distanceOnPolyline < minimumDistance))
                {
                    continue;
                }

                if (!TryGetPointAtDistance(polyline, distanceOnPolyline, out var position))
                {
                    continue;
                }

                if (!TryGetStableAngle(polyline, distanceOnPolyline, sampleRadius, out var angle))
                {
                    continue;
                }

                if (!TryGetBendAngle(polyline, distanceOnPolyline, sampleRadius, position, out var bendAngle))
                {
                    continue;
                }

                var bounds = CalculateRotatedBounds(position, textWidth, textHeight, angle);

                if (!IsInsideViewport(bounds, viewport, viewportMargin))
                {
                    continue;
                }

                if (IntersectsAcceptedLabels(bounds, labels, labelSpacing))
                {
                    continue;
                }

                var candidate = new LabelCandidate(
                    Position: position,
                    Angle: angle,
                    Bounds: bounds,
                    DistanceOnPolyline: distanceOnPolyline,
                    BendAngle: bendAngle);

                // выбираем наиболее ровный участок
                // чем меньше BendAngle - тем лучше
                if (bestCandidate is null || candidate.BendAngle < bestCandidate.BendAngle - 1e-6)
                {
                    bestCandidate = candidate;
                }
            }

            // если ни одна из позиций 25%, 50%, 75% не подошла.
            if (bestCandidate is null)
            {
                continue;
            }

            labels.Add(new ContourLabel(
                Level: polyline.Level,
                Text: text,

                Position: new Vector2D(bestCandidate.Position.X, bestCandidate.Position.Y),

                Angle: bestCandidate.Angle,
                Bounds: bestCandidate.Bounds,
                PolylineId: polyline.Id,
                DistanceOnPolyline: bestCandidate.DistanceOnPolyline,
                FontSize: fontSize,

                GapLength: gapLength));
        }

        return labels;
    }

    /// <summary>
    /// Переводит точки полилинии в экранные координаты и вычисляет накопленную длину линии в пикселях.
    /// </summary>
    internal static ScreenPolylineData? BuildScreenPolyline(
        ContourPolyline polyline,
        FieldMapper mapper)
    {
        if (polyline.Points.Count < 2)
        {
            return null;
        }

        var screenPoints = new List<Point>(polyline.Points.Count + 1);

        foreach (var point in polyline.Points)
        {
            screenPoints.Add(mapper.Map(point.X, point.Y));  // тут получаем экранные координаты в пикселях
        }

        // В ContourAssembler для замкнутой линии последняя повторная
        // точка удаляется. Здесь на ее временно венуть, для расчета заданого замыкающегос сегмента

        if (polyline.IsClosed)
        {
            screenPoints.Add(screenPoints[0]);
        }

        var cumulativeLengths = new double[screenPoints.Count];
        cumulativeLengths[0] = 0.0;

        // собираем длинну каждоый линии
        for (int i = 1; i < screenPoints.Count; i++)
        {
            Point previos = screenPoints[i - 1];
            Point current = screenPoints[i];

            double dx = current.X - previos.X;
            double dy = current.Y - previos.Y;

            double segmentLenght = Math.Sqrt(dx * dx + dy * dy);

            cumulativeLengths[i] = cumulativeLengths[i - 1] + segmentLenght;
        }

        return new ScreenPolylineData(
            Id: polyline.Id,
            Level: polyline.Level,
            Points: screenPoints,
            CumulativeLengths: cumulativeLengths,
            TotalLength: cumulativeLengths[^1],
            IsClosed: polyline.IsClosed
        );
    }

    /// <summary>
    /// Находит экранную точку на заданном расстоянии от начала полилинии.
    /// </summary>
    private static bool TryGetPointAtDistance(
        ScreenPolylineData polyline,
        double distance,
        out Point result)
    {
        result = default;

        if (polyline.Points.Count < 2 || polyline.TotalLength <= 1e-12)
        {
            return false;
        }

        distance = Math.Clamp(distance, 0.0, polyline.TotalLength);

        for (int i = 1; i < polyline.Points.Count; i++)
        {
            double segmentStart = polyline.CumulativeLengths[i - 1];
            double segmentEnd   = polyline.CumulativeLengths[i];

            if(distance > segmentEnd)
            {
                continue;
            }

            double segmentLength = segmentEnd - segmentStart;

            if (segmentLength <= 1e-12)
            {
                continue;
            }

            double t = (distance - segmentStart) / segmentLength;

            Point a = polyline.Points[i - 1];
            Point b = polyline.Points[i];

            result = new Point(
                a.X + t * (b.X - a.X),
                a.Y + t * (b.Y - a.Y));

            return true;
        }

        result = polyline.Points[^1];
        return true;
    }

    /// <summary>
    /// Вычисляет устойчивый угол направления полилинии около заданного расстояния.
    /// </summary>
    private static bool TryGetStableAngle(
        ScreenPolylineData polyline,
        double distance,
        double sampleRadius,
        out double angleDegrees)
    {
        angleDegrees = 0.0;

        if (polyline.TotalLength <= 1e-12)
        {
            return false;
        }

        double beforeDistance = distance - sampleRadius;
        double afterDistance = distance + sampleRadius;

        if (polyline.IsClosed)
        {
            beforeDistance = WrapDistance(beforeDistance,polyline.TotalLength);

            afterDistance  = WrapDistance(afterDistance, polyline.TotalLength);
        }
        else
        {
            beforeDistance = Math.Clamp(beforeDistance, 0.0, polyline.TotalLength);

            afterDistance = Math.Clamp(afterDistance, 0.0, polyline.TotalLength);
        }

        if (!TryGetPointAtDistance(polyline, beforeDistance, out var beforePoint))
        {
            return false;
        }

        if (!TryGetPointAtDistance(polyline, afterDistance, out var afterPoint))
        {
            return false;
        }

        double dx = afterPoint.X - beforePoint.X;
        double dy = afterPoint.Y - beforePoint.Y;

        if (dx * dx + dy * dy <= 1e-12)
        {
            return false;
        }

        angleDegrees = Math.Atan2(dy, dx) * 180.0 / Math.PI;

        angleDegrees = NormalizeReadableAngle(angleDegrees);

        return true;
    }

    /// <summary>
    /// Оценивает локальный изгиб линии около кандидата
    /// Ноль градусов означает почти прямой участок
    /// </summary>
    private static bool TryGetBendAngle(
        ScreenPolylineData polyline,
        double distance,
        double sampleRadius,
        Point position,
        out double bendAngleDegrees)
    {
        bendAngleDegrees = 0.0;

        double beforeDistance = distance - sampleRadius;
        double afterDistance = distance + sampleRadius;

        if (polyline.IsClosed)
        {
            beforeDistance = WrapDistance(beforeDistance, polyline.TotalLength);

            afterDistance  = WrapDistance( afterDistance, polyline.TotalLength);
        }
        else
        {
            beforeDistance = Math.Clamp(beforeDistance, 0.0, polyline.TotalLength);

            afterDistance  = Math.Clamp( afterDistance, 0.0, polyline.TotalLength);
        }

        if (!TryGetPointAtDistance(polyline, beforeDistance, out var beforePoint) || !TryGetPointAtDistance( polyline, afterDistance,  out var afterPoint))
        {
            return false;
        }

        // Вектор от точки before к позиции подписи.
        double incomingX = position.X - beforePoint.X;
        double incomingY = position.Y - beforePoint.Y;

        // Вектор от позиции подписи к точке after.
        double outgoingX = afterPoint.X - position.X;
        double outgoingY = afterPoint.Y - position.Y;

        double incomingLength = Math.Sqrt(incomingX * incomingX + incomingY * incomingY);

        double outgoingLength = Math.Sqrt(outgoingX * outgoingX + outgoingY * outgoingY);

        if (incomingLength <= 1e-12 || outgoingLength <= 1e-12)
        {
            return false;
        }

        double cosine = (incomingX * outgoingX + incomingY * outgoingY) / (incomingLength * outgoingLength);

        // Защита от погрешности double.
        cosine = Math.Clamp(cosine, -1.0, 1.0);

        bendAngleDegrees = Math.Acos(cosine) * 180.0 / Math.PI;

        return true;
    }
    /// <summary>
    /// Переносит расстояние в диапазон [0, totalLength).
    /// Используется для замкнутых полилиний.
    /// </summary>
    private static double WrapDistance(double distance, double totalLength)
    {
        distance %= totalLength;

        if (distance < 0.0)
        {
            distance += totalLength;
        }

        return distance;
    }

    /// <summary>
    /// Не допускает отображения текста вверх ногами.
    /// </summary>
    private static double NormalizeReadableAngle(double angleDegrees)
    {
        while (angleDegrees > 90.0)
        {
            angleDegrees -= 180.0;
        }

        while (angleDegrees < -90.0)
        {
            angleDegrees += 180.0;
        }

        return angleDegrees;
    }
    /// <summary>
    /// Вычислить поворот границы
    /// </summary>
    private static LabelBounds CalculateRotatedBounds(
        Point position,
        double textWidth,
        double textHeight,
        double angleDegrees)
    {
        double angleRadians = angleDegrees * Math.PI / 180.0;

        double cos = Math.Abs(Math.Cos(angleRadians));
        double sin = Math.Abs(Math.Sin(angleRadians));

        double rotatedWidth = textWidth * cos + textHeight * sin;

        double rotatedHeight = textWidth * sin + textHeight * cos;

        return new LabelBounds(
            X: position.X - rotatedWidth * 0.5,
            Y: position.Y - rotatedHeight * 0.5,
            Width: rotatedWidth,
            Height: rotatedHeight);
    }

    private static bool IsInsideViewport(
        LabelBounds bounds,
        Size viewport,
        double margin)
    {
        double right = bounds.X + bounds.Width;
        double bottom = bounds.Y + bounds.Height;

        return bounds.X >= margin &&
               bounds.Y >= margin &&
               right <= viewport.Width - margin &&
               bottom <= viewport.Height - margin;
    }

    /// <summary>
    /// Проверяет, пересекается ли кандидат с одной из уже принятых подписей.
    /// </summary>
    private static bool IntersectsAcceptedLabels(
        LabelBounds candidate,
        IReadOnlyList<ContourLabel> acceptedLabels,
        double spacing)
    {
        foreach (var label in acceptedLabels)
        {
            if (Intersects(candidate, label.Bounds, spacing))
            {
                return true;
            }
        }

        return false;
    }

    /// <summary>
    /// Проверяет пересечение двух экранных прямоугольников с учетом зазора.
    /// </summary>
    private static bool Intersects(
        LabelBounds first,
        LabelBounds second,
        double spacing)
    {
        double firstRight = first.X + first.Width;
        double firstBottom = first.Y + first.Height;

        double secondRight = second.X + second.Width;
        double secondBottom = second.Y + second.Height;

        bool separated =
            firstRight + spacing <= second.X ||
            secondRight + spacing <= first.X ||
            firstBottom + spacing <= second.Y ||
            secondBottom + spacing <= first.Y;

        return !separated;
    }
}
