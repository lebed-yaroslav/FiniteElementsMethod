using System.Globalization;
using System.Runtime.InteropServices;
using Avalonia;
using Avalonia.Media;
using Avalonia.Media.Imaging;
using Avalonia.Platform;
using Model.Fem.Contours;
using Model.Fem.Splines;

namespace App.Visualization;

public sealed class FieldMapper
{
    private readonly double _scale;
    private readonly double _screenCx;
    private readonly double _screenCy;
    private readonly double _domainCx;
    private readonly double _domainCy;

    internal FieldMapper(
        double minX, double maxX, double minY, double maxY,
        Size viewport, double margin, Viewport2D camera)
    {
        var spanX = Math.Max(1e-12, maxX - minX);
        var spanY = Math.Max(1e-12, maxY - minY);
        var fit = Math.Min(
            (viewport.Width - 2 * margin) / spanX,
            (viewport.Height - 2 * margin) / spanY);

        _scale = Math.Max(1e-9, fit) * camera.Zoom;
        _domainCx = (minX + maxX) * 0.5;
        _domainCy = (minY + maxY) * 0.5;
        _screenCx = viewport.Width * 0.5 + camera.PanX;
        _screenCy = viewport.Height * 0.5 + camera.PanY;
    }

    public Point Map(double x, double y)
        => new(_screenCx + (x - _domainCx) * _scale, _screenCy - (y - _domainCy) * _scale);
}

public static class FieldRenderer
{
    public const double Margin = 30.0;

    private const double LegendWidth = 16.0;
    private const double LegendHeight = 210.0;
    private static readonly Color BackgroundColor = Color.FromRgb(245, 245, 245);

    /// <summary>Строит преобразование координат для текущего кадра и камеры.</summary>
    public static FieldMapper CreateMapper(FieldFrame frame, Size viewport, Viewport2D camera)
    {
        GetDomainBounds(frame, out var minX, out var maxX, out var minY, out var maxY);
        return new FieldMapper(minX, maxX, minY, maxY, viewport, Margin, camera);
    }

    /// <summary>Рисует поле, оверлей сетки/границ, изолинии и легенду.</summary>
    public static void Render(
        DrawingContext context, Size viewport,
        FieldFrame frame, FieldRenderOptions options, Viewport2D camera)
    {
        context.DrawRectangle(
            new SolidColorBrush(BackgroundColor), null,
            new Rect(0, 0, viewport.Width, viewport.Height));

        if (frame.Field.Vertices.Count == 0 || viewport.Width < 4 || viewport.Height < 4)
            return;

        var mapper = CreateMapper(frame, viewport, camera);

        var bitmap = RasterizeField(frame, viewport, mapper, options.ColorMap);
        context.DrawImage(bitmap, new Rect(0, 0, viewport.Width, viewport.Height));

        if (options.ShowMesh)
        {
            var meshPen = new Pen(new SolidColorBrush(Color.FromArgb(150, 35, 35, 35)), 1);
            foreach (var (a, b) in frame.ElementEdges)
                context.DrawLine(meshPen, mapper.Map(a.X, a.Y), mapper.Map(b.X, b.Y));
        }

        if (options.ShowBoundaries)
        {
            foreach (var (a, b, index) in frame.Boundaries)
            {
                var pen = new Pen(new SolidColorBrush(BoundaryColor(index)), 2.6);
                context.DrawLine(pen, mapper.Map(a.X, a.Y), mapper.Map(b.X, b.Y));
            }
        }

        if (options.ShowContours)
        {
            var labels = ContourLabelPlacer.Place(
                frame.Contours,
                mapper,
                viewport,
                Typeface.Default,
                options.ContourCount);

            DrawContours(context, frame, mapper, labels);

            DrawContourLabels(
                context,
                labels,
                Typeface.Default);
        }

        DrawLegend(context, viewport, frame, options.ColorMap);
        DrawCaption(context, frame);

    }

    private static WriteableBitmap RasterizeField(
        FieldFrame frame, Size viewport, FieldMapper mapper, ColorMapKind colorMap)
    {
        var width = (int)Math.Ceiling(viewport.Width);
        var height = (int)Math.Ceiling(viewport.Height);
        var stride = width * 4;
        var pixels = new byte[stride * height];

        var vertices = frame.Field.Vertices;
        foreach (var tri in frame.Field.Triangles)
        {
            var a = vertices[tri.V0];
            var b = vertices[tri.V1];
            var c = vertices[tri.V2];
            RasterizeTriangle(
                pixels, width, height, stride,
                mapper.Map(a.X, a.Y), a.Value,
                mapper.Map(b.X, b.Y), b.Value,
                mapper.Map(c.X, c.Y), c.Value,
                frame.MinValue, frame.MaxValue, colorMap);
        }

        var bitmap = new WriteableBitmap(
            new PixelSize(width, height),
            new Vector(96, 96),
            PixelFormat.Bgra8888,
            AlphaFormat.Unpremul);

        using var framebuffer = bitmap.Lock();
        for (int y = 0; y < height; y++)
        {
            Marshal.Copy(
                pixels, y * stride,
                IntPtr.Add(framebuffer.Address, y * framebuffer.RowBytes),
                stride);
        }

        return bitmap;
    }

    private static void RasterizeTriangle(
        byte[] pixels, int width, int height, int stride,
        Point p0, double u0, Point p1, double u1, Point p2, double u2,
        double minU, double maxU, ColorMapKind colorMap)
    {
        var minX = Math.Min(p0.X, Math.Min(p1.X, p2.X));
        var maxX = Math.Max(p0.X, Math.Max(p1.X, p2.X));
        var minY = Math.Min(p0.Y, Math.Min(p1.Y, p2.Y));
        var maxY = Math.Max(p0.Y, Math.Max(p1.Y, p2.Y));

        var x0 = Math.Clamp((int)Math.Floor(minX), 0, width - 1);
        var x1 = Math.Clamp((int)Math.Ceiling(maxX), 0, width - 1);
        var y0 = Math.Clamp((int)Math.Floor(minY), 0, height - 1);
        var y1 = Math.Clamp((int)Math.Ceiling(maxY), 0, height - 1);

        var area = EdgeFunction(p0, p1, p2);
        if (Math.Abs(area) < 1e-10)
            return;

        var invArea = 1.0 / area;
        const double eps = 1e-9;

        for (int y = y0; y <= y1; y++)
        {
            var py = y + 0.5;
            var row = y * stride;
            for (int x = x0; x <= x1; x++)
            {
                var p = new Point(x + 0.5, py);
                var w0 = EdgeFunction(p1, p2, p) * invArea;
                var w1 = EdgeFunction(p2, p0, p) * invArea;
                var w2 = EdgeFunction(p0, p1, p) * invArea;
                if (w0 < -eps || w1 < -eps || w2 < -eps)
                    continue;

                var u = w0 * u0 + w1 * u1 + w2 * u2;
                var color = ColorMaps.Map(colorMap, u, minU, maxU);

                var idx = row + x * 4;
                pixels[idx + 0] = color.B;
                pixels[idx + 1] = color.G;
                pixels[idx + 2] = color.R;
                pixels[idx + 3] = 255;
            }
        }
    }

    private static double EdgeFunction(Point a, Point b, Point p)
        => (p.X - a.X) * (b.Y - a.Y) - (p.Y - a.Y) * (b.X - a.X);

    /*private static void DrawContours(
        DrawingContext context, FieldFrame frame, FieldMapper mapper, int count)
    {
        var min = frame.MinValue;
        var max = frame.MaxValue;
        if (max <= min + 1e-12)
            return;

        var pen = new Pen(new SolidColorBrush(Color.FromArgb(200, 25, 25, 25)), 1);
        var vertices = frame.Field.Vertices;

        for (int level = 1; level <= count; level++)
        {
            var iso = min + (max - min) * level / (count + 1);
            foreach (var tri in frame.Field.Triangles)
            {
                var a = vertices[tri.V0];
                var b = vertices[tri.V1];
                var c = vertices[tri.V2];

                Point c0 = default, c1 = default;
                var have = 0;
                if (TryCrossing(a, b, iso, mapper, out var x0)) { c0 = x0; have = 1; }
                if (TryCrossing(b, c, iso, mapper, out var x1))
                {
                    if (have == 0) c0 = x1;
                    else c1 = x1;
                    have++;
                }
                if (have < 2 && TryCrossing(c, a, iso, mapper, out var x2))
                {
                    if (have == 0) c0 = x2;
                    else c1 = x2;
                    have++;
                }

                if (have == 2)
                    context.DrawLine(pen, c0, c1);
            }
        }
    }*/
    // сделал еще один метод для отрисовки изолинии через полилинии 
    private static void DrawContours(
        DrawingContext context,
        FieldFrame frame,
        FieldMapper mapper,
        IReadOnlyList<ContourLabel> labels)
    {
        if (frame.Contours.Count == 0)
            return;

        var pen = new Pen(
            new SolidColorBrush(Color.FromArgb(200, 25, 25, 25)),
            1.2);

        var labelsByPolyline = labels.ToDictionary(label => label.PolylineId);

        foreach (var contour in frame.Contours)
        {
            var polyline = ContourLabelPlacer.BuildScreenPolyline(contour, mapper);
            if (polyline is null || polyline.TotalLength <= 1e-12)
                continue;

            if (!labelsByPolyline.TryGetValue(contour.Id, out var label))
            {
                DrawPolylineRange(context, pen, polyline, 0.0, polyline.TotalLength);
                continue;
            }

            double gapStart = label.DistanceOnPolyline - label.GapLength * 0.5;
            double gapEnd = label.DistanceOnPolyline + label.GapLength * 0.5;
            double totalLength = polyline.TotalLength;

            if (polyline.IsClosed && gapStart < 0.0)
            {
                DrawPolylineRange(context, pen, polyline, gapEnd, totalLength + gapStart);
            }
            else if (polyline.IsClosed && gapEnd > totalLength)
            {
                DrawPolylineRange(context, pen, polyline, gapEnd - totalLength, gapStart);
            }
            else
            {
                DrawPolylineRange(context, pen, polyline, 0.0, gapStart);
                DrawPolylineRange(context, pen, polyline, gapEnd, totalLength);
            }
        }
    }

    /// <summary>
    /// Рисует участок полилинии между двумя расстояниями от ее начала.
    /// </summary>
    private static void DrawPolylineRange(
        DrawingContext context,
        Pen pen,
        ContourLabelPlacer.ScreenPolylineData polyline,
        double startDistance,
        double endDistance)
    {
        startDistance = Math.Max(0.0, startDistance);
        endDistance = Math.Min(polyline.TotalLength, endDistance);

        if (endDistance <= startDistance)
            return;

        for (int i = 1; i < polyline.Points.Count; i++)
        {
            double segmentStart = polyline.CumulativeLengths[i - 1];
            double segmentEnd = polyline.CumulativeLengths[i];

            if (segmentEnd <= startDistance)
                continue;
            if (segmentStart >= endDistance)
                break;

            double segmentLength = segmentEnd - segmentStart;
            if (segmentLength <= 1e-12)
                continue;

            double t0 = (Math.Max(startDistance, segmentStart) - segmentStart) / segmentLength;
            double t1 = (Math.Min(endDistance, segmentEnd) - segmentStart) / segmentLength;

            Point a = polyline.Points[i - 1];
            Point b = polyline.Points[i];

            var start = new Point(a.X + t0 * (b.X - a.X), a.Y + t0 * (b.Y - a.Y));
            var end = new Point(a.X + t1 * (b.X - a.X), a.Y + t1 * (b.Y - a.Y));

            context.DrawLine(pen, start, end);
        }
    }

    private static void DrawContourLabels(
        DrawingContext context,
        IReadOnlyList<ContourLabel> labels,
        Typeface typeface)  
    {
        foreach (var label in labels)
        {
            var text = new FormattedText(
                label.Text,
                CultureInfo.InvariantCulture,
                FlowDirection.LeftToRight,
                typeface,
                label.FontSize,
                Brushes.Black);

            double angleRadians = label.Angle * Math.PI / 180.0;

            var center = new Point(label.Position.X, label.Position.Y);

            using (context.PushTransform(Matrix.CreateTranslation(center.X, center.Y)))
            {
                using (context.PushTransform(Matrix.CreateRotation(angleRadians)))
                {
                    context.DrawText(text, new Point(-text.Width * 0.5, -text.Height * 0.5));
                }
            }
        }
    }

    /*private static bool TryCrossing(
        VisualizationVertex2D p, VisualizationVertex2D q,
        double iso, FieldMapper mapper, out Point result)
    {
        var dp = p.Value - iso;
        var dq = q.Value - iso;
        if ((dp > 0) == (dq > 0))
        {
            result = default;
            return false;
        }

        var t = dp / (dp - dq);
        result = mapper.Map(p.X + (q.X - p.X) * t, p.Y + (q.Y - p.Y) * t);
        return true;
    }*/

    private static void DrawLegend(
        DrawingContext context, Size viewport, FieldFrame frame, ColorMapKind colorMap)
    {
        var x = viewport.Width - LegendWidth - 58;
        const double y = 26.0;
        if (x < 8 || viewport.Height < LegendHeight + 60)
            return;

        const int steps = 32;
        for (int i = 0; i < steps; i++)
        {
            var color = ColorMaps.Map(colorMap, 1.0 - (double)i / steps);
            var rect = new Rect(
                x, y + LegendHeight * i / steps,
                LegendWidth, LegendHeight / steps + 1);
            context.DrawRectangle(new SolidColorBrush(color), null, rect);
        }

        context.DrawRectangle(
            null,
            new Pen(new SolidColorBrush(Color.FromRgb(40, 40, 40)), 1),
            new Rect(x, y, LegendWidth, LegendHeight));

        var textX = x + LegendWidth + 5;
        DrawText(context, frame.MaxValue, textX, y - 9);
        DrawText(context, (frame.MinValue + frame.MaxValue) * 0.5, textX, y + LegendHeight * 0.5 - 9);
        DrawText(context, frame.MinValue, textX, y + LegendHeight - 9);
    }

    private static void DrawCaption(DrawingContext context, FieldFrame frame)
    {
        var caption = $"слой {frame.LayerIndex + 1},  t = {Format(frame.LayerTime)}";
        var text = new FormattedText(
            caption, CultureInfo.InvariantCulture, FlowDirection.LeftToRight,
            Typeface.Default, 12, new SolidColorBrush(Color.FromRgb(30, 30, 30)));
        context.DrawText(text, new Point(10, 8));
    }

    private static void DrawText(DrawingContext context, double value, double x, double y)
    {
        var text = new FormattedText(
            Format(value), CultureInfo.InvariantCulture, FlowDirection.LeftToRight,
            Typeface.Default, 11, new SolidColorBrush(Color.FromRgb(30, 30, 30)));
        context.DrawText(text, new Point(x, y));
    }

    private static string Format(double value)
        => value.ToString("G4", CultureInfo.InvariantCulture);

    private static void GetDomainBounds(
        FieldFrame frame, out double minX, out double maxX, out double minY, out double maxY)
    {
        minX = double.PositiveInfinity;
        maxX = double.NegativeInfinity;
        minY = double.PositiveInfinity;
        maxY = double.NegativeInfinity;

        foreach (var v in frame.Field.Vertices)
        {
            if (v.X < minX) minX = v.X;
            if (v.X > maxX) maxX = v.X;
            if (v.Y < minY) minY = v.Y;
            if (v.Y > maxY) maxY = v.Y;
        }
    }

    private static Color BoundaryColor(int boundaryIndex) => (boundaryIndex % 6) switch
    {
        0 => Color.FromRgb(192, 57, 43),
        1 => Color.FromRgb(22, 160, 133),
        2 => Color.FromRgb(41, 128, 185),
        _ => Color.FromRgb(127, 140, 141)
    };
}
