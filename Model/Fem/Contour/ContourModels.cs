using Telma;

namespace Model.Fem.Contours
{
    public sealed record ContourPolyline(
       int Id,
       double Level,
       IReadOnlyList<Vector2D> Points,
       bool IsClosed
    );

    public readonly record struct ContourSegment(
        double Level,
        Vector2D A,
        Vector2D B
    );

    public readonly record struct PointKey(
        long X,
        long Y
    );
    public readonly record struct LabelBounds(
        double X,
        double Y,
        double Width,
        double Height
    );

    public sealed record ContourLabel(
        double Level,
        string Text,
        Vector2D Position,
        double Angle,
        LabelBounds Bounds,
        int PolylineId,

        double DistanceOnPolyline,
        double FontSize,
        double GapLength
    );

}
