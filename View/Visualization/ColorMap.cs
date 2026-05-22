using Avalonia.Media;

namespace App.Visualization;

public enum ColorMapKind
{
    Jet,
    Viridis,
    Grayscale
}

/// <summary>Перевод значения поля в цвет по выбранной схеме.</summary>
public static class ColorMaps
{
    public static Color Map(ColorMapKind kind, double value, double min, double max)
    {
        if (max <= min + 1e-12)
            return Color.FromRgb(120, 120, 120);

        var t = Math.Clamp((value - min) / (max - min), 0.0, 1.0);
        return Map(kind, t);
    }

    public static Color Map(ColorMapKind kind, double t)
    {
        return kind switch
        {
            ColorMapKind.Grayscale => Lerp(Color.FromRgb(20, 20, 20), Color.FromRgb(245, 245, 245), t),
            ColorMapKind.Viridis => Viridis(t),
            _ => Jet(t)
        };
    }

    private static Color Jet(double t) => t switch
    {
        < 0.25 => Lerp(Color.FromRgb(40, 70, 180), Color.FromRgb(45, 175, 230), t / 0.25),
        < 0.5 => Lerp(Color.FromRgb(45, 175, 230), Color.FromRgb(75, 190, 105), (t - 0.25) / 0.25),
        < 0.75 => Lerp(Color.FromRgb(75, 190, 105), Color.FromRgb(240, 215, 70), (t - 0.5) / 0.25),
        _ => Lerp(Color.FromRgb(240, 215, 70), Color.FromRgb(205, 70, 50), (t - 0.75) / 0.25)
    };

    private static readonly Color[] ViridisStops =
    [
        Color.FromRgb(68, 1, 84),
        Color.FromRgb(59, 82, 139),
        Color.FromRgb(33, 145, 140),
        Color.FromRgb(94, 201, 98),
        Color.FromRgb(253, 231, 37)
    ];

    private static Color Viridis(double t)
    {
        var scaled = t * (ViridisStops.Length - 1);
        var i = Math.Clamp((int)scaled, 0, ViridisStops.Length - 2);
        return Lerp(ViridisStops[i], ViridisStops[i + 1], scaled - i);
    }

    private static Color Lerp(Color a, Color b, double t)
    {
        var r = (byte)(a.R + (b.R - a.R) * t);
        var g = (byte)(a.G + (b.G - a.G) * t);
        var bl = (byte)(a.B + (b.B - a.B) * t);
        return Color.FromRgb(r, g, bl);
    }
}
