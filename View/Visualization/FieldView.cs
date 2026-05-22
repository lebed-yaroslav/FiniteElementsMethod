using System.Globalization;
using Avalonia;
using Avalonia.Controls;
using Avalonia.Input;
using Avalonia.Media;
using Avalonia.Media.Imaging;
using Model.Fem.Splines;

namespace App.Visualization;

/// <summary>
/// Контролер визуализации поля u(x,y).
/// Обрабатывает зум и выбор точки.
/// </summary>
public sealed class FieldView : Control
{
    public static readonly StyledProperty<FieldFrame?> FrameProperty =
        AvaloniaProperty.Register<FieldView, FieldFrame?>(nameof(Frame));

    public static readonly StyledProperty<ColorMapKind> ColorMapProperty =
        AvaloniaProperty.Register<FieldView, ColorMapKind>(nameof(ColorMap), ColorMapKind.Jet);

    public static readonly StyledProperty<bool> ShowMeshProperty =
        AvaloniaProperty.Register<FieldView, bool>(nameof(ShowMesh), true);

    public static readonly StyledProperty<bool> ShowBoundariesProperty =
        AvaloniaProperty.Register<FieldView, bool>(nameof(ShowBoundaries), true);

    public static readonly StyledProperty<bool> ShowContoursProperty =
        AvaloniaProperty.Register<FieldView, bool>(nameof(ShowContours));

    public static readonly StyledProperty<int> ContourCountProperty =
        AvaloniaProperty.Register<FieldView, int>(nameof(ContourCount), 10);

    public static readonly StyledProperty<string> SelectedInfoProperty =
        AvaloniaProperty.Register<FieldView, string>(nameof(SelectedInfo), "—");

    private const double PickRadius = 14.0;

    private readonly Viewport2D _camera = new();
    private VisualizationVertex2D? _selected;
    private bool _isPointerDown;
    private bool _dragged;
    private Point _lastPointerPosition;

    static FieldView()
    {
        AffectsRender<FieldView>(
            FrameProperty, ColorMapProperty, ShowMeshProperty,
            ShowBoundariesProperty, ShowContoursProperty, ContourCountProperty);
    }

    public FieldView()
    {
        ClipToBounds = true;
    }

    public FieldFrame? Frame
    {
        get => GetValue(FrameProperty);
        set => SetValue(FrameProperty, value);
    }

    public ColorMapKind ColorMap
    {
        get => GetValue(ColorMapProperty);
        set => SetValue(ColorMapProperty, value);
    }

    public bool ShowMesh
    {
        get => GetValue(ShowMeshProperty);
        set => SetValue(ShowMeshProperty, value);
    }

    public bool ShowBoundaries
    {
        get => GetValue(ShowBoundariesProperty);
        set => SetValue(ShowBoundariesProperty, value);
    }

    public bool ShowContours
    {
        get => GetValue(ShowContoursProperty);
        set => SetValue(ShowContoursProperty, value);
    }

    public int ContourCount
    {
        get => GetValue(ContourCountProperty);
        set => SetValue(ContourCountProperty, value);
    }

    public string SelectedInfo
    {
        get => GetValue(SelectedInfoProperty);
        set => SetValue(SelectedInfoProperty, value);
    }

    protected override void OnPropertyChanged(AvaloniaPropertyChangedEventArgs change)
    {
        base.OnPropertyChanged(change);
        if (change.Property == FrameProperty)
        {
            _selected = null;
            SelectedInfo = "—";
        }
    }

    public override void Render(DrawingContext context)
    {
        var viewport = Bounds.Size;
        var frame = Frame;

        if (frame is null)
        {
            context.DrawRectangle(
                new SolidColorBrush(Color.FromRgb(245, 245, 245)), null,
                new Rect(viewport));
            return;
        }

        var options = new FieldRenderOptions
        {
            ColorMap = ColorMap,
            ShowMesh = ShowMesh,
            ShowBoundaries = ShowBoundaries,
            ShowContours = ShowContours,
            ContourCount = ContourCount
        };

        FieldRenderer.Render(context, viewport, frame, options, _camera);

        if (_selected is { } sel)
        {
            var mapper = FieldRenderer.CreateMapper(frame, viewport, _camera);
            var p = mapper.Map(sel.X, sel.Y);
            context.DrawEllipse(null, new Pen(Brushes.Black, 2), p, 6, 6);
        }
    }

    /// <summary>Сохраняет текущее поле в PNG-файл.</summary>
    public void ExportToPng(string path, int width = 1600, int height = 1100)
    {
        var frame = Frame
            ?? throw new InvalidOperationException("Нет данных для экспорта.");

        var options = new FieldRenderOptions
        {
            ColorMap = ColorMap,
            ShowMesh = ShowMesh,
            ShowBoundaries = ShowBoundaries,
            ShowContours = ShowContours,
            ContourCount = ContourCount
        };

        var target = new RenderTargetBitmap(new PixelSize(width, height), new Vector(96, 96));
        using (var context = target.CreateDrawingContext())
            FieldRenderer.Render(context, new Size(width, height), frame, options, new Viewport2D());

        target.Save(path);
    }

    protected override void OnPointerPressed(PointerPressedEventArgs e)
    {
        base.OnPointerPressed(e);

        if (e.ClickCount == 2)
        {
            _camera.Reset();
            InvalidateVisual();
            e.Handled = true;
            return;
        }

        if (!e.GetCurrentPoint(this).Properties.IsLeftButtonPressed)
            return;

        _isPointerDown = true;
        _dragged = false;
        _lastPointerPosition = e.GetPosition(this);
        e.Pointer.Capture(this);
    }

    protected override void OnPointerMoved(PointerEventArgs e)
    {
        base.OnPointerMoved(e);
        if (!_isPointerDown)
            return;

        var position = e.GetPosition(this);
        var dx = position.X - _lastPointerPosition.X;
        var dy = position.Y - _lastPointerPosition.Y;
        if (Math.Abs(dx) + Math.Abs(dy) > 2)
            _dragged = true;

        _camera.PanX += dx;
        _camera.PanY += dy;
        _lastPointerPosition = position;
        InvalidateVisual();
    }

    protected override void OnPointerReleased(PointerReleasedEventArgs e)
    {
        base.OnPointerReleased(e);
        if (_isPointerDown && !_dragged)
            PickAt(e.GetPosition(this));

        _isPointerDown = false;
        e.Pointer.Capture(null);
    }

    protected override void OnPointerWheelChanged(PointerWheelEventArgs e)
    {
        base.OnPointerWheelChanged(e);

        var position = e.GetPosition(this);
        var oldZoom = _camera.Zoom;
        var newZoom = Math.Clamp(oldZoom * (e.Delta.Y > 0 ? 1.15 : 1.0 / 1.15), 0.1, 60.0);
        if (Math.Abs(newZoom - oldZoom) < 1e-9)
            return;

        var k = newZoom / oldZoom;
        var cx = Bounds.Width * 0.5;
        var cy = Bounds.Height * 0.5;
        _camera.PanX = position.X - cx - (position.X - cx - _camera.PanX) * k;
        _camera.PanY = position.Y - cy - (position.Y - cy - _camera.PanY) * k;
        _camera.Zoom = newZoom;

        InvalidateVisual();
        e.Handled = true;
    }

    private void PickAt(Point click)
    {
        var frame = Frame;
        if (frame is null || frame.Field.Vertices.Count == 0)
            return;

        var mapper = FieldRenderer.CreateMapper(frame, Bounds.Size, _camera);
        var bestDistance = double.MaxValue;
        VisualizationVertex2D best = default;

        foreach (var vertex in frame.Field.Vertices)
        {
            var screen = mapper.Map(vertex.X, vertex.Y);
            var dx = screen.X - click.X;
            var dy = screen.Y - click.Y;
            var distance = dx * dx + dy * dy;
            if (distance < bestDistance)
            {
                bestDistance = distance;
                best = vertex;
            }
        }

        if (bestDistance > PickRadius * PickRadius)
            return;

        _selected = best;
        SelectedInfo = string.Format(
            CultureInfo.InvariantCulture,
            "x={0:G5}, y={1:G5}, u={2:G6}",
            best.X, best.Y, best.Value);
        InvalidateVisual();
    }
}
