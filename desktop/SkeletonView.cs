using System.Windows;
using System.Windows.Media;

namespace SlimePanda.Desktop;

public sealed class SkeletonView : FrameworkElement
{
    private static readonly (string, string)[] Bones = [
        ("pelvis","spine"), ("spine","chest"), ("chest","head"),
        ("pelvis","left_hip"), ("left_hip","left_knee"), ("left_knee","left_ankle"), ("left_ankle","left_toe"),
        ("pelvis","right_hip"), ("right_hip","right_knee"), ("right_knee","right_ankle"), ("right_ankle","right_toe"),
        ("chest","left_shoulder"), ("left_shoulder","left_elbow"), ("left_elbow","left_hand"),
        ("chest","right_shoulder"), ("right_shoulder","right_elbow"), ("right_elbow","right_hand")
    ];
    private static readonly Pen Grid = new(new SolidColorBrush(Color.FromRgb(43, 75, 65)), 1);
    private static readonly Pen Left = new(new SolidColorBrush(Color.FromRgb(145, 229, 172)), 5);
    private static readonly Pen Right = new(new SolidColorBrush(Color.FromRgb(205, 184, 255)), 5);
    private static readonly Pen Center = new(Brushes.WhiteSmoke, 5);
    private Frame? frame;
    private int angle;
    internal void Show(Frame? value, int view)
    {
        frame = value;
        angle = view;
        InvalidateVisual();
    }

    protected override void OnRender(DrawingContext dc)
    {
        double scale = Math.Min(ActualWidth / 2.1, ActualHeight / 2.05);
        double floor = ActualHeight * .95;
        if (scale < 1) return;
        for (int i = -4; i <= 4; i++)
        {
            double x = ActualWidth / 2 + i * scale * .25;
            double y = floor - (i + 4) * scale * .25;
            dc.DrawLine(Grid, new Point(x, 0), new Point(x, floor));
            dc.DrawLine(Grid, new Point(0, y), new Point(ActualWidth, y));
        }
        if (frame == null || !frame.Joints.TryGetValue("pelvis", out var root)) return;
        var (sin, cos) = Math.SinCos(angle switch { 1 => 0, 2 => Math.PI / 2, _ => Math.PI / 5 });
        Point Project(double[] p) => new(ActualWidth / 2 + scale * ((p[0] - root[0]) * cos + (p[2] - root[2]) * sin),
            floor - scale * p[1]);
        foreach (var (a, b) in Bones)
            if (frame.Joints.TryGetValue(a, out var start) && frame.Joints.TryGetValue(b, out var end))
                dc.DrawLine(b.StartsWith("left_", StringComparison.Ordinal) ? Left :
                    b.StartsWith("right_", StringComparison.Ordinal) ? Right : Center, Project(start), Project(end));
        foreach (var (joint, p) in frame.Joints)
        {
            double radius = joint == "head" ? scale * .085 : 4;
            dc.DrawEllipse(Brushes.WhiteSmoke, Grid, Project(p), radius, radius);
        }
    }
}
