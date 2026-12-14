// Technical blueprint 2D motor layout and shaded 3D wing orbit viewport.
using System;
using System.Collections.Generic;
using System.Linq;
using System.Text.Json.Nodes;
using Avalonia;
using Avalonia.Controls;
using Avalonia.Controls.Shapes;
using Avalonia.Media;

namespace ArduMorph;

public partial class MainView
{
    const double Cx = 210, Cy = 185;
    double Radius => Math.Max(shownProp / 2 * k, 22);

    void DrawTable()
    {
        var m = rows.Select(r => (Number(r.Position[0].Text, 1000) ?? 0, Number(r.Position[1].Text, 1000) ?? 0, r.Spin.SelectedIndex == 1)).ToArray();
        Draw(m, (Number(boxes[Prop][0].Text) ?? 10) * 0.0254, false, spec["frame"] == null);
    }

    void Click(Point p)
    {
        var hit = Enumerable.Range(0, shown.Length).Where(i => Math.Abs(Cx + shown[i].Y * k - p.X) + Math.Abs(Cy - shown[i].X * k - p.Y) < 1.4 * Radius).ToList();
        if (hit.Count > 0 || !Custom) { Select(hit.Count > 0 ? hit[^1] : -1); return; }
        AddRow([Math.Round((Cy - p.Y) / k * 100) * 10, Math.Round((p.X - Cx) / k * 100) * 10, 0], rows.Count > 0 && rows[^1].Spin.SelectedIndex == 0);
        MotorsChanged();
        Select(rows.Count - 1);
    }

    void Select(int i)
    {
        selected = i;
        Redraw();
    }

    void Draw((double X, double Y, bool Cw)[] motors, double prop, bool letters, bool lua)
    {
        (shown, shownProp, shownLetters, shownLua) = (motors, prop, letters, lua);
        Redraw();
    }

    void Redraw()
    {
        drawing.Children.Clear();
        if (selected >= shown.Length) selected = -1;
        var selBg = darkMode ? new SolidColorBrush(Color.Parse("#27272A")) : new SolidColorBrush(Color.Parse("#F4F4F5"));
        for (var j = 0; j < rows.Count; j++) rows[j].Row.Background = j == selected ? selBg : null;
        var m = shown;
        var armStroke = darkMode ? new SolidColorBrush(Color.Parse("#52525B")) : new SolidColorBrush(Color.Parse("#71717A"));
        var axisStroke = UiTheme.Hairline(darkMode);
        var ink = UiTheme.Ink(darkMode);
        var muted = UiTheme.Muted(darkMode);
        k = 132 / (Math.Max(m.Select(p => Math.Sqrt(p.X * p.X + p.Y * p.Y)).DefaultIfEmpty(0).Max(), 0.1) + shownProp / 2);
        var test = Enumerable.Range(0, m.Length).OrderBy(i => shownLua ? 0 : Math.Round((Math.Atan2(m[i].Y, m[i].X) * 180 / Math.PI + 360) % 360)).ThenBy(i => i).ToList();
        string Letter(int i) => shownLetters ? $" {((char)('A' + test.IndexOf(i)))}" : "";
        void Add(Control control, double x, double y) { Canvas.SetLeft(control, x); Canvas.SetTop(control, y); drawing.Children.Add(control); }

        // Subtle engineering crosshair axes
        drawing.Children.Add(new Line { StartPoint = new Point(Cx, 28), EndPoint = new Point(Cx, 332), Stroke = axisStroke, StrokeThickness = 1 });
        drawing.Children.Add(new Line { StartPoint = new Point(30, Cy), EndPoint = new Point(390, Cy), Stroke = axisStroke, StrokeThickness = 1 });
        Add(new TextBlock { Text = "+X  FRONT", Width = 420, TextAlignment = TextAlignment.Center, FontSize = 10, FontFamily = UiTheme.Mono, Foreground = muted }, 0, 10);

        (double X, double Y) At(int i) => (Cx + m[i].Y * k, Cy - m[i].X * k);
        for (var i = 0; i < m.Length; i++)
            drawing.Children.Add(new Line { StartPoint = new Point(Cx, Cy), EndPoint = new Point(At(i).X, At(i).Y), Stroke = armStroke, StrokeThickness = 2 });
        if (m.Length > 0)
            Add(new Ellipse { Width = 8, Height = 8, Fill = armStroke }, Cx - 4, Cy - 4);

        for (var i = 0; i < m.Length; i++)
        {
            var (x, y) = At(i);
            var r = Radius;
            var pair = Enumerable.Range(0, m.Length).Where(j => Math.Abs(m[j].X - m[i].X) + Math.Abs(m[j].Y - m[i].Y) < 1e-3).ToList();
            var stroke = m[i].Cw ? UiTheme.Cw : UiTheme.Ccw;
            var fill = darkMode
                ? new SolidColorBrush(Color.Parse(m[i].Cw ? "#261C0E" : "#151E32"))
                : new SolidColorBrush(Color.Parse(m[i].Cw ? "#FFFBEB" : "#EFF6FF"));
            if (pair[0] == i)
                Add(new Ellipse { Width = 2 * r, Height = 2 * r, Stroke = stroke, StrokeThickness = pair.Contains(selected) ? 2.6 : 1.5, Fill = fill }, x - r, y - r);
            Add(new TextBlock
            {
                Text = $"{i + 1}{Letter(i)} {(m[i].Cw ? "CW" : "CCW")}", Width = 84, TextAlignment = TextAlignment.Center,
                FontSize = 11, FontFamily = UiTheme.Mono, FontWeight = i == selected ? FontWeight.Bold : FontWeight.Medium, Foreground = ink,
            }, x - 42, y - 7 + (pair.Count > 1 ? (pair[0] == i ? -8 : 8) : 0));
        }
        Add(new TextBlock { Text = "BLUE: CCW   ·   AMBER: CW", Width = 420, TextAlignment = TextAlignment.Center, FontSize = 10, FontFamily = UiTheme.Mono, Foreground = muted }, 0, 340);
        DrawWing();

        if (selected < 0)
            about.Text = Custom ? "Click canvas to add motor" : m.Length > 0 ? "Click a motor to inspect" : "";
        else
        {
            var (fx, fy, cw) = m[selected];
            about.Text = $"M{selected + 1}{(shownLetters ? $" ({Letter(selected).Trim()})" : "")}: {Math.Abs(fx) * 1000:0} mm {(fx >= 0 ? "fwd" : "aft")}, {Math.Abs(fy) * 1000:0} mm {(fy >= 0 ? "right" : "left")} · {(cw ? "CW" : "CCW")}";
        }
    }

    void DrawWing()
    {
        view.Children.Clear();
        viewBorder.IsVisible = shownWings is { Count: > 0 };
        if (shownWings is not { Count: > 0 } wings) return;
        var reach = shown.Select(m => Math.Sqrt(m.X * m.X + m.Y * m.Y)).DefaultIfEmpty(0.1).Max() + shownProp / 2;
        var armStroke = darkMode ? new SolidColorBrush(Color.Parse("#71717A")) : new SolidColorBrush(Color.Parse("#52525B"));
        var leadStroke = UiTheme.Ink(darkMode);
        var lines = new List<((double X, double Y, double Z)[] Points, double Width, IBrush Stroke)> { ([(0, 0, 0), (reach, 0, 0)], 1.2, armStroke) };
        var plates = new List<(double X, double Y, double Z)[]>();
        foreach (var w in wings.OfType<JsonObject>())
        {
            double N(string key) => w[key] is JsonValue v && v.TryGetValue(out double x) ? x : 0;
            double span = N("span_m"), chord = N("area_m2") / Math.Max(span, 1e-6);
            double a = N("incidence_deg") * Math.PI / 180, dih = N("dihedral_deg") * Math.PI / 180;
            double[] c = w["position_m"] is JsonArray { Count: 3 } p ? [.. p.Select(x => x is JsonValue v && v.TryGetValue(out double d) ? d : 0)] : [0, 0, 0];
            var (ux, uz) = (Math.Cos(a), -Math.Sin(a));
            var (nx0, nz0) = (-Math.Sin(a), -Math.Cos(a));
            var (cd, sd) = (Math.Cos(dih), Math.Sin(dih));
            var (wx, wy, wz) = (sd * nx0, cd, sd * nz0);
            (double X, double Y, double Z) Wing(double along, double side) =>
                (c[0] + along * chord / 2 * ux + side * span / 2 * wx,
                 c[1] + side * span / 2 * wy,
                 c[2] + along * chord / 2 * uz + side * span / 2 * wz);
            plates.Add([Wing(1, 1), Wing(-1, 1), Wing(-1, -1), Wing(1, -1)]);
            lines.Add(([Wing(1, -1), Wing(1, 1)], 2.6, leadStroke));
            lines.Add((plates[^1], 1.1, UiTheme.Wing));
        }
        foreach (var m in shown)
        {
            var rStroke = m.Cw ? UiTheme.Cw : UiTheme.Ccw;
            lines.Add(([(0, 0, 0), (m.X, m.Y, 0)], 1.3, armStroke));
            lines.Add(([.. Enumerable.Range(0, 25).Select(i => (m.X + shownProp / 2 * Math.Cos(i * Math.PI / 12), m.Y + shownProp / 2 * Math.Sin(i * Math.PI / 12), 0.0))], 1.3, rStroke));
        }
        var (cy, sy, ct, st) = (Math.Cos(yaw), Math.Sin(yaw), Math.Cos(tilt), Math.Sin(tilt));
        (double X, double Y) Project((double X, double Y, double Z) q) => (cy * q.X + sy * q.Y, -sy * st * q.X + cy * st * q.Y + ct * q.Z);
        var all = lines.SelectMany(l => l.Points).ToList();
        (double X, double Y, double Z) mid = (all.Average(q => q.X), all.Average(q => q.Y), all.Average(q => q.Z));
        var scale = 128 / Math.Max(all.Max(q => Math.Sqrt(Math.Pow(q.X - mid.X, 2) + Math.Pow(q.Y - mid.Y, 2) + Math.Pow(q.Z - mid.Z, 2))), 1e-6);
        Point Screen((double X, double Y, double Z) q)
        {
            var (x, y) = Project((q.X - mid.X, q.Y - mid.Y, q.Z - mid.Z));
            return new Point(180 + x * scale, 155 + y * scale);
        }
        foreach (var plate in plates)
            view.Children.Add(new Polygon { Points = [.. plate.Select(Screen)], Fill = UiTheme.Wing, Opacity = darkMode ? 0.28 : 0.20 });
        foreach (var (points, width, stroke) in lines)
            view.Children.Add(new Polyline { Points = [.. points.Select(Screen)], Stroke = stroke, StrokeThickness = width });
        var front = Screen((reach, 0, 0));
        var label = new TextBlock { Text = "+X", FontSize = 10, FontFamily = UiTheme.Mono, Foreground = leadStroke };
        Canvas.SetLeft(label, Math.Min(front.X + 4, 330));
        Canvas.SetTop(label, front.Y - 8);
        view.Children.Add(label);
        var title = new TextBlock { Text = "3D VIEW · DRAG TO ORBIT", FontSize = 10, FontFamily = UiTheme.Mono, Foreground = UiTheme.Muted(darkMode) };
        Canvas.SetLeft(title, 4);
        Canvas.SetTop(title, 6);
        view.Children.Add(title);
    }
}
