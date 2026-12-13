// 2D motor layout and 3D wing wireframe canvas rendering.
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
    double Radius => Math.Max(shownProp / 2 * k, 18);

    void DrawTable()
    {
        var m = rows.Select(r => (Number(r.Position[0].Text, 1000) ?? 0, Number(r.Position[1].Text, 1000) ?? 0, r.Spin.SelectedIndex == 1)).ToArray();
        Draw(m, (Number(boxes[Prop][0].Text) ?? 10) * 0.0254, false, spec["frame"] == null);
    }

    void Click(Point p)
    {
        var hit = Enumerable.Range(0, shown.Length).Where(i => Math.Abs(140 + shown[i].Y * k - p.X) + Math.Abs(160 - shown[i].X * k - p.Y) < 1.4 * Radius).ToList();
        if (hit.Count > 0 || !Custom) { Select(hit.Count > 0 ? hit[^1] : -1); return; }
        AddRow([Math.Round((160 - p.Y) / k * 100) * 10, Math.Round((p.X - 140) / k * 100) * 10, 0], rows.Count > 0 && rows[^1].Spin.SelectedIndex == 0);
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
        for (var j = 0; j < rows.Count; j++) rows[j].Row.Background = j == selected ? Brushes.LightGray : null;
        var m = shown;
        k = 115 / (Math.Max(m.Select(p => Math.Sqrt(p.X * p.X + p.Y * p.Y)).DefaultIfEmpty(0).Max(), 0.1) + shownProp / 2);
        var test = Enumerable.Range(0, m.Length).OrderBy(i => shownLua ? 0 : Math.Round((Math.Atan2(m[i].Y, m[i].X) * 180 / Math.PI + 360) % 360)).ThenBy(i => i).ToList();
        string Letter(int i) => shownLetters ? $" {(char)('A' + test.IndexOf(i))}" : "";
        void Add(Control control, double x, double y) { Canvas.SetLeft(control, x); Canvas.SetTop(control, y); drawing.Children.Add(control); }
        Add(new TextBlock { Text = "Front", Width = 280, TextAlignment = TextAlignment.Center }, 0, 2);
        (double X, double Y) At(int i) => (140 + m[i].Y * k, 160 - m[i].X * k);
        for (var i = 0; i < m.Length; i++)
            drawing.Children.Add(new Line { StartPoint = new Point(140, 160), EndPoint = new Point(At(i).X, At(i).Y), Stroke = Brushes.Black, StrokeThickness = 1 });
        for (var i = 0; i < m.Length; i++)
        {
            var (x, y) = At(i);
            var r = Radius;
            var pair = Enumerable.Range(0, m.Length).Where(j => Math.Abs(m[j].X - m[i].X) + Math.Abs(m[j].Y - m[i].Y) < 1e-3).ToList();
            if (pair[0] == i)
                Add(new Ellipse { Width = 2 * r, Height = 2 * r, Stroke = Brushes.Black, StrokeThickness = pair.Contains(selected) ? 3 : 1, Fill = Brushes.White }, x - r, y - r);
            Add(new TextBlock { Text = $"{i + 1}{Letter(i)} {(m[i].Cw ? "CW" : "CCW")}", Width = 80, TextAlignment = TextAlignment.Center, FontWeight = i == selected ? FontWeight.Bold : FontWeight.Normal },
                x - 40, y - 9 + (pair.Count > 1 ? (pair[0] == i ? -9 : 9) : 0));
        }
        DrawWing();
        if (selected < 0)
            about.Text = Custom ? "Click the drawing to add a motor. Click a motor to select it." : m.Length > 0 ? "Click a motor to see where it is." : "";
        else
        {
            var (fx, fy, cw) = m[selected];
            about.Text = $"Motor {selected + 1}{(shownLetters ? $", motor test letter{Letter(selected)}" : "")}: {Math.Abs(fx) * 1000:0} mm {(fx >= 0 ? "forward" : "back")}, "
                         + $"{Math.Abs(fy) * 1000:0} mm {(fy >= 0 ? "right" : "left")}. It turns {(cw ? "clockwise" : "counter-clockwise")} when you look from above.";
        }
    }

    void DrawWing()
    {
        view.Children.Clear();
        viewBorder.IsVisible = shownWings is { Count: > 0 };
        if (shownWings is not { Count: > 0 } wings) return;
        var reach = shown.Select(m => Math.Sqrt(m.X * m.X + m.Y * m.Y)).DefaultIfEmpty(0.1).Max() + shownProp / 2;
        var lines = new List<((double X, double Y, double Z)[] Points, double Width)> { ([(0, 0, 0), (reach, 0, 0)], 1) };
        var plates = new List<(double X, double Y, double Z)[]>();
        foreach (var w in wings.OfType<JsonObject>())
        {
            double N(string key) => w[key] is JsonValue v && v.TryGetValue(out double x) ? x : 0;
            double span = N("span_m"), chord = N("area_m2") / Math.Max(span, 1e-6), a = N("incidence_deg") * Math.PI / 180;
            double[] c = w["position_m"] is JsonArray { Count: 3 } p ? [.. p.Select(x => x is JsonValue v && v.TryGetValue(out double d) ? d : 0)] : [0, 0, 0];
            var (ux, uz) = (Math.Cos(a), -Math.Sin(a));
            (double X, double Y, double Z) Wing(double along, double side) => (c[0] + along * chord / 2 * ux, c[1] + side * span / 2, c[2] + along * chord / 2 * uz);
            plates.Add([Wing(1, 1), Wing(-1, 1), Wing(-1, -1), Wing(1, -1)]);
            lines.Add(([Wing(1, -1), Wing(1, 1)], 3));
            lines.Add((plates[^1], 1));
        }
        foreach (var m in shown)
        {
            lines.Add(([(0, 0, 0), (m.X, m.Y, 0)], 1));
            lines.Add(([.. Enumerable.Range(0, 25).Select(i => (m.X + shownProp / 2 * Math.Cos(i * Math.PI / 12), m.Y + shownProp / 2 * Math.Sin(i * Math.PI / 12), 0.0))], 1));
        }
        var (cy, sy, ct, st) = (Math.Cos(yaw), Math.Sin(yaw), Math.Cos(tilt), Math.Sin(tilt));
        (double X, double Y) Project((double X, double Y, double Z) q) => (cy * q.X + sy * q.Y, -sy * st * q.X + cy * st * q.Y + ct * q.Z);
        var all = lines.SelectMany(l => l.Points).ToList();
        (double X, double Y, double Z) mid = (all.Average(q => q.X), all.Average(q => q.Y), all.Average(q => q.Z));
        var scale = 112 / Math.Max(all.Max(q => Math.Sqrt(Math.Pow(q.X - mid.X, 2) + Math.Pow(q.Y - mid.Y, 2) + Math.Pow(q.Z - mid.Z, 2))), 1e-6);
        Point Screen((double X, double Y, double Z) q)
        {
            var (x, y) = Project((q.X - mid.X, q.Y - mid.Y, q.Z - mid.Z));
            return new Point(140 + x * scale, 134 + y * scale);
        }
        foreach (var plate in plates)
            view.Children.Add(new Polygon { Points = [.. plate.Select(Screen)], Fill = Brushes.LightGray, Opacity = 0.6 });
        foreach (var (points, width) in lines)
            view.Children.Add(new Polyline { Points = [.. points.Select(Screen)], Stroke = Brushes.Black, StrokeThickness = width });
        var front = Screen((reach, 0, 0));
        var label = new TextBlock { Text = "Front" };
        Canvas.SetLeft(label, Math.Min(front.X + 4, 240));
        Canvas.SetTop(label, front.Y - 10);
        view.Children.Add(label);
        var title = new TextBlock { Text = "3D view: drag to turn. Thick line: leading edge." };
        Canvas.SetLeft(title, 4);
        Canvas.SetTop(title, 2);
        view.Children.Add(title);
    }
}
