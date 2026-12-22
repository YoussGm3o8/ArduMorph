// Technical blueprint 2D motor layout and shaded 3D orbit viewport (wings, coaxial Z, and canted thrust axes).
using System;
using System.Collections.Generic;
using System.Linq;
using System.Text.Json.Nodes;
using Avalonia;
using Avalonia.Controls;
using Avalonia.Controls.Documents;
using Avalonia.Controls.Shapes;
using Avalonia.Media;

namespace ArduMorph;

public partial class MainView
{
    const double Cx = 210, Cy = 185;
    IBrush CcwBrush => darkMode ? UiTheme.CcwOnDark : UiTheme.Ccw;  // the light blue has 3.5:1 on the dark canvas
    double Radius => Math.Max(shownProp / 2 * k, 22);

    void DrawTable()
    {
        var m = rows.Select(r =>
        {
            var ax = r.Extra["axis"] as JsonArray;
            return new MotorGeom(
                Number(r.Position[0].Text, 1000) ?? 0,
                Number(r.Position[1].Text, 1000) ?? 0,
                Number(r.Position[2].Text, 1000) ?? 0,
                r.Spin.SelectedIndex == 1,
                ax is { Count: 3 } ? AsDouble(ax[0]) ?? 0 : 0,
                ax is { Count: 3 } ? AsDouble(ax[1]) ?? 0 : 0,
                ax is { Count: 3 } ? AsDouble(ax[2]) ?? -1 : -1);
        }).ToArray();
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

    void Draw(MotorGeom[] motors, double prop, bool letters, bool lua)
    {
        (shown, shownProp, shownLetters, shownLua) = (motors, prop, letters, lua);
        Redraw();
    }

    // A small window scales the drawing down. The labels then get larger in the drawing, so that they stay readable on the screen.
    double drawingScale = 1;
    double LabelSize => Math.Max(12, 11.2 / Math.Max(drawingScale, 0.4));

    void FitLabels(Viewbox host)
    {
        if (host.Child!.TransformToVisual(host)?.M11 is not { } scale || scale <= 0 || Math.Abs(scale - drawingScale) < 0.01) return;
        drawingScale = scale;
        Avalonia.Threading.Dispatcher.UIThread.Post(Redraw);  // not in the layout pass
    }

    void Redraw()
    {
        drawing.Children.Clear();
        var cls = Frames[FrameIdx].Class;
        var m = cls is 6 or 11 ? [] : shown;  // a helicopter has rotor discs, not motors
        if (selected >= m.Length) selected = -1;
        var selBg = darkMode ? new SolidColorBrush(Color.Parse("#27272A")) : new SolidColorBrush(Color.Parse("#F4F4F5"));
        for (var j = 0; j < rows.Count; j++) rows[j].Row.Background = j == selected ? selBg : null;
        var armStroke = darkMode ? new SolidColorBrush(Color.Parse("#52525B")) : new SolidColorBrush(Color.Parse("#71717A"));
        var axisStroke = UiTheme.Hairline(darkMode);
        var ink = UiTheme.Ink(darkMode);
        var muted = UiTheme.Muted(darkMode);
        k = 132 / (Math.Max(m.Select(p => Math.Sqrt(p.X * p.X + p.Y * p.Y)).DefaultIfEmpty(0).Max(), 0.1) + shownProp / 2);
        var test = Enumerable.Range(0, m.Length).OrderBy(i => shownLua ? 0 : Math.Round((Math.Atan2(m[i].Y, m[i].X) * 180 / Math.PI + 360) % 360)).ThenBy(i => i).ToList();
        int MotorNum(int i) => m[i].Number > 0 ? m[i].Number : i + 1;
        string Letter(int i) => shownLetters
            ? (!string.IsNullOrEmpty(m[i].TestLetter) ? $" {m[i].TestLetter}" : $" {(char)('A' + test.IndexOf(i))}")
            : "";
        void Add(Control control, double x, double y) { Canvas.SetLeft(control, x); Canvas.SetTop(control, y); drawing.Children.Add(control); }

        // Subtle engineering crosshair axes
        drawing.Children.Add(new Line { StartPoint = new Point(Cx, 28), EndPoint = new Point(Cx, 332), Stroke = axisStroke, StrokeThickness = 1 });
        drawing.Children.Add(new Line { StartPoint = new Point(30, Cy), EndPoint = new Point(390, Cy), Stroke = axisStroke, StrokeThickness = 1 });
        Add(new TextBlock { Text = "Front (+X)", Width = 420, TextAlignment = TextAlignment.Center, FontSize = LabelSize, Foreground = muted }, 0, 10);

        if (cls is 6 or 11) DrawHeli(cls == 11, armStroke, muted, Add);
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
            var stroke = m[i].Cw ? UiTheme.Cw : CcwBrush;
            var fill = darkMode
                ? new SolidColorBrush(Color.Parse(m[i].Cw ? "#261C0E" : "#151E32"))
                : new SolidColorBrush(Color.Parse(m[i].Cw ? "#FFFBEB" : "#EFF6FF"));
            if (pair[0] == i)
                Add(new Ellipse { Width = 2 * r, Height = 2 * r, Stroke = stroke, StrokeThickness = pair.Contains(selected) ? 2.6 : 1.5, Fill = fill }, x - r, y - r);
            Add(new TextBlock
            {
                Text = $"{MotorNum(i)}{Letter(i)} {(m[i].Cw ? "CW" : "CCW")}", Width = 7 * LabelSize, TextAlignment = TextAlignment.Center,
                FontSize = LabelSize, FontFeatures = UiTheme.Tabular, FontWeight = i == selected ? FontWeight.SemiBold : FontWeight.Normal, Foreground = ink,
            }, x - 3.5 * LabelSize, y - 0.6 * LabelSize + (pair.Count > 1 ? (pair[0] == i ? -0.67 : 0.67) * LabelSize : 0));
        }
        if (cls is not (6 or 11))
            Add(new TextBlock
            {
                Width = 420, TextAlignment = TextAlignment.Center, FontSize = LabelSize, Foreground = muted,
                Inlines = [new Run("● ") { Foreground = CcwBrush, FontSize = 1.33 * LabelSize }, new Run("CCW    "), new Run("● ") { Foreground = UiTheme.Cw, FontSize = 1.33 * LabelSize }, new Run("CW")],
            }, 0, 360 - 1.66 * LabelSize);
        DrawWing();

        if (selected < 0)
            about.Text = Custom ? "Click canvas to add motor" : m.Length > 0 ? "Click a motor to inspect" : "";
        else
        {
            var sel = m[selected];
            var zPart = Math.Abs(sel.Z) > 1e-4 ? $", {Math.Abs(sel.Z) * 1000:0} mm {(sel.Z >= 0 ? "down" : "up")}" : "";
            about.Text = $"M{MotorNum(selected)}{(shownLetters ? $" ({Letter(selected).Trim()})" : "")}: {Math.Abs(sel.X) * 1000:0} mm {(sel.X >= 0 ? "fwd" : "aft")}, {Math.Abs(sel.Y) * 1000:0} mm {(sel.Y >= 0 ? "right" : "left")}{zPart}, {(sel.Cw ? "CW" : "CCW")}";
        }
    }

    // A helicopter from above: the main rotor disc and the tail rotor on its boom, or two tandem discs, to the scale of the panel values.
    void DrawHeli(bool dual, IBrush stroke, IBrush muted, Action<Control, double, double> add)
    {
        double Val(string path, double fallback)
        {
            var i = Array.FindIndex(Fields, f => f.Path == path);
            return Number(boxes[i][0].Text, Fields[i].Scale) is double v && v > 0 ? v : fallback;
        }
        var d = Val("heli.rotor_diameter_m", 1.0);
        var sep = dual ? Val("heli.dual_separation_m", d) : 0;
        var tail = dual ? 0 : Val("heli.tail_arm_m", 0.6 * d);
        var s = 132 / Math.Max(d / 2 + sep / 2, Math.Max(tail + 0.1 * d, d / 2));
        var fill = darkMode ? new SolidColorBrush(Color.Parse("#151E32")) : new SolidColorBrush(Color.Parse("#EFF6FF"));
        void Disc(double x, string label)
        {
            add(new Ellipse { Width = d * s, Height = d * s, Stroke = CcwBrush, StrokeThickness = 1.5, Fill = fill, Opacity = 0.9 }, Cx - d * s / 2, Cy - x * s - d * s / 2);
            add(new TextBlock { Text = label, Width = 10 * LabelSize, TextAlignment = TextAlignment.Center, FontSize = LabelSize, Foreground = muted }, Cx - 5 * LabelSize, Cy - x * s - 0.67 * LabelSize);
        }
        if (dual) { Disc(sep / 2, "Front rotor"); Disc(-sep / 2, "Rear rotor"); return; }
        Disc(0, "Main rotor");
        drawing.Children.Add(new Line { StartPoint = new Point(Cx, Cy + d * s / 2), EndPoint = new Point(Cx, Cy + tail * s), Stroke = stroke, StrokeThickness = 2 });
        var tr = 0.18 * d * s;  // the tail rotor turns in a vertical plane: a short bar from above
        drawing.Children.Add(new Line { StartPoint = new Point(Cx + 4, Cy + tail * s - tr / 2), EndPoint = new Point(Cx + 4, Cy + tail * s + tr / 2), Stroke = CcwBrush, StrokeThickness = 3 });
        add(new TextBlock { Text = "Tail rotor", FontSize = LabelSize, Foreground = muted }, Cx + 12, Cy + tail * s - 0.67 * LabelSize);
    }

    static ((double X, double Y, double Z) U, (double X, double Y, double Z) V) DiscBasis(double ax, double ay, double az)
    {
        var norm = Math.Sqrt(ax * ax + ay * ay + az * az);
        var (nx, ny, nz) = norm > 1e-9 ? (ax / norm, ay / norm, az / norm) : (0.0, 0.0, -1.0);
        var (hx, hy, hz) = Math.Abs(nx) < 0.9 ? (1.0, 0.0, 0.0) : (0.0, 1.0, 0.0);
        var (ux, uy, uz) = (ny * hz - nz * hy, nz * hx - nx * hz, nx * hy - ny * hx);
        var un = Math.Sqrt(ux * ux + uy * uy + uz * uz);
        (ux, uy, uz) = (ux / un, uy / un, uz / un);
        var (vx, vy, vz) = (ny * uz - nz * uy, nz * ux - nx * uz, nx * uy - ny * ux);
        return ((ux, uy, uz), (vx, vy, vz));
    }

    void DrawWing()
    {
        view.Children.Clear();
        var has3dMotors = shown.Any(m => Math.Abs(m.Z) > 0.005 || Math.Abs(m.Ax) > 0.02 || Math.Abs(m.Ay) > 0.02);
        var hasWings = shownWings is { Count: > 0 };
        viewBorder.IsVisible = hasWings || has3dMotors;
        if (!viewBorder.IsVisible) return;
        var reach = shown.Select(m => Math.Sqrt(m.X * m.X + m.Y * m.Y + m.Z * m.Z)).DefaultIfEmpty(0.1).Max() + shownProp / 2;
        var armStroke = darkMode ? new SolidColorBrush(Color.Parse("#71717A")) : new SolidColorBrush(Color.Parse("#52525B"));
        var leadStroke = UiTheme.Ink(darkMode);
        var lines = new List<((double X, double Y, double Z)[] Points, double Width, IBrush Stroke)> { ([(0, 0, 0), (reach, 0, 0)], 1.2, armStroke) };
        var plates = new List<(double X, double Y, double Z)[]>();
        if (shownWings is { Count: > 0 } wings)
        {
            foreach (var w in wings.OfType<JsonObject>())
            {
                double N(string key) => AsDouble(w[key]) ?? 0;
                double span = N("span_m"), chord = N("area_m2") / Math.Max(span, 1e-6);
                double a = N("incidence_deg") * Math.PI / 180, dih = N("dihedral_deg") * Math.PI / 180, sw = N("sweep_deg") * Math.PI / 180;
                double[] c = w["position_m"] is JsonArray { Count: 3 } p ? [.. p.Select(x => AsDouble(x) ?? 0)] : [0, 0, 0];
                var (ux, uz) = (Math.Cos(a), -Math.Sin(a));
                var (nx0, nz0) = (-Math.Sin(a), -Math.Cos(a));
                var (cd, sd) = (Math.Cos(dih), Math.Sin(dih));
                var (wx, wy, wz) = (sd * nx0, cd, sd * nz0);
                var sweepTan = Math.Tan(sw);
                var symDih = Math.Abs(c[1]) < 1e-3 && Math.Abs(dih) > 1e-4 && Math.Abs(dih) < 85.0 * Math.PI / 180.0;
                (double X, double Y, double Z) Wing(double along, double side)
                {
                    var aft = Math.Abs(side) * span / 2 * sweepTan;
                    if (symDih)
                    {
                        var up = Math.Abs(side) * span / 2 * sd;
                        return (c[0] + (along * chord / 2 - aft) * ux + up * nx0,
                                c[1] + side * span / 2 * cd,
                                c[2] + (along * chord / 2 - aft) * uz + up * nz0);
                    }
                    return (c[0] + (along * chord / 2 - aft) * ux + side * span / 2 * wx,
                            c[1] + side * span / 2 * wy,
                            c[2] + (along * chord / 2 - aft) * uz + side * span / 2 * wz);
                }
                if (Math.Abs(sw) > 1e-4 || symDih)
                {
                    var poly = new[] { Wing(1, -1), Wing(1, 0), Wing(1, 1), Wing(-1, 1), Wing(-1, 0), Wing(-1, -1) };
                    plates.Add(poly);
                    lines.Add(([Wing(1, -1), Wing(1, 0), Wing(1, 1)], 2.6, leadStroke));
                    lines.Add(([.. poly, poly[0]], 1.1, UiTheme.Wing));
                }
                else
                {
                    var poly = new[] { Wing(1, 1), Wing(-1, 1), Wing(-1, -1), Wing(1, -1) };
                    plates.Add(poly);
                    lines.Add(([Wing(1, -1), Wing(1, 1)], 2.6, leadStroke));
                    lines.Add(([.. poly, poly[0]], 1.1, UiTheme.Wing));
                }
            }
        }
        foreach (var m in shown)
        {
            var rStroke = m.Cw ? UiTheme.Cw : CcwBrush;
            var (u, v) = DiscBasis(m.Ax, m.Ay, m.Az);
            lines.Add(([(0, 0, 0), (m.X, m.Y, m.Z)], 1.3, armStroke));
            var r = shownProp / 2;
            lines.Add(([.. Enumerable.Range(0, 25).Select(i =>
            {
                var ang = i * Math.PI / 12;
                var (ca, sa) = (Math.Cos(ang), Math.Sin(ang));
                return (m.X + r * (ca * u.X + sa * v.X), m.Y + r * (ca * u.Y + sa * v.Y), m.Z + r * (ca * u.Z + sa * v.Z));
            })], 1.3, rStroke));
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
        var label = new TextBlock { Text = "+X", FontSize = LabelSize, Foreground = leadStroke };
        Canvas.SetLeft(label, Math.Min(front.X + 4, 354 - 2 * LabelSize));
        Canvas.SetTop(label, front.Y - 0.67 * LabelSize);
        view.Children.Add(label);
        var title = new TextBlock { Text = "3D view (drag to orbit)", FontSize = LabelSize, Foreground = UiTheme.Muted(darkMode) };
        Canvas.SetLeft(title, 4);
        Canvas.SetTop(title, 6);
        view.Children.Add(title);
    }
}
