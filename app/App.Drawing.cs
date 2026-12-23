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

    const double SectionWidth = 200, SectionHeight = 46;

    // The section of wing i from the last check, from the trailing edge over the top and back; a thin plate before the first check.
    (double X, double Z)[] Outline(int i) =>
        wingSections is { } all && i < all.Count && all[i]?["outline"] is JsonArray { Count: > 2 } points
            ? [.. points.OfType<JsonArray>().Select(p => ((double)p[0]!, (double)p[1]!))]
            : [(1, 0), (0.5, 0.03), (0, 0), (0.5, -0.03), (1, 0)];

    IBrush Shade((double X, double Y, double Z)[] face)
    {
        double nx = 0, ny = 0, nz = 0;  // Newell: also for the many corners of a tip
        for (var i = 0; i < face.Length; i++)
        {
            var (p, q) = (face[i], face[(i + 1) % face.Length]);
            nx += (p.Y - q.Y) * (p.Z + q.Z); ny += (p.Z - q.Z) * (p.X + q.X); nz += (p.X - q.X) * (p.Y + q.Y);
        }
        var size = Math.Max(Math.Sqrt(nx * nx + ny * ny + nz * nz), 1e-12);
        var light = 0.5 + 0.5 * Math.Abs(0.35 * nx + 0.25 * ny - 0.9 * nz) / size;
        var wing = ((ISolidColorBrush)UiTheme.Wing).Color;
        byte Mix(byte channel) => (byte)Math.Clamp(darkMode ? 0.9 * channel * light + 45 * light : 0.62 * channel + 97 * light, 0, 255);
        return new SolidColorBrush(Color.FromRgb(Mix(wing.R), Mix(wing.G), Mix(wing.B)));
    }

    internal static string SectionText(JsonNode s) =>
        $"{(s["airfoil"]?.ToString() is { } n ? n.Insert(4, " ") : (bool?)s["own"] == true ? "Your values" : "Symmetrical")}: no lift at {(double)s["zero_lift_deg"]!:0.0}°, largest lift coefficient of the wing {(double)s["cl_max"]!:0.00}, "
        + $"moment {(double)s["cm0"]!:0.000}, at the cruise Reynolds number of {(1000 * Math.Round((double)s["reynolds"]! / 1000)).ToString("N0", System.Globalization.CultureInfo.InvariantCulture)}.";

    // The section and its values below the airfoil box of each wing.
    void DrawSections()
    {
        for (var i = 0; i < wingRows.Count; i++)
        {
            var (row, s) = (wingRows[i], i < (wingSections?.Count ?? 0) ? wingSections![i] : null);
            row.Section.Children.Clear();
            row.Values.IsVisible = s != null;
            if (s == null) continue;
            var size = SectionWidth - 8;
            row.Section.Children.Add(new Line { StartPoint = new Point(4, SectionHeight / 2), EndPoint = new Point(4 + size, SectionHeight / 2), Stroke = UiTheme.Muted(darkMode), StrokeThickness = 0.8, StrokeDashArray = [4, 3] });
            row.Section.Children.Add(new Polygon { Points = [.. Outline(i).Select(p => new Point(4 + p.X * size, SectionHeight / 2 - p.Z * size))], Fill = UiTheme.Wing, Stroke = UiTheme.Wing, StrokeThickness = 1.2, Opacity = 0.85 });
            Avalonia.Automation.AutomationProperties.SetName(row.Section, $"Section of wing {i + 1}");
            row.Values.Text = SectionText(s);
        }
    }

    // The skin of a wing as aero.span_points places it: the point at aft (0 leading edge, 1 trailing edge) and up in chords, side -1 to 1, and the sides where the skin bends.
    internal static (Func<double, double, double, (double X, double Y, double Z)> At, double[] Sides) Skin(JsonObject w)
    {
        double N(string key) => AsDouble(w[key]) ?? 0;
        double span = N("span_m"), chord = N("area_m2") / Math.Max(span, 1e-6);
        double a = N("incidence_deg") * Math.PI / 180, dih = N("dihedral_deg") * Math.PI / 180, sw = N("sweep_deg") * Math.PI / 180;
        double[] c = w["position_m"] is JsonArray { Count: 3 } p ? [.. p.Select(x => AsDouble(x) ?? 0)] : [0, 0, 0];
        var (ux, uz) = (Math.Cos(a), -Math.Sin(a));
        var (nx0, nz0) = (-Math.Sin(a), -Math.Cos(a));
        var (cd, sd) = (Math.Cos(dih), Math.Sin(dih));
        var (wx, wy, wz) = (sd * nx0, cd, sd * nz0);
        var fin = Math.Abs(dih) >= 85.0 * Math.PI / 180.0;
        var halves = Math.Abs(c[1]) < 1e-3 && !fin;  // aero._centered: two mirrored halves, else one panel
        var tip = (fin ? sd >= 0 : c[1] >= 0 == cd >= 0) ? 1 : -1;  // aero._tip_sign: the side of the tip of one panel. The sweep goes from its root to its tip
        var symDih = halves && Math.Abs(dih) > 1e-4;
        // position_m is the quarter chord
        (double X, double Y, double Z) At(double aftX, double upZ, double side)
        {
            var along = (0.25 - aftX) * chord - (halves ? Math.Abs(side) : tip * side) * span / 2 * Math.Tan(sw);
            var (rise, across) = symDih ? (Math.Abs(side) * span / 2 * sd, side * span / 2 * cd) : (0, side * span / 2 * wy);
            var lean = symDih ? 0 : side * span / 2;  // one panel leans about the chord
            // the thickness is at 90 deg to the chord and to the panel
            var (tx, ty, tz) = symDih ? (cd * nx0, -Math.Sign(side) * sd, cd * nz0) : (cd * nx0, -sd, cd * nz0);
            var t = upZ * chord;
            return (c[0] + along * ux + rise * nx0 + lean * wx + t * tx, c[1] + across + t * ty, c[2] + along * uz + rise * nz0 + lean * wz + t * tz);
        }
        return (At, symDih || (halves && Math.Abs(sw) > 1e-4) ? [-1, 0, 1] : [-1, 1]);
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
        var (skin, edges, index) = (new List<(double X, double Y, double Z)[]>(), new List<(double X, double Y, double Z)[]>(), 0);
        if (shownWings is { Count: > 0 } wings)
        {
            foreach (var w in wings.OfType<JsonObject>())
            {
                var (Wing, sides) = Skin(w);
                var ring = Outline(index++);
                for (var s = 0; s + 1 < sides.Length; s++)
                    for (var i = 0; i + 1 < ring.Length; i++)
                    {
                        // the root of a half with dihedral: its own lean, so take the side just beside the centre
                        var (from, to) = (sides[s] == 0 ? 1e-9 : sides[s], sides[s + 1] == 0 ? -1e-9 : sides[s + 1]);
                        skin.Add([Wing(ring[i].X, ring[i].Z, from), Wing(ring[i + 1].X, ring[i + 1].Z, from), Wing(ring[i + 1].X, ring[i + 1].Z, to), Wing(ring[i].X, ring[i].Z, to)]);
                    }
                foreach (var tip in new[] { -1.0, 1.0 }) skin.Add([.. ring.Select(q => Wing(q.X, q.Z, tip))]);
                edges.Add([.. sides.Select(q => Wing(0, 0, q))]);
                edges.Add([.. sides.Select(q => Wing(1, 0, q))]);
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
        var all = lines.SelectMany(l => l.Points).Concat(edges.SelectMany(q => q)).ToList();
        (double X, double Y, double Z) mid = (all.Average(q => q.X), all.Average(q => q.Y), all.Average(q => q.Z));
        var scale = 128 / Math.Max(all.Max(q => Math.Sqrt(Math.Pow(q.X - mid.X, 2) + Math.Pow(q.Y - mid.Y, 2) + Math.Pow(q.Z - mid.Z, 2))), 1e-6);
        Point Screen((double X, double Y, double Z) q)
        {
            var (x, y) = Project((q.X - mid.X, q.Y - mid.Y, q.Z - mid.Z));
            return new Point(180 + x * scale, 155 + y * scale);
        }
        // the skin from the back to the front. A face is lighter when it looks up, so the curve of the section shows
        double Depth((double X, double Y, double Z)[] face) => face.Average(q => sy * ct * q.X - cy * ct * q.Y + st * q.Z);
        foreach (var face in skin.OrderByDescending(Depth))
        {
            var fill = Shade(face);
            view.Children.Add(new Polygon { Points = [.. face.Select(Screen)], Fill = fill, Stroke = face.Length > 4 ? leadStroke : fill, StrokeThickness = face.Length > 4 ? 0.9 : 0.6 });  // a tip has the outline of the section
        }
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
