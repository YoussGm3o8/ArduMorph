// Form <-> JSON specification conversion, built-in presets, per-motor overrides, and wing tables.
using System;
using System.Globalization;
using System.Linq;
using System.Text.Json.Nodes;
using Avalonia;
using Avalonia.Controls;
using Avalonia.Layout;
using Avalonia.Media;

namespace ArduMorph;

public partial class MainView
{
    static readonly (string Name, string Json)[] Presets =
    [
        ("Quad 10\" (Example)", """
            {"name": "quad10", "frame": {"class": 1, "type": 1, "size_m": 0.5}, "mass": {"min_kg": 1.1, "max_kg": 2.1},
             "motor": {"kv": 920, "stator_diameter_mm": 22, "stator_height_mm": 16}, "prop": {"diameter_in": 10, "pitch_in": 4.5, "blades": 2}, "battery": {"cells": 4}}
            """),
        ("Hexa 15\" Heavy", """
            {"name": "hexa15", "frame": {"class": 2, "type": 1, "size_m": 0.85}, "mass": {"min_kg": 4.2, "max_kg": 6.8},
             "motor": {"kv": 380, "stator_diameter_mm": 40, "stator_height_mm": 10}, "prop": {"diameter_in": 15, "pitch_in": 5.5, "blades": 2}, "battery": {"cells": 6}}
            """),
        ("Tricopter", """
            {"name": "tricopter", "frame": {"class": 7, "type": 0, "size_m": 0.58}, "mass": {"min_kg": 1.1, "max_kg": 1.4},
             "motor": {"kv": 920, "stator_diameter_mm": 22, "stator_height_mm": 16}, "prop": {"diameter_in": 10, "pitch_in": 4.5, "blades": 2},
             "battery": {"cells": 4}, "yaw_servo": {"max_deg": 30, "tau_s": 0.04}}
            """),
        ("Tri-Tiltrotor (10\" + 14\")", """
            {"name": "tricopter_tiltrotor", "frame": {"class": 7, "type": 0, "size_m": 0.78}, "mass": {"min_kg": 2.2, "max_kg": 2.7},
             "motor": {"kv": 620, "stator_diameter_mm": 28, "stator_height_mm": 10}, "prop": {"diameter_in": 10, "pitch_in": 5.0, "blades": 2},
             "battery": {"cells": 6}, "yaw_servo": {"max_deg": 30, "tau_s": 0.04},
             "motors": [{"index": 3, "diameter_in": 14, "pitch_in": 6.0, "kv": 420, "stator_diameter_mm": 35, "stator_height_mm": 12}]}
            """),
        ("Winged Tailsitter (45°)", """
            {"name": "wing45", "frame": {"class": 1, "type": 1, "size_m": 0.5}, "mass": {"min_kg": 1.6, "max_kg": 2.1},
             "motor": {"kv": 920, "stator_diameter_mm": 22, "stator_height_mm": 16}, "prop": {"diameter_in": 10, "pitch_in": 5.5, "blades": 2},
             "battery": {"cells": 4}, "aero": {"cruise_ms": 18},
             "wings": [{"span_m": 1.2, "area_m2": 0.24, "incidence_deg": 45, "mass_kg": 0.25, "position_m": [-0.03, 0, -0.03]}]}
            """),
    ];
    static readonly string[] PresetNames = [.. Presets.Select(p => p.Name)];

    static string Show(double x) => x.ToString("0.#########", CultureInfo.InvariantCulture);

    static double? Number(string? text, double scale = 1) =>
        double.TryParse((text ?? "").Trim().Replace(',', '.'), NumberStyles.Float, CultureInfo.InvariantCulture, out var x) && double.IsFinite(x) ? x / scale : null;

    static JsonNode? Get(JsonObject d, string path) => path.Split('.').Aggregate((JsonNode?)d, (node, key) => node is JsonObject o ? o[key] : null);

    static void Set(JsonObject d, string path, JsonNode? value)
    {
        var keys = path.Split('.');
        var tbl = keys.Length == 1 ? d : (d[keys[0]] ??= new JsonObject()).AsObject();
        if (value == null) tbl.Remove(keys[^1]);
        else tbl[keys[^1]] = value;
    }

    bool Custom => Frames[frame.SelectedIndex].Class == 0;

    (JsonObject? Spec, string? Error) Read()
    {
        var d = spec.DeepClone().AsObject();
        var wing = hasWing.IsChecked == true;
        for (var i = 0; i < Fields.Length; i++)
        {
            var (group, label, _, path, scale, size) = Fields[i];
            if (group == "wing" && !wing) continue;
            var text = boxes[i].Select(b => (b.Text ?? "").Trim()).ToArray();
            var x = text.Select(t => Number(t, scale)).ToArray();
            if (text.All(t => t == "")) Set(d, path, null);
            else if (x.Any(v => v == null)) return (null, size == 1 ? $"{label}: enter a number." : $"{label}: enter the {size} numbers, or none.");
            else Set(d, path, size == 1 ? x[0] : new JsonArray([.. x.Select(v => JsonValue.Create(v!.Value))]));
        }
        d.Remove("wing");
        if (wing)
        {
            var wings = new JsonArray();
            for (var i = 0; i < wingRows.Count; i++)
            {
                var x = wingRows[i].Select((b, j) => Number(b.Text, WingColumns[j].Scale)).ToArray();
                if (x.Any(v => v == null)) return (null, $"Wing {i + 1}: enter span, area, angle, weight, and position.");
                var t = new JsonObject();
                for (var j = 0; j < 4; j++) t[WingColumns[j].Key] = x[j];
                t["position_m"] = new JsonArray([.. x.Skip(4).Select(v => JsonValue.Create(v!.Value))]);
                wings.Add((JsonNode)t);
            }
            d["wings"] = wings;
        }
        else { d.Remove("wings"); d.Remove("aero"); }

        Set(d, "esc.telemetry", telemetry.IsChecked == true ? JsonValue.Create(true) : null);
        if (d["esc"] is JsonObject { Count: 0 }) d.Remove("esc");
        Set(d, "controller.fast_rate", fastRate.IsChecked == true ? JsonValue.Create(true) : null);
        if (d["controller"] is JsonObject { Count: 0 }) d.Remove("controller");

        var payload = (double?)d["payload"];
        d.Remove("payload");
        Set(d, "mass.max_kg", payload + (double?)Get(d, "mass.min_kg"));
        var (_, kind, type) = Frames[frame.SelectedIndex];
        if (kind == 0)
        {
            Set(d, "frame.size_m", null);
            var motors = new JsonArray();
            for (var i = 0; i < rows.Count; i++)
            {
                var p = rows[i].Position.Select(b => Number(b.Text, 1000)).ToArray();
                if (p.Any(v => v == null)) return (null, $"Motor {i + 1}: enter forward, right, and down positions in mm.");
                var m = rows[i].Extra.DeepClone().AsObject();
                m["position_m"] = new JsonArray([.. p.Select(v => JsonValue.Create(v!.Value))]);
                m["spin"] = rows[i].Spin.SelectedIndex == 1 ? "cw" : "ccw";
                motors.Add((JsonNode)m);
            }
            d["motors"] = motors;
        }
        else
        {
            Set(d, "frame.class", kind);
            Set(d, "frame.type", type);
            var (ov, ovErr) = ReadOverrides();
            if (ovErr != null) return (null, ovErr);
            if (ov is { Count: > 0 }) d["motors"] = ov;
            else d.Remove("motors");
        }
        if (d["frame"] is JsonObject { Count: 0 }) d.Remove("frame");
        return (d, null);
    }

    (JsonArray? Overrides, string? Error) ReadOverrides()
    {
        if (overrideRows.Count == 0) return (null, null);
        var arr = new JsonArray();
        for (var i = 0; i < overrideRows.Count; i++)
        {
            var r = overrideRows[i];
            var idx = Number(r.Index.Text);
            if (idx is null || idx < 1 || idx % 1 != 0) return (null, $"Motor override {i + 1}: enter a valid 1-based motor index.");
            var m = new JsonObject { ["index"] = (int)idx.Value };
            (string Key, TextBox Box)[] pairs = [("diameter_in", r.PropIn), ("pitch_in", r.PitchIn), ("kv", r.Kv), ("stator_diameter_mm", r.StatorD), ("stator_height_mm", r.StatorH)];
            foreach (var (key, box) in pairs)
            {
                var txt = (box.Text ?? "").Trim();
                if (txt == "") continue;
                var val = Number(txt);
                if (val is null) return (null, $"Motor override #{(int)idx.Value}: {key} must be a number.");
                m[key] = val.Value;
            }
            arr.Add((JsonNode)m);
        }
        return (arr, null);
    }

    void Load(JsonObject d)
    {
        var hasPos = d["motors"] is JsonArray ma && ma.OfType<JsonObject>().Any(m => m["position_m"] != null);
        var index = hasPos ? Frames.Length - 1 : Array.FindIndex(Frames, f => f.Class == (int?)(double?)Get(d, "frame.class") && f.Type == (int?)(double?)Get(d, "frame.type"));
        if (index < 0)
        {
            ShowBanner("This frame class/type is not in the dropdown. Use Custom layout or the CLI.", isError: true);
            return;
        }
        edits++;
        loading = true;
        if (d["wing"] is JsonObject one)
        {
            var aero = new JsonObject();
            foreach (var key in new[] { "cruise_ms", "cd0", "body_drag_area_m2" })
                if (one[key] is JsonNode v) aero[key] = v.DeepClone();
            d["aero"] = aero;
            d["wings"] = new JsonArray(one.DeepClone());
            d.Remove("wing");
        }
        spec = d;
        table.Children.Clear(); rows.Clear();
        overrideTable.Children.Clear(); overrideRows.Clear();
        wingTable.Children.Clear(); wingRows.Clear();
        foreach (var w in (d["wings"] as JsonArray ?? []).OfType<JsonObject>()) AddWing(w);
        if (hasPos)
        {
            foreach (var m in (d["motors"] as JsonArray ?? []).OfType<JsonObject>())
            {
                var extra = m.DeepClone().AsObject();
                extra.Remove("position_m"); extra.Remove("spin");
                AddRow([.. (m["position_m"] as JsonArray ?? []).Select(x => (double)x! * 1000)], (string?)m["spin"] == "cw", extra);
            }
        }
        else if (d["motors"] is JsonArray ovs)
        {
            foreach (var m in ovs.OfType<JsonObject>()) AddOverrideRow(m);
            overrideCard.IsExpanded = overrideRows.Count > 0;
        }
        frame.SelectedIndex = index;
        var isCustom = Frames[index].Class == 0;
        boxes[0][0].IsEnabled = !isCustom;
        custom.IsVisible = isCustom;
        overrideCard.IsVisible = !isCustom;
        for (var i = 0; i < Fields.Length; i++)
        {
            var (_, _, _, path, scale, size) = Fields[i];
            var value = path == "payload" ? (double?)Get(d, "mass.max_kg") - (double?)Get(d, "mass.min_kg") : Get(d, path);
            for (var j = 0; j < size; j++)
                boxes[i][j].Text = (size == 1 ? value : value?[j]) is { } x && !double.IsNaN((double)x) ? Show((double)x * scale) : "";
        }
        fastRate.IsChecked = (bool?)Get(d, "controller.fast_rate") == true;
        telemetry.IsChecked = (bool?)Get(d, "esc.telemetry") == true;
        hasWing.IsChecked = d["wings"] != null;
        tune.Content = Get(d, "motor.tau_s") == null ? "First-Flight Tune" : "Final Tune";
        result.Text = "";
        marginLine.IsVisible = false;
        outputDrawer.IsVisible = false;
        files.Children.Clear();
        loading = false;
        if (Custom) DrawTable();
        timer.Stop();
        timer.Start();
    }

    void Changed(TextBox? source = null)
    {
        if (loading) return;
        edits++;
        result.Text = "";
        marginLine.IsVisible = false;
        outputDrawer.IsVisible = false;
        if (Get(spec, "motor.tau_s") != null)
        {
            foreach (var p in Measured) Set(spec, p, null);
            loading = true;
            foreach (var b in Fields.Select((f, i) => (f.Path, i)).Where(f => Measured.Contains(f.Path)).SelectMany(f => boxes[f.i]).Where(b => b != source))
                b.Text = "";
            loading = false;
            outputDrawer.IsVisible = true;
            result.Text = "Airframe changed; flight-log calibration values were cleared.";
            tune.Content = "First-Flight Tune";
        }
        files.Children.Clear();
        if (Custom) DrawTable();
        timer.Stop();
        timer.Start();
    }

    void AddRow(double[] mm, bool cw, JsonObject? extra = null)
    {
        var position = mm.Concat([0, 0, 0]).Take(3).Select(v => new TextBox { Width = 62, Height = 26, MinHeight = 26, FontSize = 11.5, FontFamily = UiTheme.Mono, Padding = new Thickness(4, 2), Text = Show(Math.Round(v, 1)) }).ToArray();
        var spin = new ComboBox { ItemsSource = new[] { "CCW", "CW" }, SelectedIndex = cw ? 1 : 0, Width = 66, MinHeight = 26, FontSize = 11.5, Padding = new Thickness(6, 2) };
        var number = new TextBlock { Width = 22, VerticalAlignment = VerticalAlignment.Center, Text = $"{rows.Count + 1}", FontWeight = FontWeight.SemiBold };
        var panel = new StackPanel { Orientation = Orientation.Horizontal, Spacing = 4 };
        var row = new MotorRow(new Border { Child = panel, Padding = new Thickness(2), CornerRadius = new CornerRadius(4) }, number, position, spin, extra ?? new JsonObject());
        var remove = new Button { Content = "✕", Padding = new Thickness(8, 4) };
        remove.Click += (_, _) => { table.Children.Remove(row.Row); rows.Remove(row); selected = -1; MotorsChanged(); };
        panel.Children.AddRange([number, .. position, spin, remove]);
        foreach (var control in panel.Children) control.GotFocus += (_, _) => Select(rows.IndexOf(row));
        foreach (var box in position) box.TextChanging += (_, _) => MotorsChanged();
        spin.SelectionChanged += (_, _) => MotorsChanged();
        rows.Add(row);
        table.Children.Add(row.Row);
    }

    static StackPanel OverrideHeader()
    {
        var h = new StackPanel { Orientation = Orientation.Horizontal, Spacing = 3 };
        h.Children.AddRange(new[] { ("#", 36), ("Prop", 48), ("Pitch", 48), ("KV", 50), ("SD", 46), ("SH", 46) }
            .Select(x => new TextBlock { Text = x.Item1, Width = x.Item2, FontSize = 10.5 }));
        return h;
    }

    void AddOverrideRow(JsonObject? m = null)
    {
        string Str(string k) => m?[k] is JsonValue v && v.TryGetValue(out double d) ? Show(d) : "";
        TextBox Cell(double w, string txt, string ph) => new() { Width = w, Height = 26, MinHeight = 26, FontSize = 11.5, FontFamily = UiTheme.Mono, Padding = new Thickness(4, 2), Text = txt, PlaceholderText = ph };
        var idx = Cell(36, m?["index"]?.ToString() ?? $"{Math.Max(1, overrideRows.Count + 1)}", "#");
        var propIn = Cell(48, Str("diameter_in"), "in");
        var pitchIn = Cell(48, Str("pitch_in"), "in");
        var kv = Cell(50, Str("kv"), "KV");
        var sd = Cell(46, Str("stator_diameter_mm"), "mm");
        var sh = Cell(46, Str("stator_height_mm"), "mm");
        var remove = new Button { Content = "✕", Padding = new Thickness(6, 2), MinHeight = 26, FontSize = 11 };
        var panel = new StackPanel { Orientation = Orientation.Horizontal, Spacing = 3 };
        var row = new OverrideRow(panel, idx, propIn, pitchIn, kv, sd, sh);
        panel.Children.AddRange([idx, propIn, pitchIn, kv, sd, sh, remove]);
        remove.Click += (_, _) => { overrideTable.Children.Remove(panel); overrideRows.Remove(row); Changed(); };
        foreach (var b in new[] { idx, propIn, pitchIn, kv, sd, sh }) b.TextChanging += (_, _) => Changed();
        overrideRows.Add(row);
        overrideTable.Children.Add(panel);
    }

    static StackPanel WingHeader()
    {
        var header = new StackPanel { Orientation = Orientation.Horizontal, Spacing = 3 };
        header.Children.AddRange(new[] { "Span", "Area", "Deg", "Mass", "Fwd", "Rgt", "Dn" }.Select(t => new TextBlock { Text = t, Width = 42, FontSize = 10.5 }));
        return header;
    }

    void AddWing(JsonObject? w = null)
    {
        double?[] x = w == null ? new double?[7] : [.. WingColumns.Take(4).Select(c => (double?)w[c.Key]), .. (w["position_m"] as JsonArray ?? [null, null, null]).Select(v => (double?)v)];
        var wingBoxes = WingColumns.Select((c, j) => new TextBox { Width = 42, Height = 26, MinHeight = 26, FontSize = 11, FontFamily = UiTheme.Mono, Padding = new Thickness(3, 2), Text = x.ElementAtOrDefault(j) is double v ? Show(v * c.Scale) : "" }).ToArray();
        var remove = new Button { Content = "✕", Padding = new Thickness(6, 2), MinHeight = 26, FontSize = 11 };
        var row = new StackPanel { Orientation = Orientation.Horizontal, Spacing = 3 };
        row.Children.AddRange([.. wingBoxes, remove]);
        remove.Click += (_, _) => { wingTable.Children.Remove(row); wingRows.Remove(wingBoxes); Changed(); };
        foreach (var box in wingBoxes) box.TextChanging += (_, _) => Changed();
        wingRows.Add(wingBoxes);
        wingTable.Children.Add(row);
    }

    void MotorsChanged()
    {
        if (loading) return;
        spec.Remove("frame");
        for (var i = 0; i < rows.Count; i++) rows[i].Number.Text = $"{i + 1}";
        Changed();
    }
}
