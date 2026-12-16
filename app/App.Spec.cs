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
        ("Quad V-Tail (40° cant)", """
            {"name": "quad_vtail", "frame": {"class": 1, "type": 4, "size_m": 0.65}, "mass": {"min_kg": 1.1, "max_kg": 1.4},
             "motor": {"kv": 980, "stator_diameter_mm": 22, "stator_height_mm": 16}, "prop": {"diameter_in": 8, "pitch_in": 4.5, "blades": 2}, "battery": {"cells": 4}}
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
        var cls = Frames[frame.SelectedIndex].Class;
        var vtolKind = wing ? VtolModes[Math.Max(0, vtolMode.SelectedIndex)].Kind : null;
        for (var i = 0; i < Fields.Length; i++)
        {
            var (group, label, _, path, scale, size, _, _) = Fields[i];
            if (group == "wing" && !wing) continue;
            if (group == "tri" && cls != 7) continue;
            if (group == "bi" && cls != 10) continue;
            if (group == "vane" && cls is not (8 or 9)) continue;
            if (group == "vtol" && vtolKind != "tiltrotor") continue;
            var text = boxes[i].Select(b => (b.Text ?? "").Trim()).ToArray();
            var x = text.Select(t => Number(t, scale)).ToArray();
            if (text.All(t => t == "")) Set(d, path, null);
            else if (x.Any(v => v == null)) return (null, size == 1 ? $"{label}: enter a number." : $"{label}: enter the {size} numbers, or none.");
            else Set(d, path, size == 1 ? x[0] : new JsonArray([.. x.Select(v => JsonValue.Create(v!.Value))]));
        }
        if (cls != 7) d.Remove("yaw_servo");
        if (cls != 10) d.Remove("tilt");
        if (cls is not (8 or 9)) d.Remove("vanes");
        foreach (var k in new[] { "yaw_servo", "tilt", "vanes" })
            if (d[k] is JsonObject { Count: 0 }) d.Remove(k);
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
            if (vtolKind != null) Set(d, "vtol.type", JsonValue.Create(vtolKind));
            else d.Remove("vtol");
        }
        else { d.Remove("wings"); d.Remove("aero"); d.Remove("vtol"); }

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
            var m = r.Extra.DeepClone().AsObject();
            m["index"] = (int)idx.Value;
            (string Key, TextBox Box)[] pairs = [("diameter_in", r.PropIn), ("pitch_in", r.PitchIn), ("kv", r.Kv), ("stator_diameter_mm", r.StatorD), ("stator_height_mm", r.StatorH)];
            foreach (var (key, box) in pairs)
            {
                var txt = (box.Text ?? "").Trim();
                if (txt == "") { m.Remove(key); continue; }
                var val = Number(txt);
                if (val is null) return (null, $"Motor override #{(int)idx.Value}: {key} must be a number.");
                m[key] = val.Value;
            }
            var cantTxt = (r.CantDeg.Text ?? "").Trim();
            if (cantTxt != "")
            {
                var cant = Number(cantTxt);
                if (cant is null || Math.Abs(cant.Value) > 85) return (null, $"Motor override #{(int)idx.Value}: cant angle must be between -85° and 85°.");
                var rad = cant.Value * Math.PI / 180.0;
                var motorIdx = (int)idx.Value - 1;
                var outSign = (motorIdx >= 0 && motorIdx < shown.Length && shown[motorIdx].Y < -1e-6) ? -1.0 : 1.0;
                m["axis"] = new JsonArray(0.0, Math.Round(outSign * Math.Sin(rad), 5), Math.Round(-Math.Cos(rad), 5));
            }
            else m.Remove("axis");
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
        wingCard.IsExpanded = wingRows.Count > 0;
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
        var cls = Frames[index].Class;
        var isCustom = cls == 0;
        boxes[0][0].IsEnabled = !isCustom;
        custom.IsVisible = isCustom;
        overrideCard.IsVisible = !isCustom;
        triPanel.IsVisible = cls == 7;
        biPanel.IsVisible = cls == 10;
        vanePanel.IsVisible = cls is 8 or 9;
        var vk = (string?)Get(d, "vtol.type");
        var vIdx = Array.FindIndex(VtolModes, v => v.Kind == vk);
        vtolMode.SelectedIndex = vIdx >= 0 ? vIdx : 0;
        vtolPanel.IsVisible = vk == "tiltrotor";
        for (var i = 0; i < Fields.Length; i++)
        {
            var (_, _, _, path, scale, size, _, _) = Fields[i];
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

    static StackPanel LabeledInput(string label, TextBox box, string? tip = null)
    {
        var lbl = new TextBlock { Classes = { "muted" }, Text = label, FontSize = 10.5 };
        if (tip != null) { ToolTip.SetTip(lbl, tip); ToolTip.SetTip(box, tip); }
        return new StackPanel { Spacing = 2, Children = { lbl, box } };
    }

    void AddRow(double[] mm, bool cw, JsonObject? extra = null)
    {
        var position = mm.Concat([0, 0, 0]).Take(3).Select(v => UiTheme.NumericBox(NumericKind.SignedFloat, Show(Math.Round(v, 1)))).ToArray();
        var spin = new ComboBox { ItemsSource = new[] { "CCW", "CW" }, SelectedIndex = cw ? 1 : 0, HorizontalAlignment = HorizontalAlignment.Stretch, MinHeight = 26, FontSize = 11.5, Padding = new Thickness(6, 2) };
        var number = new TextBlock { VerticalAlignment = VerticalAlignment.Center, Text = $"{rows.Count + 1}", FontWeight = FontWeight.SemiBold, FontSize = 11.5 };
        var grid = new Grid { ColumnDefinitions = new ColumnDefinitions("22,*,4,*,4,*,4,68,4,28") };
        var remove = new Button { Content = "×", Padding = new Thickness(6, 2), MinHeight = 26, FontSize = 11 };
        Grid.SetColumn(number, 0); Grid.SetColumn(position[0], 1); Grid.SetColumn(position[1], 3); Grid.SetColumn(position[2], 5); Grid.SetColumn(spin, 7); Grid.SetColumn(remove, 9);
        grid.Children.AddRange([number, position[0], position[1], position[2], spin, remove]);
        var row = new MotorRow(new Border { Child = grid, Padding = new Thickness(2), CornerRadius = new CornerRadius(4) }, number, position, spin, extra ?? new JsonObject());
        remove.Click += (_, _) => { table.Children.Remove(row.Row); rows.Remove(row); selected = -1; MotorsChanged(); };
        foreach (var control in grid.Children) control.GotFocus += (_, _) => Select(rows.IndexOf(row));
        foreach (var box in position) box.TextChanging += (_, _) => MotorsChanged();
        spin.SelectionChanged += (_, _) => MotorsChanged();
        rows.Add(row);
        table.Children.Add(row.Row);
    }

    void AddOverrideRow(JsonObject? m = null)
    {
        string Str(string k) => m?[k] is JsonValue v && v.TryGetValue(out double d) ? Show(d) : "";
        var cantInit = "";
        if (m?["axis"] is JsonArray { Count: 3 } ax)
        {
            double ay = (double)ax[1]!, az = (double)ax[2]!;
            var motorIdx = (int)(m["index"] is JsonValue iv && iv.TryGetValue(out int mi) ? mi : 0) - 1;
            var outSign = (motorIdx >= 0 && motorIdx < shown.Length && shown[motorIdx].Y < -1e-6) ? -1.0 : 1.0;
            cantInit = Show(Math.Round(Math.Atan2(outSign * ay, -az) * 180.0 / Math.PI, 1));
        }
        var extra = m?.DeepClone().AsObject() ?? new JsonObject();
        var idx = UiTheme.NumericBox(NumericKind.UnsignedInt, m?["index"]?.ToString() ?? $"{Math.Max(1, overrideRows.Count + 1)}", "#");
        var propIn = UiTheme.NumericBox(NumericKind.UnsignedFloat, Str("diameter_in"), "in");
        var pitchIn = UiTheme.NumericBox(NumericKind.UnsignedFloat, Str("pitch_in"), "in");
        var cantDeg = UiTheme.NumericBox(NumericKind.SignedFloat, cantInit, "0°");
        var kv = UiTheme.NumericBox(NumericKind.UnsignedFloat, Str("kv"), "KV");
        var sd = UiTheme.NumericBox(NumericKind.UnsignedFloat, Str("stator_diameter_mm"), "mm");
        var sh = UiTheme.NumericBox(NumericKind.UnsignedFloat, Str("stator_height_mm"), "mm");
        var remove = UiTheme.RemoveButton("Remove");

        var head = new Grid { ColumnDefinitions = new ColumnDefinitions("*,Auto") };
        head.Children.Add(new TextBlock { Text = "Motor Override", FontSize = 11.5, FontWeight = FontWeight.SemiBold, VerticalAlignment = VerticalAlignment.Center });
        Grid.SetColumn(remove, 1); head.Children.Add(remove);

        var r1 = new Grid { ColumnDefinitions = new ColumnDefinitions("56,8,*,8,*,8,*") };
        var i1 = LabeledInput("Motor #", idx, "1-based ArduPilot motor output number to override (e.g. 3 for rear motor of a tricopter).");
        var i2 = LabeledInput("Prop (in)", propIn, "Override propeller diameter (in) for this motor. Blank inherits default.");
        var i3 = LabeledInput("Pitch (in)", pitchIn, "Override propeller pitch (in) for this motor. Blank scales with diameter.");
        var i4 = LabeledInput("Cant (°)", cantDeg, "Outward motor tilt from vertical (deg). Positive tilts outward (e.g. +40° on V-Tail M2 & M4), negative tilts inward (A-Tail).");
        Grid.SetColumn(i1, 0); Grid.SetColumn(i2, 2); Grid.SetColumn(i3, 4); Grid.SetColumn(i4, 6);
        r1.Children.AddRange([i1, i2, i3, i4]);

        var r2 = new Grid { ColumnDefinitions = new ColumnDefinitions("*,8,*,8,*") };
        var j1 = LabeledInput("KV", kv, "Override motor KV (RPM/V) for this motor.");
        var j2 = LabeledInput("Stator D (mm)", sd, "Override motor stator diameter (mm). Used to estimate resistance and motor mass.");
        var j3 = LabeledInput("Stator H (mm)", sh, "Override motor stator height (mm). Used to estimate resistance and motor mass.");
        Grid.SetColumn(j1, 0); Grid.SetColumn(j2, 2); Grid.SetColumn(j3, 4);
        r2.Children.AddRange([j1, j2, j3]);

        var content = new StackPanel { Spacing = UiTheme.SpaceSm, Children = { head, r1, r2 } };
        var box = new Border
        {
            Classes = { "subpanel" }, CornerRadius = UiTheme.Radius, BorderThickness = new Thickness(1),
            Padding = UiTheme.PadSubPanel, Background = UiTheme.SubPanelBg(darkMode), BorderBrush = UiTheme.Hairline(darkMode),
            Child = content,
        };
        var row = new OverrideRow(content, idx, propIn, pitchIn, kv, sd, sh, cantDeg, extra);
        remove.Click += (_, _) => { overrideTable.Children.Remove(box); overrideRows.Remove(row); Changed(); };
        foreach (var b in new[] { idx, propIn, pitchIn, cantDeg, kv, sd, sh }) b.TextChanging += (_, _) => Changed();
        overrideRows.Add(row);
        overrideTable.Children.Add(box);
    }

    void AddWing(JsonObject? w = null)
    {
        double?[] x = w == null ? new double?[7] : [.. WingColumns.Take(4).Select(c => (double?)w[c.Key]), .. (w["position_m"] as JsonArray ?? [null, null, null]).Select(v => (double?)v)];
        NumericKind[] kinds = [NumericKind.UnsignedFloat, NumericKind.UnsignedFloat, NumericKind.SignedFloat, NumericKind.UnsignedFloat,
                               NumericKind.SignedFloat, NumericKind.SignedFloat, NumericKind.SignedFloat];
        var wingBoxes = WingColumns.Select((c, j) => UiTheme.NumericBox(kinds[j], x.ElementAtOrDefault(j) is double v ? Show(v * c.Scale) : "")).ToArray();
        var remove = UiTheme.RemoveButton("Remove");

        var head = new Grid { ColumnDefinitions = new ColumnDefinitions("*,Auto") };
        head.Children.Add(new TextBlock { Text = $"Wing {wingRows.Count + 1}", FontSize = 11.5, FontWeight = FontWeight.SemiBold, VerticalAlignment = VerticalAlignment.Center });
        Grid.SetColumn(remove, 1); head.Children.Add(remove);

        var r1 = new Grid { ColumnDefinitions = new ColumnDefinitions("*,8,*,8,*,8,*") };
        (string Label, string Tip)[] l1 =
        [
            ("Span (mm)", "Tip-to-tip wingspan (mm)."),
            ("Area (dm²)", "Planform wing area in square decimetres (1 dm² = 100 cm² = 0.01 m²; span × mean chord)."),
            ("Angle (°)", "Wing chord incidence relative to the hover rotor plane (deg): ~0–5° for planes/QuadPlanes, 45–90° for tailsitters."),
            ("Mass (g)", "Mass of this wing panel (g)."),
        ];
        for (var j = 0; j < 4; j++) { var c = LabeledInput(l1[j].Label, wingBoxes[j], l1[j].Tip); Grid.SetColumn(c, j * 2); r1.Children.Add(c); }

        var r2 = new Grid { ColumnDefinitions = new ColumnDefinitions("*,8,*,8,*") };
        (string Label, string Tip)[] l2 =
        [
            ("Fwd (mm)", "Quarter-chord mid-span forward offset from empty CG (+X forward, mm)."),
            ("Right (mm)", "Quarter-chord mid-span lateral offset from empty CG (+Y right, mm)."),
            ("Down (mm)", "Quarter-chord mid-span vertical offset from empty CG (+Z down, mm)."),
        ];
        for (var j = 0; j < 3; j++) { var c = LabeledInput(l2[j].Label, wingBoxes[4 + j], l2[j].Tip); Grid.SetColumn(c, j * 2); r2.Children.Add(c); }

        var box = new Border
        {
            Classes = { "subpanel" }, CornerRadius = UiTheme.Radius, BorderThickness = new Thickness(1),
            Padding = UiTheme.PadSubPanel, Background = UiTheme.SubPanelBg(darkMode), BorderBrush = UiTheme.Hairline(darkMode),
            Child = new StackPanel { Spacing = UiTheme.SpaceSm, Children = { head, r1, r2 } },
        };
        remove.Click += (_, _) => { wingTable.Children.Remove(box); wingRows.Remove(wingBoxes); Changed(); };
        foreach (var b in wingBoxes) b.TextChanging += (_, _) => Changed();
        wingRows.Add(wingBoxes);
        wingTable.Children.Add(box);
    }

    void MotorsChanged()
    {
        if (loading) return;
        spec.Remove("frame");
        for (var i = 0; i < rows.Count; i++) rows[i].Number.Text = $"{i + 1}";
        Changed();
    }
}
