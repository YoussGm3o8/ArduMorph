// Form <-> JSON specification conversion, validation, and dynamic motor/wing tables.
using System;
using System.Globalization;
using System.Linq;
using System.Text.Json.Nodes;
using Avalonia;
using Avalonia.Controls;
using Avalonia.Layout;

namespace ArduMorph;

public partial class MainView
{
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
            var (group, label, path, scale, size) = Fields[i];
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
                if (x.Any(v => v == null)) return (null, $"Wing {i + 1}: enter the span, area, angle, weight and the forward, right and down positions.");
                var t = new JsonObject();
                for (var j = 0; j < 4; j++) t[WingColumns[j].Key] = x[j];
                t["position_m"] = new JsonArray([.. x.Skip(4).Select(v => JsonValue.Create(v!.Value))]);
                wings.Add((JsonNode)t);
            }
            d["wings"] = wings;
        }
        else
        {
            d.Remove("wings");
            d.Remove("aero");
        }
        Set(d, "esc.telemetry", telemetry.IsChecked == true ? JsonValue.Create(true) : null);
        if (d["esc"] is JsonObject { Count: 0 }) d.Remove("esc");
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
                if (p.Any(v => v == null)) return (null, $"Motor {i + 1}: enter the forward, right and down positions in mm.");
                var m = rows[i].Extra.DeepClone().AsObject();
                m["position_m"] = new JsonArray([.. p.Select(v => JsonValue.Create(v!.Value))]);
                m["spin"] = rows[i].Spin.SelectedIndex == 1 ? "cw" : "ccw";
                motors.Add((JsonNode)m);
            }
            d["motors"] = motors;
        }
        else
        {
            d.Remove("motors");
            Set(d, "frame.class", kind);
            Set(d, "frame.type", type);
        }
        if (d["frame"] is JsonObject { Count: 0 }) d.Remove("frame");
        return (d, null);
    }

    void Load(JsonObject d)
    {
        var index = d["motors"] != null ? Frames.Length - 1 : Array.FindIndex(Frames, f => f.Class == (int?)(double?)Get(d, "frame.class") && f.Type == (int?)(double?)Get(d, "frame.type"));
        if (index < 0)
        {
            facts.Text = "The app does not have this frame class and type. Use a custom layout ([[motors]]) or the command line.";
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
        table.Children.Clear();
        rows.Clear();
        wingTable.Children.Clear();
        wingRows.Clear();
        foreach (var w in (d["wings"] as JsonArray ?? []).OfType<JsonObject>()) AddWing(w);
        foreach (var m in (d["motors"] as JsonArray ?? []).OfType<JsonObject>())
        {
            var extra = m.DeepClone().AsObject();
            extra.Remove("position_m");
            extra.Remove("spin");
            AddRow([.. (m["position_m"] as JsonArray ?? []).Select(x => (double)x! * 1000)], (string?)m["spin"] == "cw", extra);
        }
        frame.SelectedIndex = index;
        for (var i = 0; i < Fields.Length; i++)
        {
            var (_, _, path, scale, size) = Fields[i];
            var value = path == "payload" ? (double?)Get(d, "mass.max_kg") - (double?)Get(d, "mass.min_kg") : Get(d, path);
            for (var j = 0; j < size; j++)
                boxes[i][j].Text = (size == 1 ? value : value?[j]) is { } x && !double.IsNaN((double)x) ? Show((double)x * scale) : "";
        }
        telemetry.IsChecked = (bool?)Get(d, "esc.telemetry") == true;
        hasWing.IsChecked = d["wings"] != null;
        tune.Content = Get(d, "motor.tau_s") == null ? "Make the first-flight tune" : "Make the final tune";
        result.Text = "";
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
        if (Get(spec, "motor.tau_s") != null)
        {
            foreach (var p in Measured) Set(spec, p, null);
            loading = true;
            foreach (var b in Fields.Select((f, i) => (f.Path, i)).Where(f => Measured.Contains(f.Path)).SelectMany(f => boxes[f.i]).Where(b => b != source))
                b.Text = "";
            loading = false;
            result.Text = "The drone changed, so the values from the flight log are removed.";
            tune.Content = "Make the first-flight tune";
        }
        files.Children.Clear();
        if (Custom) DrawTable();
        timer.Stop();
        timer.Start();
    }

    void AddRow(double[] mm, bool cw, JsonObject? extra = null)
    {
        var position = mm.Concat([0, 0, 0]).Take(3).Select(v => new TextBox { Width = 70, Text = Show(Math.Round(v, 1)) }).ToArray();
        var spin = new ComboBox { ItemsSource = new[] { "CCW", "CW" }, SelectedIndex = cw ? 1 : 0, Width = 70 };
        var number = new TextBlock { Width = 22, VerticalAlignment = VerticalAlignment.Center, Text = $"{rows.Count + 1}" };
        var panel = new StackPanel { Orientation = Orientation.Horizontal, Spacing = 4 };
        var row = new MotorRow(new Border { Child = panel, Padding = new Thickness(0, 1) }, number, position, spin, extra ?? new JsonObject());
        var remove = new Button { Content = "Remove" };
        remove.Click += (_, _) => { table.Children.Remove(row.Row); rows.Remove(row); selected = -1; MotorsChanged(); };
        panel.Children.AddRange([number, .. position, spin, remove]);
        foreach (var control in panel.Children) control.GotFocus += (_, _) => Select(rows.IndexOf(row));
        foreach (var box in position) box.TextChanging += (_, _) => MotorsChanged();
        spin.SelectionChanged += (_, _) => MotorsChanged();
        rows.Add(row);
        table.Children.Add(row.Row);
    }

    static StackPanel WingHeader()
    {
        var header = new StackPanel { Orientation = Orientation.Horizontal, Spacing = 4 };
        header.Children.AddRange(new[] { "Span mm", "Area dm²", "Angle °", "Weight g", "Fwd mm", "Right mm", "Down mm" }.Select(t => new TextBlock { Text = t, Width = 50, FontSize = 11 }));
        return header;
    }

    void AddWing(JsonObject? w = null)
    {
        double?[] x = w == null ? new double?[7] : [.. WingColumns.Take(4).Select(c => (double?)w[c.Key]), .. (w["position_m"] as JsonArray ?? [null, null, null]).Select(v => (double?)v)];
        var wingBoxes = WingColumns.Select((c, j) => new TextBox { Width = 50, Text = x.ElementAtOrDefault(j) is double v ? Show(v * c.Scale) : "" }).ToArray();
        var remove = new Button { Content = "Remove" };
        var row = new StackPanel { Orientation = Orientation.Horizontal, Spacing = 4, Margin = new Thickness(0, 1) };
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
