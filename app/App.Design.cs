// The Design tab: requirements in, the vehicle that meets them in numbers out (ardumorph/design.py). Each requirement can stay blank.
using System;
using System.Collections.Generic;
using System.Linq;
using System.Text.Json.Nodes;
using System.Threading.Tasks;
using Avalonia;
using Avalonia.Automation;
using Avalonia.Controls;
using Avalonia.Layout;

namespace ArduMorph;

public partial class MainView
{
    static readonly (string Key, string Label, string Unit, double Scale, NumericKind Kind, string Tip)[] Requirements =
    [
        ("hover_min", "Hover time, at least", "min", 1, NumericKind.UnsignedFloat, "Hover time with the full payload (min). The search adds 20 %, because real vehicles hover shorter than the model."),
        ("payload_kg", "Payload", "kg", 1, NumericKind.UnsignedFloat, "The heaviest payload (kg)."),
        ("speed_ms", "Top speed, at least", "m/s", 1, NumericKind.UnsignedFloat, "Steady level speed with the full payload, in calm air (m/s)."),
        ("twr", "Thrust to weight, at least", "", 1, NumericKind.UnsignedFloat, "Full thrust divided by the weight with the full payload. 2 is good for most vehicles, 4 or more for sport."),
        ("takeoff_kg", "Takeoff weight, at most", "kg", 1, NumericKind.UnsignedFloat, "Weight with battery and payload (kg), for example the limit of a drone category."),
        ("size_m", "Frame size, at most", "mm", 1000, NumericKind.UnsignedFloat, "Motor to motor, across the center (mm)."),
        ("prop_in", "Propeller, at most", "in", 1, NumericKind.UnsignedFloat, "The largest propeller diameter (in)."),
        ("cells", "Battery cells in series", "S", 1, NumericKind.UnsignedInt, "The exact cell count, for example when you have the batteries: 1, 2, 3, 4, 6, 8, 12 or 14."),
        ("avionics_w", "Avionics power", "W", 1, NumericKind.UnsignedFloat, "Power of the flight controller, radios, computer and payload (W)."),
        ("altitude_m", "Site altitude", "m", 1, NumericKind.SignedFloat, "Altitude above sea level of the place where you fly (m). Thin air needs larger propellers."),
    ];
    static readonly (string Label, string Key)[] Goals = [("Lightest vehicle", "light"), ("Longest flight", "time"), ("Smallest frame", "small")];
    static readonly (string Label, string? Key)[] PackKinds = [("Any battery", null), ("LiPo", "lipo"), ("Li-ion", "liion")];
    static readonly int?[] RotorCounts = [null, 4, 6, 8];

    readonly TabItem designTab = Tab("Design");
    readonly StackPanel designPanel = new() { Margin = new Thickness(UiTheme.SpaceLg, UiTheme.SpaceLg, 24, UiTheme.SpaceLg), MaxWidth = Column, HorizontalAlignment = HorizontalAlignment.Left };
    readonly StackPanel designOut = new();
    readonly TextBox[] requirementBoxes = [.. Requirements.Select(r => UiTheme.NumericBox(r.Kind, placeholder: "any", width: 72))];
    readonly ComboBox goalBox = DesignBox("Goal", Goals.Select(g => g.Label)), rotorBox = DesignBox("Motors", RotorCounts.Select(n => n is int x ? $"{x} motors" : "4, 6 or 8 motors")),
        packBox = DesignBox("Battery type", PackKinds.Select(k => k.Label));
    readonly CheckBox ownBattery = new() { Content = "Separate avionics battery", FontSize = 12 };
    JsonNode? designResult;
    string designProblem = "";
    int designRound;  // goes up with each change of the requirements

    static ComboBox DesignBox(string name, IEnumerable<string> items)
    {
        var box = new ComboBox { ItemsSource = items.ToList(), SelectedIndex = 0, Width = 160, FontSize = 12, MinHeight = 28, CornerRadius = UiTheme.Radius, Padding = new Thickness(UiTheme.SpaceSm, UiTheme.SpaceXs) };
        AutomationProperties.SetName(box, name);
        return box;
    }

    void BuildDesign()
    {
        var form = new WrapPanel { Orientation = Orientation.Horizontal, ItemSpacing = 32, LineSpacing = UiTheme.SpaceSm, Margin = new Thickness(0, UiTheme.SpaceSm, 0, UiTheme.SpaceMd) };
        foreach (var (r, box) in Requirements.Zip(requirementBoxes))
        {
            AutomationProperties.SetName(box, $"{r.Label} ({r.Unit})".Replace(" ()", ""));
            var label = new TextBlock { Text = r.Label, FontSize = 12, VerticalAlignment = VerticalAlignment.Center };
            var unit = new TextBlock { Classes = { "muted" }, Text = r.Unit, FontSize = 12, VerticalAlignment = VerticalAlignment.Center, Margin = new Thickness(UiTheme.SpaceSm, 0, 0, 0) };
            ToolTip.SetTip(label, r.Tip); ToolTip.SetTip(box, r.Tip);
            Grid.SetColumn(box, 1); Grid.SetColumn(unit, 2);
            form.Children.Add(new Grid { Width = 260, ColumnDefinitions = new ColumnDefinitions("*,Auto,36"), Children = { label, box, unit } });
            box.TextChanging += (_, _) => ClearDesign();
        }
        ToolTip.SetTip(ownBattery, "A small second battery gives the avionics power. The flight battery then flies longer, but the second battery adds weight.");
        foreach (var box in new[] { goalBox, rotorBox, packBox }) box.SelectionChanged += (_, _) => ClearDesign();
        ownBattery.IsCheckedChanged += (_, _) => ClearDesign();
        var title = new TextBlock { Text = "Design from requirements", FontSize = 16, FontWeight = Avalonia.Media.FontWeight.Medium };
        designPanel.Children.AddRange([
            title,
            UiTheme.Hint("Fill only what you need. The search gives the best motor, propeller, battery and frame in numbers, and you choose the products."),
            form,
            new WrapPanel { ItemSpacing = UiTheme.SpaceSm, LineSpacing = UiTheme.SpaceSm, Children = { goalBox, rotorBox, packBox, ownBattery } },
            new Border { Margin = new Thickness(0, UiTheme.SpaceMd, 0, 0), HorizontalAlignment = HorizontalAlignment.Left, Child = UiTheme.ToolButton("Find the best design", () => Safe(FindDesign)) },
            designOut,
        ]);
        designTab.Content = new ScrollViewer { Content = designPanel };
    }

    void ClearDesign()
    {
        designRound++;
        if (designResult == null && designProblem == "") return;
        (designResult, designProblem) = (null, "");
        RenderDesign();
    }

    async Task FindDesign()
    {
        var d = new JsonObject { ["goal"] = Goals[Math.Max(0, goalBox.SelectedIndex)].Key };
        foreach (var (r, box) in Requirements.Zip(requirementBoxes))
        {
            if (string.IsNullOrWhiteSpace(box.Text)) continue;
            if (Number(box.Text, r.Scale) is not { } x) { ShowDesign(null, $"{r.Label}: enter a number, or leave it blank."); return; }
            d[r.Key] = x;
        }
        if (RotorCounts[Math.Max(0, rotorBox.SelectedIndex)] is int n) d["rotors"] = n;
        if (PackKinds[Math.Max(0, packBox.SelectedIndex)].Key is { } kind) d["chemistry"] = kind;
        if (ownBattery.IsChecked == true) d["avionics_separate"] = true;
        ClearDesign();
        var mine = designRound;
        var (found, problem) = await Long("design", [d], steps: false);
        if (mine != designRound) (found, problem) = (null, "The requirements changed during the search. Start the search again.");
        ShowDesign(found, problem);
    }

    void ShowDesign(JsonNode? r, string? problem)
    {
        (designResult, designProblem) = (r, r == null ? problem ?? "" : "");
        outputDrawer.IsVisible = false;  // the tab shows the result or the error
        tabs.SelectedItem = designTab;
        RenderDesign();
    }

    void RenderDesign()
    {
        designOut.Children.Clear();
        if (designProblem != "") designOut.Children.Add(Spaced(Text(designProblem, UiTheme.ErrFg(darkMode))));
        if (designResult is not { } r) return;
        var options = r["options"]!.AsArray();
        if (options.Count == 0)
        {
            var blocked = r["blocked"]!.AsArray();
            designOut.Children.Add(Spaced(Text(blocked.Count > 0
                ? "No design meets all the requirements. One of these changes is enough:"
                : "No design meets all the requirements, and a change of one limit is not enough. Change two or more of them.", UiTheme.WarnFg(darkMode))));
            foreach (var b in blocked)
            {
                var key = (string)b!["key"]!;
                var q = Requirements.FirstOrDefault(q => q.Key == key);
                var side = key switch { "hover_min" or "speed_ms" or "twr" or "payload_kg" => "at most ", "cells" or "rotors" or "chemistry" => "", _ => "at least " };
                string Value(JsonNode? x) => key == "chemistry" ? PackKinds.First(p => p.Key == (string)x!).Label : $"{F((double)x! * (q.Key == null ? 1 : q.Scale), "0.###")} {q.Unit}".TrimEnd();
                var name = key switch { "rotors" => "Motors", "chemistry" => "Battery type", _ => q.Label.Split(',')[0] };
                designOut.Children.Add(Spaced(Text($"{name}: {side}{Value(b["best"])}, instead of {Value(b["asked"])}")));
            }
            return;
        }
        Section("The best designs", "Any product near these numbers is good. The weights are estimates for parts of this size.", designOut);
        (string Name, Func<JsonNode, string> Cell)[] lines =
        [
            ("Motors", o => $"{(int)o["rotors"]!}"),
            ("Stator size", o => $"{V(o, "motor.stator_diameter_mm", "0")} × {V(o, "motor.stator_height_mm", "0")} mm"),
            ("Motor KV", o => $"{V(o, "motor.kv", "0")} rpm/V"),
            ("One motor", o => $"{V(o, "motor.mass_kg", "0", 1000)} g"),
            ("Propeller", o => $"{V(o, "prop.diameter_in", "0.#")} × {V(o, "prop.pitch_in", "0.#")} in"),
            ("Blades", o => V(o, "prop.blades", "0")),
            ("ESC, at least", o => $"{V(o, "esc.current_a", "0")} A"),
            ("Battery", o => $"{V(o, "battery.cells", "0")}S {V(o, "battery.capacity_mah", "0")} mAh"),
            ("Battery type", o => $"{((string)Get(o["spec"]!.AsObject(), "battery.chemistry")! == "liion" ? "Li-ion" : "LiPo")}, {V(o, "battery.c_rating", "0")}C"),
            ("Battery weight", o => $"{V(o, "battery.mass_kg", "0", 1000)} g"),
            ("Avionics battery", o => Get(o["spec"]!.AsObject(), "battery.avionics_wh") == null ? "" : $"{V(o, "battery.avionics_wh", "0.#")} Wh"),
            ("Frame size", o => $"{V(o, "frame.size_m", "0", 1000)} mm"),
            ("Takeoff weight", o => $"{F((double)o["takeoff_kg"]!, "0.00")} kg"),
            ("Hover, 20 % reserve", o => $"{F((double)o["hover_min"]!, "0")} min"),
            ("Top speed", o => $"{F((double)o["speed_ms"]!, "0")} m/s"),
            ("Thrust to weight", o => F((double)o["twr"]!, "0.0")),
        ];
        var table = new Grid { ColumnDefinitions = new ColumnDefinitions("110" + string.Concat(options.Select(_ => ",*"))), MaxWidth = 110 + 160 * options.Count, HorizontalAlignment = HorizontalAlignment.Left };
        void Put(Control c, int row, int column)
        {
            while (table.RowDefinitions.Count <= row) table.RowDefinitions.Add(new RowDefinition(GridLength.Auto));
            c.Margin = new Thickness(column == 0 ? 0 : UiTheme.SpaceMd, UiTheme.SpaceXs, 0, UiTheme.SpaceXs);
            c.HorizontalAlignment = column == 0 ? HorizontalAlignment.Left : HorizontalAlignment.Right;
            Grid.SetRow(c, row); Grid.SetColumn(c, column);
            table.Children.Add(c);
        }
        for (var i = 0; i < options.Count; i++) Put(Text($"Option {i + 1}", UiTheme.Muted(darkMode)), 0, i + 1);
        var at = 1;
        foreach (var (name, cell) in lines)
        {
            var cells = options.Select(o => cell(o!)).ToArray();
            if (cells.All(c => c == "")) continue;
            Put(Text(name, UiTheme.Muted(darkMode)), at, 0);
            for (var i = 0; i < cells.Length; i++) Put(Figure(cells[i]), at, i + 1);
            at++;
        }
        for (var i = 0; i < options.Count; i++)
        {
            var option = options[i]!;
            var use = UiTheme.ToolButton("Use", () => { UseDesign(option); return Task.CompletedTask; });
            AutomationProperties.SetName(use, $"Use option {i + 1}");
            Put(use, at, i + 1);
        }
        designOut.Children.Add(table);
        var lean = options.Max(o => (double)o!["lean_deg"]!);
        if (requirementBoxes[2].Text is { Length: > 0 } && lean > 30)
            designOut.Children.Add(Spaced(Text($"Your top speed needs a lean of up to {F(Math.Ceiling(lean), "0")}°. ArduCopter stops at 30°: raise ATC_ANGLE_MAX for it.", UiTheme.WarnFg(darkMode))));
        Section("What the search assumed", "", designOut);
        foreach (var line in r["assumed"]!.AsArray()) designOut.Children.Add(Text((string)line!, UiTheme.Muted(darkMode)));

        static string V(JsonNode o, string path, string format, double scale = 1) => F((double)Get(o["spec"]!.AsObject(), path)! * scale, format);
        static TextBlock Spaced(TextBlock t) { t.Margin = new Thickness(0, UiTheme.SpaceMd, 0, 0); return t; }
    }

    void UseDesign(JsonNode option)
    {
        if (!Load(option["spec"]!.DeepClone().AsObject())) return;
        ForgetStep();
        loading = true; preset.SelectedIndex = -1; loading = false;
        tabs.SelectedItem = airframeTab;
        outputDrawer.IsVisible = true;
        result.Text = "The design is in the fields. When you have chosen the products, put in their values. Weigh the finished vehicle before the final tune.";
    }
}
