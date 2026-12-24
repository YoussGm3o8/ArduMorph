// The Compare tab: the figures of up to three kept airframes next to those of the airframe in the fields.
using System;
using System.Collections.Generic;
using System.Linq;
using System.Text.Json.Nodes;
using System.Threading.Tasks;
using Avalonia;
using Avalonia.Automation;
using Avalonia.Controls;
using Avalonia.Layout;
using Avalonia.Media;

namespace ArduMorph;

public partial class MainView
{
    // Parts: frame, motor, propeller and battery in words. PartsKg: their weight together.
    record Build(JsonObject Spec, string[] Parts, (string Label, string Value, string Note)[] Figures, double? PartsKg, double? Weight);

    const int MostKept = 3;
    readonly TabItem compareTab = Tab("Compare");
    readonly StackPanel comparePanel = new() { Margin = new Thickness(UiTheme.SpaceLg, UiTheme.SpaceLg, 24, UiTheme.SpaceLg), HorizontalAlignment = HorizontalAlignment.Left };
    readonly List<Build> kept = [];
    bool keeping;
    Build? current;  // the airframe in the fields, null while it has an error
    int checkedEdits;  // the value of `edits` that `current` is for

    // d: the specification of the fields. c: the answer of the check.
    static Build ToBuild(JsonObject d, JsonNode c, string frame, (string, string, string)[] figures)
    {
        double? V(string path) => AsDouble(Get(d, path)) ?? AsDouble(c["estimated"]?[path]);
        string N(string path, string format) => V(path) is { } v ? F(v, format) : "?";
        string[] parts = d["motor"] == null && d["prop"] == null ? [frame, "", "", ""] :
            [frame, $"{N("motor.stator_diameter_mm", "0.#")} mm, {N("motor.kv", "0")} KV", $"{N("prop.diameter_in", "0.#")} × {N("prop.pitch_in", "0.#")} in, {N("prop.blades", "0")} blades",
             $"{N("battery.cells", "0")}S {F(AsDouble(c["capacity_mah"]) ?? 0, "0")} mAh, {(V("battery.mass_kg") is { } g ? F(1000 * g, "0") : "?")} g"];
        return new((JsonObject)d.DeepClone(), parts, figures, AsDouble(c["parts_kg"]), V("mass.min_kg"));
    }

    async Task Keep()
    {
        if (keeping) return;  // a second click while the first one waits
        keeping = true;
        try { await KeepChecked(); }
        finally { keeping = false; }
    }

    async Task KeepChecked()
    {
        for (var i = 0; i < 100 && checkedEdits != edits; i++) await Task.Delay(50);  // a click right after an edit: wait for its check
        if (checkedEdits != edits) return;
        if (current != null && kept.Count < MostKept) kept.Add(current);
        RenderCompare();
    }

    void RenderCompare()
    {
        comparePanel.Children.Clear();
        var muted = UiTheme.Muted(darkMode);
        var title = Text("Compare airframes", size: 16);
        title.FontWeight = FontWeight.Medium;
        comparePanel.Children.Add(title);
        comparePanel.Children.Add(Spaced(Text(kept.Count == 0
            ? "Keep the airframe that is in the fields. Then change a motor, a propeller, a battery or a weight, and see both side by side."
            : "Change the fields on the left: the last column follows.", muted), UiTheme.SpaceXs));
        var keep = UiTheme.ToolButton("Keep this airframe", Keep, primary: kept.Count == 0);
        keep.IsEnabled = current != null && kept.Count < MostKept;
        keep.HorizontalAlignment = HorizontalAlignment.Left;
        keep.Margin = new Thickness(0, UiTheme.SpaceMd, 0, UiTheme.SpaceMd);
        if (kept.Count == 0) UiTheme.Primary(keep, darkMode);
        comparePanel.Children.Add(keep);
        if (kept.Count == 0) return;

        var columns = kept.Append(current).ToArray();
        var table = new Grid { ColumnDefinitions = new ColumnDefinitions("150" + string.Concat(columns.Select(_ => ",150"))), HorizontalAlignment = HorizontalAlignment.Left };
        void Row(Control head, IEnumerable<Control> cells)
        {
            table.RowDefinitions.Add(new RowDefinition(GridLength.Auto));
            var at = 0;
            foreach (var cell in cells.Prepend(head))
            {
                cell.Margin = new Thickness(at == 0 ? 0 : UiTheme.SpaceSm, UiTheme.SpaceXs, 0, UiTheme.SpaceXs);
                cell.HorizontalAlignment = at == 0 ? HorizontalAlignment.Left : HorizontalAlignment.Right;
                Grid.SetRow(cell, table.RowDefinitions.Count - 1);
                Grid.SetColumn(cell, at++);
                table.Children.Add(cell);
            }
        }
        TextBlock Cell(string s, bool strong = false)
        {
            var t = Figure(s);
            t.TextWrapping = TextWrapping.Wrap;
            if (strong) t.FontWeight = FontWeight.SemiBold;
            return t;
        }
        Control Noted(TextBlock main, string? note)
        {
            if (string.IsNullOrEmpty(note)) return main;
            var small = Text(note, muted, 11);
            small.TextAlignment = main.TextAlignment;
            return new StackPanel { Children = { main, small } };
        }
        static string Letter(int i) => $"Airframe {(char)('A' + i)}";
        Row(Text(""), columns.Select((b, i) => Cell(i < kept.Count ? Letter(i) : "In the fields", strong: true)));
        foreach (var (name, i) in new[] { ("Frame", 0), ("Motor", 1), ("Propeller", 2), ("Battery", 3) })
            if (columns.Any(b => b?.Parts[i] is { Length: > 0 })) Row(Text(name, muted), columns.Select(b => Cell(b?.Parts[i] ?? "–")));
        foreach (var label in columns.SelectMany(b => b?.Figures ?? []).Select(f => f.Label).Distinct())
        {
            // the condition of a figure: under its name if it is the same for all, else under each value
            var cells = columns.Select(b => b?.Figures.FirstOrDefault(f => f.Label == label) ?? default).ToArray();
            var notes = cells.Select(f => f.Note).Where(n => !string.IsNullOrEmpty(n)).Distinct().ToArray();
            Row(Noted(Text(label, muted), notes.Length == 1 ? notes[0] : null), cells.Select(f => Noted(Cell(f.Value ?? "–"), notes.Length > 1 ? f.Note : null)));
        }
        Row(Text(""), columns.Select((b, i) =>
        {
            if (i == kept.Count) return (Control)Text("");
            var use = UiTheme.ToolButton("Use", () => { if (Load((JsonObject)b!.Spec.DeepClone())) { ForgetStep(); tabs.SelectedItem = compareTab; } return Task.CompletedTask; });
            var remove = UiTheme.ToolButton("Remove", () => { kept.Remove(b!); RenderCompare(); return Task.CompletedTask; });
            AutomationProperties.SetName(use, $"Use {Letter(i)}");
            AutomationProperties.SetName(remove, $"Remove {Letter(i)}");
            return new StackPanel { Orientation = Orientation.Horizontal, Spacing = UiTheme.SpaceSm, Children = { use, remove } };
        }));
        comparePanel.Children.Add(table);
        // The takeoff weight is the user's: a heavier battery does not change it. More than half of the change must be there.
        if (current is { PartsKg: { } now, Weight: { } weight })
            foreach (var (b, i) in kept.Select((b, i) => (b, i)))
                if (b is { PartsKg: { } then, Weight: { } before } && Math.Abs(now - then) > 0.01 * before
                    && Math.Sign(now - then) * (weight - before) < 0.5 * Math.Abs(now - then))
                    comparePanel.Children.Add(Spaced(Text($"The motors, propellers and battery in the fields are {F(1000 * Math.Abs(now - then), "0")} g {(now > then ? "heavier" : "lighter")} than those of {Letter(i)}, "
                        + (Math.Abs(weight - before) < 5e-4 ? "but the takeoff weight is the same. " : $"but the takeoff weight is {F(1000 * Math.Abs(weight - before), "0")} g {(weight > before ? "higher" : "lower")}. ")
                        + "Correct the takeoff weight, or the comparison is not fair.", UiTheme.WarnFg(darkMode)), UiTheme.SpaceMd));

        static TextBlock Spaced(TextBlock t, double top) { t.Margin = new Thickness(0, top, 0, 0); return t; }
    }
}
