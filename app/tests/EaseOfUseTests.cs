// The ease-of-use harness. It uses the app as a person does: real mouse and keyboard input on a rendered window. The other tests call
// the handlers, so they pass also when a control is hidden, covered or not reachable.
// Journeys: a task from start to end, with a budget of clicks and keys. Audit: names, size, contrast, clipping and the Tab key on each screen.
// ARDUMORPH_SHOTS=<folder> writes an image of each screen and ease-of-use.txt with the numbers.
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.IO;
using System.Linq;
using System.Text.Json.Nodes;
using System.Threading.Tasks;
using Avalonia;
using Avalonia.Automation;
using Avalonia.Controls;
using Avalonia.Controls.Presenters;
using Avalonia.Controls.Primitives;
using Avalonia.Headless;
using Avalonia.Headless.XUnit;
using Avalonia.Input;
using Avalonia.Media;
using Avalonia.Media.Imaging;
using Avalonia.Threading;
using Avalonia.VisualTree;
using Xunit;

namespace ArduMorph.Tests;

/// <summary>A person at the window. Each action is counted. An action on a control that a person cannot see or hit fails the test.</summary>
sealed class Pilot(Window window)
{
    public int Clicks, Keys, Scrolls;
    public override string ToString() => $"{Clicks} clicks, {Keys} keys, {Scrolls} scrolls";

    // The window and its open popups: a drop-down or a menu can be a top level of its own.
    public IEnumerable<Visual> Screen()
    {
        var roots = new List<Visual> { window };
        for (var i = 0; i < roots.Count; i++)
        {
            foreach (var v in roots[i].GetVisualDescendants().ToArray())
            {
                yield return v;
                var inside = v switch
                {
                    Popup { IsOpen: true } p => p.Child,
                    SplitButton { Flyout: MenuFlyout { IsOpen: true } m } => m.Items.OfType<Control>().First(),
                    _ => null,
                };
                if (inside != null && TopLevel.GetTopLevel(inside) is { } top && !roots.Contains(top)) roots.Add(top);
            }
        }
    }

    static string Text(Visual v) => string.Join(" ", v.GetVisualDescendants().Prepend(v).OfType<TextBlock>().Select(t => string.IsNullOrEmpty(t.Text) ? t.Inlines?.Text : t.Text)).Trim();
    public static string Name(Control c) => AutomationProperties.GetName(c) is { Length: > 0 } n ? n : Text(c);

    public IEnumerable<T> All<T>() where T : Control => Screen().OfType<T>().Where(c => c.IsEffectivelyVisible);
    public T Find<T>(string name) where T : Control =>
        All<T>().FirstOrDefault(c => Name(c) == name) ?? All<T>().FirstOrDefault(c => Name(c).StartsWith(name, StringComparison.Ordinal))
        ?? throw new InvalidOperationException($"No {typeof(T).Name} \"{name}\" on the screen. There are: {string.Join(" | ", All<T>().Select(Name).Take(40))}");
    public bool Sees(string text) => All<TextBlock>().Any(t => (t.Text ?? t.Inlines?.Text ?? "").Contains(text, StringComparison.Ordinal));

    // The point to click, or null when something else is on top of the control or it is scrolled out.
    static Point? Hit(Control c)
    {
        var root = (Visual)TopLevel.GetTopLevel(c)!;
        if (c.TranslatePoint(new Point(c.Bounds.Width / 2, c.Bounds.Height / 2), root) is not Point p) return null;
        return ((IInputElement?)((TopLevel)root).InputHitTest(p) as Visual) is { } top && (top == c || c.IsVisualAncestorOf(top)) ? p : null;
    }

    public async Task Click(Control c)
    {
        Assert.True(c.IsEffectivelyEnabled, $"\"{Name(c)}\" is disabled");
        AvaloniaHeadlessPlatform.ForceRenderTimerTick();  // a hit test uses the last drawn frame
        if (Hit(c) == null)
        {
            Scrolls++;
            for (var i = 0; i < 3 && Hit(c) == null; i++) { c.BringIntoView(); await Settle(); AvaloniaHeadlessPlatform.ForceRenderTimerTick(); }  // a section that just opened moves its controls again
        }
        var p = Hit(c) ?? throw new InvalidOperationException($"\"{Name(c)}\" cannot be clicked: it is covered or outside the window");
        var top = TopLevel.GetTopLevel(c)!;
        top.MouseMove(p); top.MouseDown(p, MouseButton.Left); top.MouseUp(p, MouseButton.Left);
        Clicks++;
        await Settle();
    }

    public async Task Type(string text)
    {
        foreach (var ch in text) { window.KeyTextInput(ch.ToString()); Keys++; await Settle(); }
    }

    public async Task Press(PhysicalKey key, RawInputModifiers with = default) { window.KeyPressQwerty(key, with); window.KeyReleaseQwerty(key, with); Keys++; await Settle(); }

    public async Task Fill(string field, string text)
    {
        await Click(Find<TextBox>(field));
        await Press(PhysicalKey.A, RawInputModifiers.Control);
        await Type(text);
        Assert.Equal(text, Find<TextBox>(field).Text);
    }

    public static async Task Settle() { Dispatcher.UIThread.RunJobs(); await Task.Yield(); Dispatcher.UIThread.RunJobs(); }

    public async Task<double> Until(Func<bool> done, double seconds, string what)
    {
        var clock = Stopwatch.StartNew();
        while (!done())
        {
            Assert.True(clock.Elapsed.TotalSeconds < seconds, $"No {what} after {seconds} s");
            await Task.Delay(10);
            await Settle();
        }
        return clock.Elapsed.TotalSeconds;
    }
}

public class EaseOfUseTests
{
    static readonly string? Shots = Environment.GetEnvironmentVariable("ARDUMORPH_SHOTS");

    static (Window, MainView, Pilot) Start(int width = 1220, int height = 820)
    {
        var view = new MainView();
        var window = new Window { Width = width, Height = height, Content = view };
        window.Show();
        Dispatcher.UIThread.RunJobs();
        return (window, view, new Pilot(window));
    }

    static void Shot(Window w, string name)
    {
        if (Shots == null) return;
        Directory.CreateDirectory(Shots);
        w.CaptureRenderedFrame()?.Save(Path.Combine(Shots, name + ".png"), new PngBitmapEncoderOptions());
    }

    static void Note(string line)
    {
        TestContext.Current.TestOutputHelper?.WriteLine(line);
        if (Shots != null) { Directory.CreateDirectory(Shots); File.AppendAllText(Path.Combine(Shots, "ease-of-use.txt"), line + "\n"); }
    }

    // The real Python worker; only the flight controller is not real.
    static Tuner RealWorker(List<string> sent) => (name, arguments, log, progress, stop) =>
    {
        if (name == "ports") return Task.FromResult("""{"result":["COM3"]}""");
        if (name != "upload") return DesktopTuner.Run(name, arguments, log, progress, stop);
        var dry = arguments.EndsWith("true]", StringComparison.Ordinal);
        sent.Add(dry ? "compare" : "upload");
        return Task.FromResult(dry
            ? """{"result":{"set":0,"script":"ardumorph.lua","backup":"b.param","warnings":[],"changes":[["ATC_RAT_RLL_P",0.135,0.11]]}}"""
            : """{"result":{"set":50,"script":"ardumorph.lua","backup":"b.param","warnings":[]}}""");
    };

    /// <summary>The main task of the app: from the parts list of a new quad to a tune on the flight controller.</summary>
    [AvaloniaFact(Timeout = 180_000)]
    public async Task FromAPartsListToAnUploadedTune()
    {
        var (before, sent) = (App.Tuner, new List<string>());
        App.Tuner = RealWorker(sent);
        var (window, view, me) = Start();
        try
        {
            await me.Until(() => me.Sees("Hover throttle") && !me.Sees("—"), 60, "live figures");
            await me.Fill("Size (motor-to-motor)", "230");
            await PickPart(me, "Motor from the catalog", "velox 2207", window);
            await PickPart(me, "Propeller from the catalog", "5.1");
            await PickPart(me, "Battery from the catalog", "1300");
            await me.Until(() => !me.Sees("19–39%"), 10, "figures of the new parts");
            Shot(window, "parts");
            Assert.Equal("1950", me.Find<TextBox>("Motor KV").Text);  // the parts are in the fields, and all three names stay
            Assert.Equal("5.1", me.Find<TextBox>("Propeller diameter").Text);
            Assert.Equal(3, me.All<PartBox>().Count(b => b.Index >= 0 && b.Text == b.Names[b.Index]));
            Assert.Equal(["Motor", "Propeller", "Battery"], me.All<PartBox>().Select(b => b.GetVisualDescendants().OfType<TextBlock>().First(t => t.IsEffectivelyVisible).Text));  // a filled box still tells what it is
            Assert.Empty(Audit(window, me));
            await me.Click(me.Find<Button>("First-flight tune"));
            var seconds = await me.Until(() => me.All<SplitButton>().Any(b => Pilot.Name(b).StartsWith("Export tune")), 120, "tune");
            Shot(window, "tuned");
            await me.Click(me.All<Button>().Single(b => b.Name == "PART_SecondaryButton"));
            await me.Until(() => me.All<MenuItem>().Any(), 5, "export menu");
            await me.Click(me.Find<MenuItem>("Upload to flight controller"));
            await me.Until(() => me.All<MenuItem>().Any(i => Pilot.Name(i) == "USB COM3"), 5, "port");
            await me.Click(me.Find<MenuItem>("USB COM3"));
            await me.Until(() => me.Sees("ATC_RAT_RLL_P: 0.135"), 5, "comparison");
            Assert.Equal(["compare"], sent);
            Shot(window, "compare");
            Assert.True(me.Sees("The upload changes 1 parameter of COM3"));
            Assert.Empty(Audit(window, me));
            await me.Click(me.Find<Button>("Upload to COM3"));
            await me.Until(() => me.Sees("Uploaded 50 parameters"), 5, "upload result");
            Assert.Equal(["compare", "upload"], sent);
            Note($"parts list to uploaded tune: {me}; the tune took {seconds:0.0} s");
            Assert.True(me.Clicks <= 10 && me.Keys <= 30, $"Budget: 10 clicks and 30 keys. Used: {me}");
        }
        finally { App.Tuner = before; view.StopTimers(); window.Close(); }
    }

    /// <summary>A frame with a different motor and propeller on one arm: the same catalogs, and no value of the old part stays.</summary>
    [AvaloniaFact(Timeout = 120_000)]
    public async Task AMotorOverrideTakesItsPartsFromTheCatalog()
    {
        var before = App.Tuner;
        App.Tuner = RealWorker([]);
        var (window, view, me) = Start();
        try
        {
            await me.Until(() => me.Sees("Hover throttle") && !me.Sees("—"), 60, "live figures");
            var figures = view.HudTextForTest;
            await me.Click(me.Find<Expander>("Per-motor overrides"));
            await me.Click(me.Find<Button>("+ Override motor"));
            await PickPart(me, "Override motor from the catalog", "bsc2807.5 1300");
            await PickPart(me, "Override propeller from the catalog", "5.1");
            JsonNode Row() { var (d, error) = view.Read(); Assert.Null(error); return d!["motors"]![0]!; }
            Assert.Equal("1300", me.Find<TextBox>("KV").Text);
            Assert.Equal("3", me.Find<TextBox>("Blades").Text);
            Assert.True(Row()["resistance_ohm"] != null && Row()["no_load_current_a"] != null && Row()["motor_mass_kg"] != null);
            await me.Until(() => view.HudTextForTest != figures && !me.Sees("—"), 20, "figures with the override");
            Shot(window, "override");
            Assert.Empty(Audit(window, me));

            await PickPart(me, "Motor from the catalog", "velox 2207");  // a new main motor keeps the parts of the override
            Assert.True(me.Find<PartBox>("Override motor from the catalog").Index >= 0);
            Assert.Equal(1300, (double)Row()["kv"]!);

            await me.Fill("KV", "1700");  // another motor by hand: the hidden values and the name of the catalog motor go
            Assert.True(Row()["resistance_ohm"] == null && Row()["no_load_current_a"] == null && Row()["motor_mass_kg"] == null);
            Assert.Equal(-1, me.Find<PartBox>("Override motor from the catalog").Index);
            Assert.True(me.Find<PartBox>("Override propeller from the catalog").Index >= 0);
        }
        finally { App.Tuner = before; view.StopTimers(); window.Close(); }
    }

    // Open the list, type a part of the name, take the first match.
    static async Task PickPart(Pilot me, string list, string words, Window? shot = null)
    {
        var box = me.Find<PartBox>(list);
        await me.Click(box);
        await me.Until(() => box.Names.Length > 0 && me.Sees(box.Names[0]), 30, list);
        await me.Type(words);
        if (shot != null) Shot(shot, "search");
        await me.Press(PhysicalKey.Enter);
        Assert.True(box.Index >= 0, $"{list}: \"{words}\" picked no part");
        Assert.True(words.Split(' ').All(w => box.Names[box.Index].Contains(w, StringComparison.OrdinalIgnoreCase)), $"{list}: \"{words}\" gave \"{box.Text}\"");
    }

    /// <summary>Only Enter and a click pick a part. A look at the list or a search without a pick changes nothing.</summary>
    [AvaloniaFact]
    public async Task TheCatalogBoxPicksOnlyOnEnterOrAClick()
    {
        var (picks, misses) = (new List<int>(), new List<string>());
        var box = new PartBox("Motor");
        box.Fill = () => { if (box.Names.Length == 0) box.Names = ["Maker A 2207 1800KV", "Maker B 2207 2400KV", "Maker B 2806 1300KV"]; return Task.CompletedTask; };
        box.Picked += picks.Add;
        box.NotFound += misses.Add;
        var window = new Window { Width = 400, Height = 300, Content = new StackPanel { Children = { box, new TextBox { Name = "other" } } } };
        window.Show();
        await Pilot.Settle();
        var me = new Pilot(window);
        await me.Click(box);
        Assert.Equal(3, me.All<ListBoxItem>().Count());
        await me.Type("b 2207");  // the words in any order, not the start of the name
        await me.Until(() => me.All<ListBoxItem>().Count() == 1, 5, "one match");
        await me.Click(me.All<ListBoxItem>().Single());
        Assert.Equal([1], picks);
        Assert.Equal("Maker B 2207 2400KV", box.Text);

        await me.Click(box);  // the picked name is not a search: all the parts show
        await me.Until(() => me.All<ListBoxItem>().Count() == 3, 5, "all the parts");
        await me.Press(PhysicalKey.ArrowDown);
        await me.Press(PhysicalKey.Escape);
        await me.Click(window.GetVisualDescendants().OfType<TextBox>().Single(t => t.Name == "other"));
        Assert.Equal("Maker B 2207 2400KV", box.Text);

        await me.Click(box);
        await me.Type("zzz");
        await me.Press(PhysicalKey.Enter);  // no match
        Assert.Equal(["zzz"], misses);
        await me.Click(window.GetVisualDescendants().OfType<TextBox>().Single(t => t.Name == "other"));
        Assert.Equal("Maker B 2207 2400KV", box.Text);
        Assert.Equal([1], picks);
        window.Close();
    }

    /// <summary>An edit shows its result fast: a person who tries parts must not wait.</summary>
    [AvaloniaFact(Timeout = 120_000)]
    public async Task AnEditShowsNewFiguresWithinASecond()
    {
        var before = App.Tuner;
        App.Tuner = RealWorker([]);
        var (window, view, me) = Start();
        try
        {
            await me.Until(() => me.Sees("Hover throttle") && !me.Sees("—"), 60, "live figures");
            var times = new List<double>();
            foreach (var pitch in new[] { "3.5", "5.5", "3.8" })
            {
                var old = view.HudTextForTest;
                await me.Fill("Propeller pitch", pitch);
                times.Add(await me.Until(() => view.HudTextForTest != old, 10, "new figures"));
            }
            Note($"edit to new figures: {string.Join(", ", times.Select(t => $"{t:0.00}"))} s");
            Assert.True(times.Order().ElementAt(1) < 1.0, $"median {times.Order().ElementAt(1):0.00} s from the last key to the new figures");
        }
        finally { App.Tuner = before; view.StopTimers(); window.Close(); }
    }

    /// <summary>Each screen, in the default and the smallest window, light and dark.</summary>
    [AvaloniaTheory(Timeout = 180_000)]
    [InlineData(1220, 820, false)]
    [InlineData(960, 600, false)]
    [InlineData(1220, 820, true)]
    public async Task EachScreenIsReadableAndReachable(int width, int height, bool dark)
    {
        var before = App.Tuner;
        App.Tuner = RealWorker([]);
        var (window, view, me) = Start(width, height);
        var problems = new SortedSet<string>();
        try
        {
            if (dark) await me.Click(me.Find<Button>("Dark theme"));
            await me.Until(() => me.Sees("Hover throttle") && !me.Sees("—"), 60, "live figures");
            var size = $"{width}x{height}{(dark ? " dark" : "")}";
            foreach (var section in me.All<Expander>().ToArray()) section.IsExpanded = true;
            await Pilot.Settle();
            async Task Screen(string name)
            {
                Shot(window, $"{size} {name}");
                foreach (var p in Audit(window, me)) problems.Add($"{name}: {p}");
                foreach (var p in await NotOnTheTabKey(window, me)) problems.Add($"{name}: {p}");
            }
            await Screen("Airframe");
            foreach (var add in new[] { "+ Override motor", "+ Add wing", "+ Add surface" })
            {
                if (add == "+ Add wing") await me.Click(me.Find<CheckBox>("Enable wings"));
                if (add == "+ Add surface") { view.SetVtolModeForTest("quadplane"); await Pilot.Settle(); }
                await me.Click(me.Find<Button>(add));
            }
            await Screen("Rows");
            await me.Click(me.Find<CheckBox>("Enable wings"));
            view.SetFrameByClassForTest(0);  // Custom layout: a row for each motor
            await Pilot.Settle();
            await Screen("Custom layout");
            view.SetFrameByClassForTest(1, 1);
            await me.Click(me.Find<Button>("First-flight tune"));
            await me.Until(() => me.All<SplitButton>().Any(b => Pilot.Name(b).StartsWith("Export tune")), 120, "tune");
            await Screen("Tune");
            await me.Click(me.Find<TabItem>("Log"));
            await Screen("Log");
            Note($"{size}: {problems.Count} problems");
            foreach (var p in problems) Note("  " + p);
            Assert.True(problems.Count == 0, $"{size}:\n{string.Join("\n", problems)}");
        }
        finally { App.Tuner = before; view.StopTimers(); if (dark) view.ToggleThemeForTest(); window.Close(); }
    }

    static bool Interactive(Control c) => c.TemplatedParent == null && c is Button or TextBox or ComboBox or PartBox or CheckBox or TabItem or SplitButton or Expander;

    static IEnumerable<string> Audit(Window window, Pilot me)
    {
        const double target = 24;  // px: WCAG 2.2, 2.5.8 Target Size (Minimum)
        foreach (var c in me.All<Control>().Where(Interactive))
        {
            var name = Pilot.Name(c);
            if (string.IsNullOrWhiteSpace(name) || (c is TextBox or ComboBox or PartBox && AutomationProperties.GetName(c) is null or ""))
                yield return $"{c.GetType().Name} has no name for a screen reader: \"{(c as TextBox)?.PlaceholderText}\" under \"{Near(c)}\"";
            if (c.Bounds.Width < target || c.Bounds.Height < target) yield return $"\"{name}\" is {c.Bounds.Width:0}x{c.Bounds.Height:0} px, less than {target} px";
            if (c is not Expander && c.TranslatePoint(new Point(c.Bounds.Width, 0), window) is Point p && p.X > window.Width + 0.5) yield return $"\"{name}\" goes over the right side of the window";
        }
        Rect Place(Control c) => c.TranslatePoint(default, window) is Point p ? new Rect(p, c.Bounds.Size) : default;
        foreach (var siblings in me.All<Control>().Where(Interactive).GroupBy(c => c.GetVisualAncestors().OfType<Border>().FirstOrDefault(b => b.Classes.Contains("subpanel"))).Where(g => g.Key != null))
        {
            var inner = Place(siblings.Key!).Deflate(siblings.Key!.Padding.Left - 1);
            foreach (var c in siblings.Where(c => Place(c).Right > inner.Right)) yield return $"\"{Pilot.Name(c)}\" goes over the side of its panel";
            var row = siblings.ToArray();
            for (var i = 1; i < row.Length; i++)
                if (Place(row[i]).Inflate(1).Intersects(Place(row[i - 1]))) yield return $"\"{Pilot.Name(row[i])}\" touches \"{Pilot.Name(row[i - 1])}\"";
        }
        foreach (var c in me.All<ContentControl>())
            if (c.Content is string s && s.Replace("__", "").Contains('_')) yield return $"\"{s}\" loses its underscore: the button reads it as an access key";
        foreach (var t in me.All<TextBlock>().Where(t => t.IsEffectivelyEnabled && !string.IsNullOrWhiteSpace(Said(t))))
        {
            if (t.FontSize < 11) yield return $"text of {t.FontSize} px: \"{Said(t)}\"";
            var free = new TextBlock { Text = t.Text, FontSize = t.FontSize, FontFamily = t.FontFamily, FontWeight = t.FontWeight, FontFeatures = t.FontFeatures };
            free.Measure(Size.Infinity);
            if (t.TextWrapping == TextWrapping.NoWrap && t.Text != null && free.DesiredSize.Width > t.Bounds.Width + 1.5) yield return $"cut text ({free.DesiredSize.Width:0} px in {t.Bounds.Width:0}): \"{Said(t)}\"";
            if (t.Foreground is ISolidColorBrush ink && Paper(t) is Color paper)
            {
                var faded = t.GetVisualAncestors().Prepend(t).Aggregate(1.0, (o, v) => o * v.Opacity);
                var ratio = Contrast(Over(ink.Color, ink.Opacity * faded, paper), paper);
                var need = t.FontSize >= 24 || (t.FontSize >= 18.7 && t.FontWeight >= FontWeight.Bold) ? 3.0 : 4.5;  // WCAG 2.2, 1.4.3
                if (ratio < need - 0.005) yield return $"contrast {ratio:0.0} of {need}: \"{Said(t)}\"";
            }
        }
    }

    static string Said(TextBlock t) { var s = (string.IsNullOrEmpty(t.Text) ? t.Inlines?.Text : t.Text) ?? ""; return s.Length > 50 ? s[..50] + "…" : s; }
    static string Near(Control c) => c.GetVisualAncestors().OfType<Expander>().FirstOrDefault() is { } e ? Pilot.Name(e.Header as Control ?? e).Split('\n')[0] : "";

    // The opaque colour behind a text.
    static Color? Paper(Visual v)
    {
        foreach (var a in v.GetVisualAncestors())
        {
            var brush = a switch { Border b => b.Background, Panel p => p.Background, ContentPresenter c => c.Background, TemplatedControl t => t.Background, _ => null };
            if (brush is ISolidColorBrush s && s.Color.A * s.Opacity > 0)
                return s.Color.A * s.Opacity >= 254 ? s.Color : Paper(a) is Color under ? Over(s.Color, s.Opacity, under) : null;
            if (brush is not (null or ISolidColorBrush)) return null;
        }
        return null;
    }

    static Color Over(Color c, double opacity, Color under)
    {
        var a = c.A / 255.0 * opacity;
        byte Mix(byte x, byte y) => (byte)Math.Round(a * x + (1 - a) * y);
        return Color.FromRgb(Mix(c.R, under.R), Mix(c.G, under.G), Mix(c.B, under.B));
    }

    static double Contrast(Color a, Color b)
    {
        static double Light(Color c)
        {
            static double F(byte v) { var x = v / 255.0; return x <= 0.04045 ? x / 12.92 : Math.Pow((x + 0.055) / 1.055, 2.4); }
            return 0.2126 * F(c.R) + 0.7152 * F(c.G) + 0.0722 * F(c.B);
        }
        var (x, y) = (Light(a), Light(b));
        return (Math.Max(x, y) + 0.05) / (Math.Min(x, y) + 0.05);
    }

    /// <summary>The audit finds each kind of problem: an audit that is blind would pass every screen.</summary>
    [AvaloniaFact]
    public async Task TheAuditFindsABadScreen()
    {
        var panel = new StackPanel
        {
            Background = Brushes.White,
            Children =
            {
                new TextBlock { Text = "faint", Foreground = Brushes.LightGray },
                new TextBlock { Text = "faded", Foreground = Brushes.Black, Opacity = 0.3 },
                new TextBlock { Text = "tiny", FontSize = 8 },
                new TextBlock { Text = "a long text in a small space", Width = 40 },
                new TextBox { PlaceholderText = "no name" },
                new Button { Content = "x", Padding = default, MinHeight = 0, Width = 12, Height = 12 },
                new Button { Content = "SOME_PARAM" },
                new Button { Content = "too wide", Width = 500 },
                new Button { Content = "no tab", IsTabStop = false },
            },
        };
        var window = new Window { Width = 300, Height = 400, Content = panel };
        window.Show();
        await Pilot.Settle();
        var me = new Pilot(window);
        var found = string.Join("\n", Audit(window, me).Concat(await NotOnTheTabKey(window, me)));
        window.Close();
        foreach (var part in new[] { "contrast 1.5 of 4.5: \"faint\"", "of 4.5: \"faded\"", "text of 8 px", "cut text", "TextBox has no name", "\"x\" is 12x12 px",
                     "loses its underscore", "\"too wide\" goes over", "does not reach \"no tab\"" })
            Assert.Contains(part, found);
        Assert.DoesNotContain("reach \"too wide\"", found);
    }

    [Fact]
    public void TheContrastFormulaGivesTheKnownValues()
    {
        Assert.Equal(21.0, Contrast(Colors.Black, Colors.White), 2);
        Assert.Equal(4.54, Contrast(Color.Parse("#767676"), Colors.White), 2);
    }

    // Press Tab until the focus comes back to its start. The tabs of a TabControl are one stop: the arrow keys change the tab.
    static async Task<List<string>> NotOnTheTabKey(Window window, Pilot me)
    {
        var seen = new HashSet<Control>();
        for (var i = 0; i < 400; i++)
        {
            window.KeyPressQwerty(PhysicalKey.Tab, RawInputModifiers.None);
            await Pilot.Settle();
            if (window.FocusManager?.GetFocusedElement() is not Control c) continue;
            if (!seen.Add(c)) break;
        }
        var reached = seen.SelectMany(c => c.GetVisualAncestors().OfType<Control>().Prepend(c)).ToHashSet();
        return [.. me.All<Control>().Where(c => Interactive(c) && c.IsEffectivelyEnabled && c is not (TabItem or Expander) && !reached.Contains(c))
            .Select(c => $"the Tab key does not reach \"{Pilot.Name(c)}\" ({c.GetType().Name})")];
    }
}
