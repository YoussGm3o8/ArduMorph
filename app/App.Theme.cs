// Semantic design tokens and compact native inspector controls (Fluent 2 / Linear-inspired restraint).
using System;
using System.Threading.Tasks;
using Avalonia;
using Avalonia.Controls;
using Avalonia.Layout;
using Avalonia.Media;
using Avalonia.Styling;
using Avalonia.Themes.Fluent;

namespace ArduMorph;

static class UiTheme
{
    public static readonly FontFamily Mono = new("Cascadia Mono, JetBrains Mono, Consolas, ui-monospace, monospace");

    // Semantic engineering accents (used sparingly for rotor spin, wings, and status)
    public static readonly IBrush Ccw = new SolidColorBrush(Color.Parse("#2563EB"));
    public static readonly IBrush Cw = new SolidColorBrush(Color.Parse("#D97706"));
    public static readonly IBrush Wing = new SolidColorBrush(Color.Parse("#0284C7"));

    public static IBrush CanvasBg(bool d) => Brush(d ? "#111113" : "#FAFAFA");
    public static IBrush PanelBg(bool d) => Brush(d ? "#18181B" : "#FFFFFF");
    public static IBrush ToolbarBg(bool d) => Brush(d ? "#18181B" : "#FFFFFF");
    public static IBrush Hairline(bool d) => Brush(d ? "#27272A" : "#E4E4E7");
    public static IBrush GridDot(bool d) => Brush(d ? "#27272A" : "#E4E4E7");
    public static IBrush Ink(bool d) => Brush(d ? "#F4F4F5" : "#18181B");
    public static IBrush Muted(bool d) => Brush(d ? "#A1A1AA" : "#71717A");
    public static IBrush PrimaryBg(bool d) => Brush(d ? "#F4F4F5" : "#18181B");
    public static IBrush PrimaryFg(bool d) => Brush(d ? "#18181B" : "#FFFFFF");
    public static IBrush OkFg(bool d) => Brush(d ? "#4ADE80" : "#15803D");
    public static IBrush WarnBg(bool d) => Brush(d ? "#29200A" : "#FEFCE8");
    public static IBrush WarnFg(bool d) => Brush(d ? "#FBBF24" : "#854D0E");
    public static IBrush ErrBg(bool d) => Brush(d ? "#2A1215" : "#FEF2F2");
    public static IBrush ErrFg(bool d) => Brush(d ? "#F87171" : "#991B1B");

    static SolidColorBrush Brush(string hex) => new(Color.Parse(hex));

    public static void ApplyTo(Application app)
    {
        app.Styles.Add(new FluentTheme());
        app.RequestedThemeVariant = ThemeVariant.Light;
    }

    public static TextBlock SectionLabel(string text) => new()
    {
        Classes = { "muted" },
        Text = text.ToUpperInvariant(),
        FontSize = 10.5,
        FontWeight = FontWeight.SemiBold,
        LetterSpacing = 0.8,
        Margin = new Thickness(0, 12, 0, 6),
    };

    public static TextBlock Hint(string text) => new()
    {
        Classes = { "muted" },
        Text = text,
        FontSize = 11,
        TextWrapping = TextWrapping.Wrap,
        Margin = new Thickness(0, 2, 0, 4),
    };

    public static Button ToolButton(string text, Func<Task> click, bool primary = false)
    {
        var b = new Button
        {
            Content = text,
            FontSize = 12,
            CornerRadius = new CornerRadius(5),
            Padding = new Thickness(11, 5),
            MinHeight = 28,
            FontWeight = primary ? FontWeight.SemiBold : FontWeight.Normal,
        };
        if (primary) b.Classes.Add("primary");
        b.Click += async (_, _) => await click();
        return b;
    }
}
