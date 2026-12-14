// Semantic design tokens, numeric input filtering, and compact native inspector helpers.
using System;
using System.Text;
using System.Threading.Tasks;
using Avalonia;
using Avalonia.Controls;
using Avalonia.Input;
using Avalonia.Interactivity;
using Avalonia.Layout;
using Avalonia.Media;
using Avalonia.Styling;
using Avalonia.Themes.Fluent;

namespace ArduMorph;

enum NumericKind { UnsignedInt, UnsignedFloat, SignedFloat }

static class UiTheme
{
    public const double SpaceXs = 4;
    public const double SpaceSm = 8;
    public const double SpaceMd = 12;
    public const double SpaceLg = 16;

    public static readonly Thickness PadPage = new(SpaceLg);
    public static readonly Thickness PadBar = new(SpaceLg, SpaceSm);
    public static readonly Thickness PadSection = new(SpaceMd);
    public static readonly Thickness PadSubPanel = new(SpaceMd, 10);
    public static readonly Thickness PadInput = new(SpaceSm, SpaceXs);
    public static readonly Thickness PadBtn = new(SpaceMd, 5);
    public static readonly Thickness PadBtnSm = new(SpaceSm, 3);
    public static readonly CornerRadius Radius = new(6);

    public static readonly FontFamily Mono = new("Cascadia Mono, JetBrains Mono, Consolas, ui-monospace, monospace");

    public static readonly IBrush Ccw = new SolidColorBrush(Color.Parse("#2563EB"));
    public static readonly IBrush Cw = new SolidColorBrush(Color.Parse("#D97706"));
    public static readonly IBrush Wing = new SolidColorBrush(Color.Parse("#0284C7"));

    public static IBrush CanvasBg(bool d) => Brush(d ? "#111113" : "#FAFAFA");
    public static IBrush PanelBg(bool d) => Brush(d ? "#18181B" : "#FFFFFF");
    public static IBrush SubPanelBg(bool d) => Brush(d ? "#1F1F23" : "#F8FAFC");
    public static IBrush Hairline(bool d) => Brush(d ? "#27272A" : "#E4E4E7");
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
        Margin = new Thickness(0, SpaceSm, 0, SpaceSm),
    };

    public static TextBlock Hint(string text) => new()
    {
        Classes = { "muted" },
        Text = text,
        FontSize = 11,
        TextWrapping = TextWrapping.Wrap,
        Margin = new Thickness(0, SpaceXs, 0, SpaceXs),
    };

    public static Button ToolButton(string text, Func<Task> click, bool primary = false)
    {
        var b = new Button
        {
            Content = text,
            FontSize = 12,
            CornerRadius = Radius,
            Padding = PadBtn,
            MinHeight = 28,
            FontWeight = primary ? FontWeight.SemiBold : FontWeight.Normal,
        };
        if (primary) b.Classes.Add("primary");
        b.Click += async (_, _) => await click();
        return b;
    }

    public static Button RemoveButton(string text = "Remove") => new()
    {
        Content = text,
        FontSize = 11,
        CornerRadius = Radius,
        Padding = PadBtnSm,
        MinHeight = 24,
        VerticalAlignment = VerticalAlignment.Center,
    };

    public static TextBox NumericBox(NumericKind kind, string? text = null, string? placeholder = null, double width = double.NaN)
    {
        var box = new TextBox
        {
            Width = width,
            MinHeight = 28,
            Height = 28,
            FontSize = 12,
            FontFamily = Mono,
            CornerRadius = Radius,
            Padding = PadInput,
            HorizontalContentAlignment = HorizontalAlignment.Right,
            VerticalContentAlignment = VerticalAlignment.Center,
            Text = text,
            PlaceholderText = placeholder,
        };
        AttachNumericFilter(box, kind);
        return box;
    }

    internal static bool AcceptNumericInput(string current, int selStart, int selEnd, string incoming, NumericKind kind)
    {
        var allowDot = kind != NumericKind.UnsignedInt;
        var allowNeg = kind == NumericKind.SignedFloat;
        var start = Math.Clamp(Math.Min(selStart, selEnd), 0, current.Length);
        var end = Math.Clamp(Math.Max(selStart, selEnd), 0, current.Length);
        var candidate = current[..start] + incoming + current[end..];
        var hasDot = false;
        for (var i = 0; i < candidate.Length; i++)
        {
            var ch = candidate[i];
            if (char.IsDigit(ch)) continue;
            if (allowNeg && ch == '-' && i == 0) continue;
            if (allowDot && (ch == '.' || ch == ',') && !hasDot) { hasDot = true; continue; }
            return false;
        }
        return true;
    }

    public static void AttachNumericFilter(TextBox box, NumericKind kind)
    {
        var allowDot = kind != NumericKind.UnsignedInt;
        var allowNeg = kind == NumericKind.SignedFloat;
        var sanitizing = false;

        box.AddHandler(InputElement.TextInputEvent, (_, e) =>
        {
            if (string.IsNullOrEmpty(e.Text)) return;
            if (!AcceptNumericInput(box.Text ?? "", box.SelectionStart, box.SelectionEnd, e.Text, kind))
                e.Handled = true;
        }, RoutingStrategies.Tunnel);

        box.TextChanged += (_, _) =>
        {
            if (sanitizing || string.IsNullOrEmpty(box.Text)) return;
            var clean = SanitizeNumeric(box.Text, allowDot, allowNeg);
            if (clean == box.Text) return;
            sanitizing = true;
            var caret = Math.Min(box.CaretIndex, clean.Length);
            box.Text = clean;
            box.CaretIndex = caret;
            sanitizing = false;
        };
    }

    static string SanitizeNumeric(string raw, bool allowDot, bool allowNeg)
    {
        var sb = new StringBuilder(raw.Length);
        var hasDot = false;
        for (var i = 0; i < raw.Length; i++)
        {
            var ch = raw[i];
            if (char.IsDigit(ch)) sb.Append(ch);
            else if (allowNeg && ch == '-' && sb.Length == 0) sb.Append('-');
            else if (allowDot && (ch == '.' || ch == ',') && !hasDot) { sb.Append('.'); hasDot = true; }
        }
        return sb.ToString();
    }
}
