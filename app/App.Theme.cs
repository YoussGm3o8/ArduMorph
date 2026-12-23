// Semantic design tokens, numeric input filtering, and compact native inspector helpers.
using System;
using System.Text;
using System.Threading.Tasks;
using Avalonia;
using Avalonia.Controls;
using Avalonia.Input;
using Avalonia.Interactivity;
using Avalonia.Layout;
using Avalonia.Markup.Xaml.MarkupExtensions;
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
    public static readonly Thickness PadSectionBody = new(0, SpaceSm, 0, SpaceMd);  // a flat section: the fields line up with the fields above it
    public static readonly Thickness PadSubPanel = new(SpaceMd);
    public static readonly Thickness PadInput = new(SpaceSm, SpaceXs);
    public static readonly Thickness PadBtn = new(SpaceMd, SpaceXs);
    public static readonly Thickness PadBtnSm = new(SpaceSm, SpaceXs);
    public static readonly CornerRadius Radius = new(6);
    public const double DropDownWidth = 185;  // every dropdown of the left panel: one left edge

    public static readonly Geometry MoonIcon = Geometry.Parse("M21 12.8A9 9 0 1 1 11.2 3a7 7 0 0 0 9.8 9.8z");
    public static readonly Geometry SunIcon = Geometry.Parse("M12 7a5 5 0 1 1 0 10a5 5 0 0 1 0-10zM11 0h2v4h-2zM11 20h2v4h-2zM0 11h4v2H0zM20 11h4v2h-4zM3.5 5l1.5-1.5l2.8 2.8l-1.5 1.5zM16.2 17.7l1.5-1.5l2.8 2.8l-1.5 1.5zM3.5 19l2.8-2.8l1.5 1.5L5 20.5zM16.2 6.3L19 3.5l1.5 1.5l-2.8 2.8z");

    public static readonly FontFeatureCollection Tabular = [FontFeature.Parse("tnum")];  // figures: the interface font, with digits of one width so columns line up
    public static readonly FontFamily Mono = new("Cascadia Mono, JetBrains Mono, Consolas, ui-monospace, monospace");

    public static readonly IBrush Ccw = new SolidColorBrush(Color.Parse("#2563EB"));
    public static readonly IBrush CloseOnDark = new SolidColorBrush(Color.Parse("#F59E0B"));  // amber for a close-to-limit bar on a dark background
    public static readonly IBrush CcwOnDark = new SolidColorBrush(Color.Parse("#60A5FA"));  // the same blue, lighter for a dark background
    public static readonly IBrush Cw = new SolidColorBrush(Color.Parse("#D97706"));
    public static readonly IBrush Wing = new SolidColorBrush(Color.Parse("#0284C7"));

    public static IBrush CanvasBg(bool d) => Brush(d ? "#111113" : "#FAFAFA");
    public static IBrush PanelBg(bool d) => Brush(d ? "#18181B" : "#FFFFFF");
    public static IBrush SubPanelBg(bool d) => Brush(d ? "#1F1F23" : "#F8FAFC");
    public static IBrush Hairline(bool d) => Brush(d ? "#3F3F46" : "#E4E4E7");
    public static IBrush Ink(bool d) => Brush(d ? "#F4F4F5" : "#18181B");
    public static IBrush Muted(bool d) => Brush(d ? "#A1A1AA" : "#71717A");
    public static IBrush PrimaryBg(bool d) => Brush("#0067C0");  // the Fluent accent of the selected toggle buttons: one accent
    public static IBrush PrimaryFg(bool d) => Brush("#FFFFFF");
    public static IBrush OkFg(bool d) => Brush(d ? "#4ADE80" : "#15803D");
    public static IBrush OkBg(bool d) => Brush(d ? "#0B2A17" : "#F0FDF4");
    public static IBrush WarnBg(bool d) => Brush(d ? "#29200A" : "#FEFCE8");
    public static IBrush WarnFg(bool d) => Brush(d ? "#FBBF24" : "#854D0E");
    public static IBrush ErrBg(bool d) => Brush(d ? "#2A1215" : "#FEF2F2");
    public static IBrush ErrFg(bool d) => Brush(d ? "#F87171" : "#991B1B");

    static SolidColorBrush Brush(string hex) => new(Color.Parse(hex));

    public static void ApplyTo(Application app)
    {
        app.Styles.Add(new FluentTheme());
        // The templates fade the placeholder to 50 %: a contrast of 2.0, and "auto" and the estimates are information.
        // Not(":disabled"): a selector with a state wins over the value in the template.
        app.Styles.Add(new Style(x => x.OfType<TextBox>().Not(y => y.Class(":disabled")).Template().OfType<TextBlock>()) { Setters = { new Setter(Visual.OpacityProperty, 1.0) } });
        app.Styles.Add(new Style(x => x.OfType<ComboBox>().Not(y => y.Class(":disabled")).Template().OfType<TextBlock>()) { Setters = { new Setter(Visual.OpacityProperty, 1.0) } });
        app.Styles.Add(new Style(x => x.OfType<TextBox>().Class("wrong").Template().Name("PART_BorderElement"))  // the field of an error, also with the focus or the pointer
        {
            Setters = { new Setter(Border.BorderBrushProperty, new DynamicResourceExtension("WrongFieldBrush")), new Setter(Border.BorderThicknessProperty, new Thickness(2)) },
        });
        // Secondary buttons and the off state of toggle buttons: the panel color with a hairline border, not the Fluent grey fill,
        // which reads as a disabled button. The on state of a toggle button keeps the accent.
        foreach (var dark in new[] { false, true })
        {
            var (rest, over, down, line, lineOver) = dark
                ? ("#18181B", "#27272A", "#3F3F46", "#52525B", "#71717A")
                : ("#FFFFFF", "#F4F4F5", "#E4E4E7", "#A1A1AA", "#71717A");  // border: visible against white
            var keys = new ResourceDictionary { ["WrongFieldBrush"] = ErrFg(dark) };
            foreach (var kind in new[] { "Button", "ToggleButton", "SplitButton", "RepeatButton" })
            {
                keys[kind + "Background"] = Brush(rest);
                keys[kind + "BackgroundPointerOver"] = Brush(over);
                keys[kind + "BackgroundPressed"] = Brush(down);
                keys[kind + "BorderBrush"] = Brush(line);
                keys[kind + "BorderBrushPointerOver"] = Brush(lineOver);
                keys[kind + "BorderBrushPressed"] = Brush(lineOver);
            }
            // Expanders: flat sections like "Frame and mass", a hairline on top of the header and no card
            foreach (var state in new[] { "", "PointerOver", "Pressed" })
            {
                keys["ExpanderHeaderBackground" + state] = state == "" ? Brushes.Transparent : Brush(over);
                keys["ExpanderHeaderBorderBrush" + state] = Brush(dark ? "#27272A" : "#E4E4E7");
            }
            // the on state of a toggle button: the same blue as the primary button, whatever the Windows accent color
            keys["ToggleButtonBackgroundChecked"] = PrimaryBg(dark);
            keys["ToggleButtonBackgroundCheckedPointerOver"] = Brush("#005AA9");
            keys["ToggleButtonBackgroundCheckedPressed"] = Brush("#004E93");
            foreach (var state in new[] { "", "PointerOver", "Pressed" })
            {
                keys["ToggleButtonForegroundChecked" + state] = PrimaryFg(dark);
                keys["ToggleButtonBorderBrushChecked" + state] = Brushes.Transparent;
            }
            foreach (var key in new[] { "TextControlPlaceholderForeground", "ComboBoxPlaceHolderForeground" })  // "auto" and the estimates are information: a readable grey
                foreach (var state in new[] { "", "PointerOver", "Focused", "Pressed", "FocusedPressed" })
                    keys[key + state] = Muted(dark);
            keys["ExpanderContentBackground"] = Brushes.Transparent;
            keys["ExpanderContentBorderBrush"] = Brushes.Transparent;
            app.Resources.ThemeDictionaries[dark ? ThemeVariant.Dark : ThemeVariant.Light] = keys;
        }
        app.Resources["ExpanderHeaderBorderThickness"] = new Thickness(0, 1, 0, 0);
        app.Resources["ExpanderHeaderPadding"] = new Thickness(0, 0, SpaceXs, 0);
        app.Resources["ExpanderMinHeight"] = 40.0;
        app.RequestedThemeVariant = ThemeVariant.Light;
    }

    public static TextBlock SectionLabel(string text) => new()
    {
        Text = text,
        FontSize = 13,
        FontWeight = FontWeight.SemiBold,
        Margin = new Thickness(0, SpaceLg, 0, SpaceSm),
    };

    // The header of a collapsible section: the same look as SectionLabel
    public static TextBlock SectionHeader(string text) => new() { Text = text, FontSize = 13, FontWeight = FontWeight.SemiBold };

    public static TextBlock Hint(string text) => new()
    {
        Classes = { "muted" },
        Text = text,
        FontSize = 12,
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
        b.Click += async (_, _) => await click();
        return b;
    }

    // The primary look on one control: its own resources win over the theme, so it keeps the look in the hover and pressed states.
    public static void Primary(Control c, bool dark, bool on = true)
    {
        foreach (var kind in new[] { "Button", "SplitButton", "DropDownButton" })  // DropDownButton: the browser app
            foreach (var state in new[] { "", "PointerOver", "Pressed" })
            {
                if (on)
                {
                    c.Resources[kind + "Background" + state] = state == "" ? PrimaryBg(dark) : Brush(state == "Pressed" ? "#004E93" : "#005AA9");
                    c.Resources[kind + "Foreground" + state] = PrimaryFg(dark);
                    c.Resources[kind + "BorderBrush" + state] = Brushes.Transparent;
                }
                else
                {
                    c.Resources.Remove(kind + "Background" + state);
                    c.Resources.Remove(kind + "Foreground" + state);
                    c.Resources.Remove(kind + "BorderBrush" + state);
                }
            }
    }

    public static Button RemoveButton(string text = "Remove") => new()
    {
        Content = text,
        FontSize = 12,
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
            FontFeatures = Tabular,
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

    /// <summary>A box for a name: the look of a NumericBox, with any text.</summary>
    public static TextBox NameBox(string? text, string placeholder) => new()
    {
        MinHeight = 28, Height = 28, FontSize = 12, FontFeatures = Tabular, CornerRadius = Radius, Padding = PadInput,
        VerticalContentAlignment = VerticalAlignment.Center, Text = text, PlaceholderText = placeholder,
    };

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
