using System.Globalization;
using System.Text;

namespace DimensioningStudio.Reporting;

public readonly record struct PdfColor(double R, double G, double B)
{
    public static readonly PdfColor Ink = new(0.07, 0.09, 0.15);
    public static readonly PdfColor Muted = new(0.39, 0.45, 0.55);
    public static readonly PdfColor Accent = new(0.10, 0.40, 0.84);
    public static readonly PdfColor Rule = new(0.80, 0.84, 0.89);
    public static readonly PdfColor Panel = new(0.94, 0.96, 0.985);
    public static readonly PdfColor White = new(1, 1, 1);
    public static readonly PdfColor Good = new(0.07, 0.52, 0.24);
    public static readonly PdfColor Warn = new(0.70, 0.42, 0.0);
    public static readonly PdfColor WarnPanel = new(1.0, 0.97, 0.88);
}

/// <summary>
/// Minimal, dependency-free PDF 1.4 writer (Helvetica / Helvetica-Bold, WinAnsi text, lines, filled
/// rectangles, and embedded JPEG images) with simple flow layout and automatic pagination.
/// </summary>
public sealed class PdfDocumentWriter
{
    public const double PageWidth = 595.28;   // A4 portrait, points
    public const double PageHeight = 841.89;
    public const double MarginLeft = 46;
    public const double MarginRight = 46;
    public const double MarginTop = 48;
    public const double MarginBottom = 50;

    private sealed class ImageResource
    {
        public byte[] Jpeg = [];
        public int Width;
        public int Height;
        public string ResourceName = string.Empty;
    }

    private sealed class PageContent
    {
        public List<string> Ops { get; } = [];
        public List<ImageResource> Images { get; } = [];
    }

    private readonly List<PageContent> _pages = [];
    private PageContent _page;
    private double _cursor;
    private string _footerLeft = string.Empty;
    private int _imageCounter;

    public PdfDocumentWriter()
    {
        _page = NewPageInternal();
    }

    public double ContentWidth => PageWidth - MarginLeft - MarginRight;
    public double CursorFromTop => _cursor;
    public double BottomLimit => PageHeight - MarginBottom;
    public int PageCount => _pages.Count;

    public void SetFooter(string text) => _footerLeft = text ?? string.Empty;

    public void NewPage() => _page = NewPageInternal();

    public void EnsureSpace(double height)
    {
        if (_cursor + height > BottomLimit) NewPage();
    }

    public void AddSpacer(double height) => _cursor += height;

    private PageContent NewPageInternal()
    {
        var page = new PageContent();
        _pages.Add(page);
        _cursor = MarginTop;
        return page;
    }

    // ------------------------------------------------------------------ primitives

    public double MeasureText(string? text, double fontSize, bool bold = false)
    {
        if (string.IsNullOrEmpty(text)) return 0;
        double units = 0;
        foreach (char c in text) units += CharWidthUnits(c, bold);
        return units * fontSize;
    }

    public void DrawText(string text, double x, double baselineFromTop, double fontSize, bool bold = false, PdfColor? color = null)
        => AppendText(_page, text, x, baselineFromTop, fontSize, bold, color ?? PdfColor.Ink);

    private static void AppendText(PageContent page, string text, double x, double baselineFromTop, double fontSize, bool bold, PdfColor color)
    {
        string font = bold ? "/F2" : "/F1";
        double y = PageHeight - baselineFromTop;
        page.Ops.Add(
            $"BT {F(color.R)} {F(color.G)} {F(color.B)} rg {font} {F(fontSize)} Tf {F(x)} {F(y)} Td ({EscapePdfText(text)}) Tj ET");
    }

    public void DrawRect(double x, double top, double width, double height, PdfColor? fill = null, PdfColor? stroke = null, double strokeWidth = 0.6)
    {
        double y = PageHeight - top - height;
        if (fill is { } f)
            _page.Ops.Add($"{F(f.R)} {F(f.G)} {F(f.B)} rg {F(x)} {F(y)} {F(width)} {F(height)} re f");
        if (stroke is { } s)
            _page.Ops.Add($"{F(s.R)} {F(s.G)} {F(s.B)} RG {F(strokeWidth)} w {F(x)} {F(y)} {F(width)} {F(height)} re S");
    }

    public void DrawLine(double x1, double top1, double x2, double top2, PdfColor? color = null, double width = 0.6)
    {
        var c = color ?? PdfColor.Rule;
        _page.Ops.Add($"{F(c.R)} {F(c.G)} {F(c.B)} RG {F(width)} w {F(x1)} {F(PageHeight - top1)} m {F(x2)} {F(PageHeight - top2)} l S");
    }

    public void DrawImageJpeg(byte[] jpeg, double x, double top, double width, double height)
    {
        var (w, h) = ReadJpegDimensions(jpeg);
        var image = new ImageResource { Jpeg = jpeg, Width = w, Height = h, ResourceName = $"Im{++_imageCounter}" };
        _page.Images.Add(image);
        double y = PageHeight - top - height;
        _page.Ops.Add($"q {F(width)} 0 0 {F(height)} {F(x)} {F(y)} cm /{image.ResourceName} Do Q");
    }

    // ------------------------------------------------------------------ flow layout helpers

    public void WriteParagraph(string text, double fontSize = 9.5, bool bold = false, PdfColor? color = null, double indent = 0, double lineHeightFactor = 1.4, double spaceAfter = 4)
    {
        if (string.IsNullOrWhiteSpace(text)) { _cursor += spaceAfter; return; }
        double lineHeight = fontSize * lineHeightFactor;
        foreach (string line in WrapText(text, ContentWidth - indent, fontSize, bold))
        {
            EnsureSpace(lineHeight);
            DrawText(line, MarginLeft + indent, _cursor + fontSize, fontSize, bold, color);
            _cursor += lineHeight;
        }
        _cursor += spaceAfter;
    }

    public void WriteSectionTitle(string title)
    {
        EnsureSpace(34);
        AddSpacer(6);
        DrawText(title.ToUpperInvariant(), MarginLeft, _cursor + 10, 10.5, bold: true, PdfColor.Accent);
        _cursor += 15;
        DrawLine(MarginLeft, _cursor, PageWidth - MarginRight, _cursor, PdfColor.Rule, 0.8);
        _cursor += 8;
    }

    public void WriteKeyValue(string label, string value, double labelWidth = 150, double fontSize = 9.5)
    {
        double lineHeight = fontSize * 1.5;
        var valueLines = WrapText(value ?? string.Empty, ContentWidth - labelWidth, fontSize, bold: false);
        EnsureSpace(lineHeight * Math.Max(1, valueLines.Count));
        DrawText(label, MarginLeft, _cursor + fontSize, fontSize, bold: true, PdfColor.Muted);
        double y = _cursor;
        foreach (string line in valueLines)
        {
            DrawText(line, MarginLeft + labelWidth, y + fontSize, fontSize, false, PdfColor.Ink);
            y += lineHeight;
        }
        _cursor = y + 1;
    }

    public void WriteTable(string[] headers, IReadOnlyList<string[]> rows, double[] columnFractions, bool[]? boldColumns = null)
    {
        double total = columnFractions.Sum();
        var widths = columnFractions.Select(f => ContentWidth * f / total).ToArray();
        double rowHeight = 19;
        const double fontSize = 8.6;

        EnsureSpace(rowHeight * 2);
        DrawRect(MarginLeft, _cursor, ContentWidth, rowHeight, PdfColor.Panel);
        double x = MarginLeft;
        for (int c = 0; c < headers.Length; c++)
        {
            string text = FitText(headers[c], widths[c] - 8, fontSize, bold: true);
            DrawText(text, x + 4, _cursor + 13, fontSize, bold: true, PdfColor.Muted);
            x += widths[c];
        }
        _cursor += rowHeight;
        DrawLine(MarginLeft, _cursor, PageWidth - MarginRight, _cursor, PdfColor.Rule, 0.8);

        for (int r = 0; r < rows.Count; r++)
        {
            if (_cursor + rowHeight > BottomLimit)
            {
                NewPage();
                DrawRect(MarginLeft, _cursor, ContentWidth, rowHeight, PdfColor.Panel);
                x = MarginLeft;
                for (int c = 0; c < headers.Length; c++)
                {
                    DrawText(FitText(headers[c], widths[c] - 8, fontSize, true), x + 4, _cursor + 13, fontSize, true, PdfColor.Muted);
                    x += widths[c];
                }
                _cursor += rowHeight;
            }

            var row = rows[r];
            bool boldRow = boldColumns is not null && boldColumns.Length > 0 && boldColumns[0] && r == 0;
            if (r % 2 == 1) DrawRect(MarginLeft, _cursor, ContentWidth, rowHeight, new PdfColor(0.975, 0.982, 0.99));
            x = MarginLeft;
            for (int c = 0; c < headers.Length; c++)
            {
                string raw = c < row.Length ? row[c] : string.Empty;
                bool bold = boldColumns is not null && c < boldColumns.Length && boldColumns[c];
                DrawText(FitText(raw, widths[c] - 8, fontSize, bold), x + 4, _cursor + 13, fontSize, bold, PdfColor.Ink);
                x += widths[c];
            }
            _cursor += rowHeight;
            DrawLine(MarginLeft, _cursor, PageWidth - MarginRight, _cursor, PdfColor.Rule, 0.4);
        }
        _cursor += 8;
    }

    public void WriteCallout(string text, PdfColor? fill = null, PdfColor? textColor = null)
    {
        const double fontSize = 9.0;
        double lineHeight = fontSize * 1.4;
        var lines = WrapText(text, ContentWidth - 20, fontSize, bold: false);
        double height = (lines.Count * lineHeight) + 14;
        EnsureSpace(height + 6);
        DrawRect(MarginLeft, _cursor, ContentWidth, height, fill ?? PdfColor.Panel, PdfColor.Rule, 0.5);
        double y = _cursor + 7;
        foreach (string line in lines)
        {
            DrawText(line, MarginLeft + 10, y + fontSize, fontSize, false, textColor ?? PdfColor.Ink);
            y += lineHeight;
        }
        _cursor += height + 8;
    }

    public void WriteImageJpeg(byte[] jpeg, double maxWidth = 0, double maxHeight = 250)
    {
        var (pw, ph) = ReadJpegDimensions(jpeg);
        double w = maxWidth <= 0 ? ContentWidth : Math.Min(maxWidth, ContentWidth);
        double scale = Math.Min(w / pw, maxHeight / ph);
        double drawW = pw * scale;
        double drawH = ph * scale;
        EnsureSpace(drawH + 10);
        double x = MarginLeft + ((ContentWidth - drawW) / 2.0);
        DrawRect(x - 1, _cursor - 1, drawW + 2, drawH + 2, null, PdfColor.Rule, 0.6);
        DrawImageJpeg(jpeg, x, _cursor, drawW, drawH);
        _cursor += drawH + 10;
    }

    public List<string> WrapText(string text, double maxWidth, double fontSize, bool bold)
    {
        var lines = new List<string>();
        if (string.IsNullOrEmpty(text)) return lines;

        var paragraphs = text.Replace("\r\n", "\n").Replace('\r', '\n').Split('\n');
        foreach (string paragraph in paragraphs)
        {
            if (paragraph.Length == 0) { lines.Add(string.Empty); continue; }

            var words = paragraph.Split(' ', StringSplitOptions.RemoveEmptyEntries);
            var current = new StringBuilder();
            foreach (string word in words)
            {
                string candidate = current.Length == 0 ? word : current + " " + word;
                if (MeasureText(candidate, fontSize, bold) <= maxWidth)
                {
                    current.Clear().Append(candidate);
                    continue;
                }

                if (current.Length > 0)
                {
                    lines.Add(current.ToString());
                    current.Clear();
                }

                // Hard-split a single word that is wider than the available line.
                string remaining = word;
                while (MeasureText(remaining, fontSize, bold) > maxWidth && remaining.Length > 1)
                {
                    int take = remaining.Length - 1;
                    while (take > 1 && MeasureText(remaining[..take], fontSize, bold) > maxWidth) take--;
                    lines.Add(remaining[..take]);
                    remaining = remaining[take..];
                }
                current.Append(remaining);
            }

            if (current.Length > 0) lines.Add(current.ToString());
        }
        return lines;
    }

    public string FitText(string text, double maxWidth, double fontSize, bool bold)
    {
        if (string.IsNullOrEmpty(text)) return string.Empty;
        if (MeasureText(text, fontSize, bold) <= maxWidth) return text;
        string trimmed = text;
        while (trimmed.Length > 1 && MeasureText(trimmed + "…", fontSize, bold) > maxWidth)
        {
            trimmed = trimmed[..^1];
        }
        return trimmed + "...";
    }

    // ------------------------------------------------------------------ build

    public byte[] Build()
    {
        int totalPages = _pages.Count;
        for (int i = 0; i < totalPages; i++)
        {
            var page = _pages[i];
            double lineY = PageHeight - 38;
            page.Ops.Add($"{F(PdfColor.Rule.R)} {F(PdfColor.Rule.G)} {F(PdfColor.Rule.B)} RG 0.5 w {F(MarginLeft)} {F(lineY)} m {F(PageWidth - MarginRight)} {F(lineY)} l S");
            AppendText(page, _footerLeft, MarginLeft, PageHeight - 26, 7.5, false, PdfColor.Muted);
            string pageText = $"Page {i + 1} of {totalPages}";
            double tw = MeasureText(pageText, 7.5, false);
            AppendText(page, pageText, PageWidth - MarginRight - tw, PageHeight - 26, 7.5, false, PdfColor.Muted);
        }

        var objects = new SortedDictionary<int, byte[]>();
        int nextObj = 5;
        var pageObjNums = new List<int>();
        var layout = new List<(int PageObj, int ContentObj, List<(ImageResource Image, int ObjNum)> Images)>();

        foreach (var page in _pages)
        {
            int pageObj = nextObj++;
            int contentObj = nextObj++;
            var images = new List<(ImageResource, int)>();
            foreach (var img in page.Images) images.Add((img, nextObj++));
            pageObjNums.Add(pageObj);
            layout.Add((pageObj, contentObj, images));
        }

        objects[1] = Ascii("<< /Type /Catalog /Pages 2 0 R >>");
        objects[2] = Ascii($"<< /Type /Pages /Kids [{string.Join(" ", pageObjNums.Select(n => $"{n} 0 R"))}] /Count {pageObjNums.Count} >>");
        objects[3] = Ascii("<< /Type /Font /Subtype /Type1 /BaseFont /Helvetica /Encoding /WinAnsiEncoding >>");
        objects[4] = Ascii("<< /Type /Font /Subtype /Type1 /BaseFont /Helvetica-Bold /Encoding /WinAnsiEncoding >>");

        for (int i = 0; i < _pages.Count; i++)
        {
            var page = _pages[i];
            var (pageObj, contentObj, images) = layout[i];

            byte[] contentBytes = Encoding.Latin1.GetBytes(string.Join("\n", page.Ops) + "\n");
            using (var stream = new MemoryStream())
            {
                WriteAscii(stream, $"<< /Length {contentBytes.Length} >>\nstream\n");
                stream.Write(contentBytes, 0, contentBytes.Length);
                WriteAscii(stream, "endstream\n");
                objects[contentObj] = stream.ToArray();
            }

            string xobjects = images.Count > 0
                ? " /XObject << " + string.Join(" ", images.Select(t => $"/{t.Image.ResourceName} {t.ObjNum} 0 R")) + " >>"
                : string.Empty;
            string pageDict =
                $"<< /Type /Page /Parent 2 0 R /MediaBox [0 0 {F(PageWidth)} {F(PageHeight)}] " +
                $"/Resources << /Font << /F1 3 0 R /F2 4 0 R >>{xobjects} >> /Contents {contentObj} 0 R >>";
            objects[pageObj] = Ascii(pageDict);

            foreach (var (image, objNum) in images)
            {
                using var stream = new MemoryStream();
                WriteAscii(stream,
                    $"<< /Type /XObject /Subtype /Image /Width {image.Width} /Height {image.Height} /ColorSpace /DeviceRGB /BitsPerComponent 8 /Filter /DCTDecode /Length {image.Jpeg.Length} >>\nstream\n");
                stream.Write(image.Jpeg, 0, image.Jpeg.Length);
                WriteAscii(stream, "\nendstream\n");
                objects[objNum] = stream.ToArray();
            }
        }

        using var output = new MemoryStream();
        WriteAscii(output, "%PDF-1.4\n");
        output.Write([0x25, 0xE2, 0xE3, 0xCF, 0xD3, 0x0A]);

        int maxObj = objects.Keys.Max();
        var offsets = new long[maxObj + 1];
        foreach (var kv in objects)
        {
            offsets[kv.Key] = output.Position;
            WriteAscii(output, $"{kv.Key} 0 obj\n");
            output.Write(kv.Value, 0, kv.Value.Length);
            WriteAscii(output, "\nendobj\n");
        }

        long xrefPos = output.Position;
        WriteAscii(output, $"xref\n0 {maxObj + 1}\n");
        WriteAscii(output, "0000000000 65535 f \n");
        for (int i = 1; i <= maxObj; i++)
        {
            WriteAscii(output, $"{offsets[i]:D10} 00000 n \n");
        }
        WriteAscii(output, $"trailer\n<< /Size {maxObj + 1} /Root 1 0 R >>\nstartxref\n{xrefPos}\n%%EOF\n");
        return output.ToArray();
    }

    // ------------------------------------------------------------------ helpers

    public static (int Width, int Height) ReadJpegDimensions(byte[] jpeg)
    {
        if (jpeg.Length < 4 || jpeg[0] != 0xFF || jpeg[1] != 0xD8)
            throw new ArgumentException("Snapshot bytes are not a JPEG image.", nameof(jpeg));

        int i = 2;
        while (i + 9 < jpeg.Length)
        {
            if (jpeg[i] != 0xFF) { i++; continue; }
            byte marker = jpeg[i + 1];
            if (marker == 0xFF) { i++; continue; }
            if (marker == 0xD8 || marker == 0xD9 || (marker >= 0xD0 && marker <= 0xD7)) { i += 2; continue; }

            int len = (jpeg[i + 2] << 8) | jpeg[i + 3];
            if (len < 2) break;
            bool isSof = marker >= 0xC0 && marker <= 0xCF && marker != 0xC4 && marker != 0xC8 && marker != 0xCC;
            if (isSof && i + 8 < jpeg.Length)
            {
                int h = (jpeg[i + 5] << 8) | jpeg[i + 6];
                int w = (jpeg[i + 7] << 8) | jpeg[i + 8];
                if (w > 0 && h > 0) return (w, h);
            }
            i += 2 + len;
        }
        throw new ArgumentException("JPEG dimensions could not be read.", nameof(jpeg));
    }

    private static string F(double v) => v.ToString("0.###", CultureInfo.InvariantCulture);

    private static byte[] Ascii(string s) => Encoding.ASCII.GetBytes(s);

    private static void WriteAscii(Stream stream, string s)
    {
        byte[] bytes = Encoding.ASCII.GetBytes(s);
        stream.Write(bytes, 0, bytes.Length);
    }

    private static string EscapePdfText(string text)
    {
        var sb = new StringBuilder(text.Length + 8);
        foreach (char raw in text)
        {
            char ch = raw;
            if (ch == '\r' || ch == '\n' || ch == '\t') { sb.Append(' '); continue; }
            if (ch is '\u2014' or '\u2013' or '\u2212') ch = '-';
            else if (ch == '\u2022') ch = '\u0095';
            else if (ch > 0xFF || ch < 0x20) ch = '?';

            if (ch is '(' or ')' or '\\') sb.Append('\\').Append(ch);
            else if (ch < 0x20 || ch > 0x7E) sb.Append('\\').Append(Convert.ToString(ch, 8).PadLeft(3, '0'));
            else sb.Append(ch);
        }
        return sb.ToString();
    }

    private static double CharWidthUnits(char c, bool bold)
    {
        double w = c switch
        {
            ' ' => 0.278,
            'i' or 'l' or 'I' or 'j' or '.' or ',' or ':' or ';' or '|' or '!' or '\'' => 0.27,
            'f' or 't' or 'r' or '(' or ')' or '[' or ']' or '-' => 0.34,
            'm' or 'w' or 'M' or 'W' => 0.84,
            >= 'A' and <= 'Z' => 0.68,
            >= '0' and <= '9' => 0.56,
            _ => 0.52
        };
        if (bold) w *= 1.07;
        return w;
    }
}
