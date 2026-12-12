using System.Globalization;
using System.Text;

namespace RelaySim.Core.Logging;

/// <summary>
/// Buffered UTF-8 CSV writer. Values are formatted with the invariant culture (dot decimal
/// separator) so files open identically on Turkish and English systems. Rows are buffered in
/// memory and flushed periodically to keep disk I/O off the physics loop's critical path.
/// </summary>
public sealed class CsvLogger : IDisposable
{
    private readonly StreamWriter _w;
    private readonly object _lock = new();
    private int _pending;
    public string Path { get; }

    public CsvLogger(string path, params string[] columns)
    {
        Path = path;
        Directory.CreateDirectory(System.IO.Path.GetDirectoryName(path)!);
        _w = new StreamWriter(path, false, new UTF8Encoding(encoderShouldEmitUTF8Identifier: true), 1 << 16);
        _w.WriteLine(string.Join(",", columns));
    }

    public void Row(params object?[] values)
    {
        var sb = new StringBuilder();
        for (int i = 0; i < values.Length; i++)
        {
            if (i > 0) sb.Append(',');
            sb.Append(Format(values[i]));
        }
        lock (_lock)
        {
            _w.WriteLine(sb.ToString());
            if (++_pending >= 200) { _w.Flush(); _pending = 0; }
        }
    }

    public static string Format(object? v) => v switch
    {
        null => "",
        double d when double.IsNaN(d) => "",
        double d => d.ToString("0.######", CultureInfo.InvariantCulture),
        float f => f.ToString("0.####", CultureInfo.InvariantCulture),
        bool b => b ? "1" : "0",
        DateTime t => t.ToUniversalTime().ToString("yyyy-MM-ddTHH:mm:ss.fffZ", CultureInfo.InvariantCulture),
        string s when s.Contains(',') || s.Contains('"') => "\"" + s.Replace("\"", "\"\"") + "\"",
        IFormattable f => f.ToString(null, CultureInfo.InvariantCulture),
        _ => v.ToString() ?? "",
    };

    public void Flush()
    {
        lock (_lock) { _w.Flush(); _pending = 0; }
    }

    public void Dispose()
    {
        lock (_lock) { _w.Flush(); _w.Dispose(); }
    }
}
