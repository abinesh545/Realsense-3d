using System.Globalization;
using System.Numerics;
using System.Text;

namespace DimensioningStudio.Core.Logging;

/// <summary>A logged point cloud: points in millimetres (ArUco world frame, floor Z = 0) with optional RGB colours.</summary>
public sealed record LoggedPointCloud(Vector3[] PointsMm, byte[]? ColorsRgb = null)
{
    public int Count => PointsMm.Length;
    public bool HasColors => ColorsRgb is { } c && c.Length >= PointsMm.Length * 3;
}

/// <summary>
/// Reads / writes point clouds as binary little-endian PLY (opens in CloudCompare, MeshLab, Open3D, Blender) and
/// writes them as CSV (x_mm, y_mm, z_mm, r, g, b) for Excel.
/// </summary>
public static class PointCloudFile
{
    /// <summary>Excel's row limit minus the header: larger clouds are written to CSV only.</summary>
    public const int ExcelMaxRows = 1_048_575;

    /// <summary>Writes metres-based world points as a millimetre PLY. Returns the number of points written.</summary>
    public static int WritePlyFromMeters(string path, IReadOnlyList<Vector3> pointsMeters, byte[]? colorsRgb = null, string? comment = null)
    {
        var mm = new Vector3[pointsMeters.Count];
        for (int i = 0; i < mm.Length; i++) mm[i] = pointsMeters[i] * 1000f;
        WritePly(path, new LoggedPointCloud(mm, colorsRgb), comment);
        return mm.Length;
    }

    public static void WritePly(string path, LoggedPointCloud cloud, string? comment = null)
    {
        Directory.CreateDirectory(Path.GetDirectoryName(Path.GetFullPath(path))!);
        bool color = cloud.HasColors;
        var header = new StringBuilder();
        header.Append("ply\nformat binary_little_endian 1.0\n");
        header.Append("comment 3D Dimensioning Studio measurement log, units = millimetres, ArUco world frame (floor Z = 0)\n");
        if (!string.IsNullOrWhiteSpace(comment)) header.Append("comment ").Append(comment.Replace('\n', ' ')).Append('\n');
        header.Append(CultureInfo.InvariantCulture, $"element vertex {cloud.Count}\n");
        header.Append("property float x\nproperty float y\nproperty float z\n");
        if (color) header.Append("property uchar red\nproperty uchar green\nproperty uchar blue\n");
        header.Append("end_header\n");

        string temp = path + ".tmp";
        using (var fs = File.Create(temp))
        using (var bw = new BinaryWriter(fs))
        {
            bw.Write(Encoding.ASCII.GetBytes(header.ToString()));
            for (int i = 0; i < cloud.Count; i++)
            {
                var p = cloud.PointsMm[i];
                bw.Write(p.X); bw.Write(p.Y); bw.Write(p.Z);
                if (color)
                {
                    bw.Write(cloud.ColorsRgb![i * 3]);
                    bw.Write(cloud.ColorsRgb[(i * 3) + 1]);
                    bw.Write(cloud.ColorsRgb[(i * 3) + 2]);
                }
            }
        }
        File.Move(temp, path, overwrite: true);
    }

    /// <summary>Reads a PLY written by <see cref="WritePly"/> (binary little-endian x/y/z floats, optional uchar RGB).</summary>
    public static LoggedPointCloud ReadPly(string path)
    {
        using var fs = File.OpenRead(path);
        using var br = new BinaryReader(fs);
        int count = 0;
        bool color = false;
        var line = new StringBuilder();
        while (true)
        {
            line.Clear();
            int b;
            while ((b = fs.ReadByte()) is not (-1 or '\n')) line.Append((char)b);
            if (b == -1) throw new InvalidDataException("Unexpected end of PLY header.");
            string l = line.ToString().Trim();
            if (l.StartsWith("format", StringComparison.Ordinal) && !l.Contains("binary_little_endian", StringComparison.Ordinal))
                throw new InvalidDataException("Only binary little-endian PLY files are supported.");
            if (l.StartsWith("element vertex", StringComparison.Ordinal)) count = int.Parse(l[15..], CultureInfo.InvariantCulture);
            if (l == "property uchar red") color = true;
            if (l == "end_header") break;
        }
        var pts = new Vector3[count];
        var cols = color ? new byte[count * 3] : null;
        for (int i = 0; i < count; i++)
        {
            pts[i] = new Vector3(br.ReadSingle(), br.ReadSingle(), br.ReadSingle());
            if (cols is not null)
            {
                cols[i * 3] = br.ReadByte();
                cols[(i * 3) + 1] = br.ReadByte();
                cols[(i * 3) + 2] = br.ReadByte();
            }
        }
        return new LoggedPointCloud(pts, cols);
    }

    /// <summary>Writes x_mm,y_mm,z_mm[,r,g,b] rows.</summary>
    public static void WriteCsv(TextWriter w, LoggedPointCloud cloud)
    {
        var inv = CultureInfo.InvariantCulture;
        bool color = cloud.HasColors;
        w.WriteLine(color ? "x_mm,y_mm,z_mm,r,g,b" : "x_mm,y_mm,z_mm");
        for (int i = 0; i < cloud.Count; i++)
        {
            var p = cloud.PointsMm[i];
            w.Write(p.X.ToString("F2", inv)); w.Write(',');
            w.Write(p.Y.ToString("F2", inv)); w.Write(',');
            w.Write(p.Z.ToString("F2", inv));
            if (color)
            {
                w.Write(',');
                w.Write(cloud.ColorsRgb![i * 3].ToString(inv)); w.Write(',');
                w.Write(cloud.ColorsRgb[(i * 3) + 1].ToString(inv)); w.Write(',');
                w.Write(cloud.ColorsRgb[(i * 3) + 2].ToString(inv));
            }
            w.WriteLine();
        }
    }
}
