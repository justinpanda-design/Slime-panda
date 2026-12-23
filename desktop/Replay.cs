using System.Diagnostics;
using System.IO;
using System.Text.Json;

namespace SlimePanda.Desktop;

internal record Summary(int Packets, int AnchoredTicks, int Ticks, int CalibrationCompletions,
    ulong RecorderDrops, int[] Positions, int[] Invalidations);
internal record Header(string Schema, string Source, int Frames, long EndUs, Summary Summary);

internal record Frame(long Us, string Status, double Progress, bool Anchored, bool[] HandIk,
    Dictionary<string, double[]> Joints, double[] KneeDeg, Dictionary<string, double> Inputs,
    Dictionary<string, long> InputAgeUs, Dictionary<string, string>? InputIssues)
{
    public string? Issue(string role) => InputIssues?.GetValueOrDefault(role);
}

internal record Change(int Index, string Text, bool Recovered);

internal sealed class Replay
{
    public Header Header { get; }
    public Frame[] Frames { get; }
    public string[] Roles { get; }
    public List<Change> Changes { get; } = [];
    private static readonly JsonSerializerOptions Json = new() { PropertyNamingPolicy = JsonNamingPolicy.SnakeCaseLower };

    private Replay(Header header, Frame[] frames)
    {
        Header = header;
        Frames = frames;
        Roles = frames[0].Inputs.Keys.Concat(frames[0].InputIssues?.Keys.AsEnumerable() ?? [])
            .Order().ToArray();
        for (int i = 1; i < frames.Length; i++)
        {
            var (a, b) = (frames[i - 1], frames[i]);
            if (a.Status != b.Status)
                Changes.Add(new(i, b.Status, false));
            if (a.Anchored != b.Anchored)
                Changes.Add(new(i, b.Anchored ? "Head anchored" : "Head unanchored", b.Anchored));
            for (int hand = 0; hand < 2; hand++)
                if (a.HandIk[hand] != b.HandIk[hand])
                    Changes.Add(new(i, $"{(hand == 0 ? "Left" : "Right")} hand IK {(b.HandIk[hand] ? "on" : "off")}", b.HandIk[hand]));
            foreach (string role in Roles)
                if (a.Issue(role) != b.Issue(role))
                    Changes.Add(new(i, $"{role}: {b.Issue(role) ?? "ready"}".Replace('_', ' '), b.Issue(role) is null));
        }
    }

    public int IndexAt(long us)
    {
        int low = 0, high = Frames.Length;
        while (low < high)
        {
            int mid = (low + high) / 2;
            if (Frames[mid].Us <= us) low = mid + 1;
            else high = mid;
        }
        return Math.Max(0, low - 1);
    }

    public int Next(int index, bool recovery)
    {
        var candidates = Changes.Where(c => !recovery || c.Recovered);
        return (candidates.FirstOrDefault(c => c.Index > index) ?? candidates.FirstOrDefault())?.Index ?? index;
    }

    private static async Task<T> Read<T>(StreamReader reader, CancellationToken token)
    {
        var line = await reader.ReadLineAsync(token).ConfigureAwait(false);
        if (line is null) throw new EndOfStreamException("Incomplete desktop response.");
        if (line.Length > 65536) throw new InvalidDataException("Oversized desktop response.");
        return JsonSerializer.Deserialize<T>(line, Json) ?? throw new InvalidDataException("Missing response.");
    }

    internal static async Task<Replay> Parse(StreamReader reader, CancellationToken token)
    {
        Header header = await Read<Header>(reader, token);
        if (header is not
            {
                Schema: "slime-panda/desktop/1", Source: "synthetic", Frames: >= 1 and <= 12000,
                EndUs: >= 0 and <= 180000000, Summary.Positions.Length: 3, Summary.Invalidations.Length: 3
            })
            throw new InvalidDataException("Unexpected replay version, source or duration.");
        var frames = new Frame[header.Frames];
        for (int i = 0; i < frames.Length; i++)
        {
            Frame f = await Read<Frame>(reader, token);
            if ((i == 0 ? f.Us != 0 : f.Us <= frames[i - 1].Us) ||
                f is not
                {
                    Status: not null, KneeDeg.Length: 2, HandIk.Length: 2, Inputs: not null,
                    InputAgeUs: not null, Joints: not null
                } ||
                f.Joints.Values.Any(p => p is not { Length: 3 } || p.Any(v => !double.IsFinite(v))))
                throw new InvalidDataException("Invalid replay frame.");
            frames[i] = f;
        }
        if (frames[^1].Us != header.EndUs || await reader.ReadLineAsync(token) != null)
            throw new InvalidDataException("Replay length mismatch.");
        return new Replay(header, frames);
    }

    // This process is private to one load. It cannot issue commands to a running server.
    public static async Task<Replay> Load(string? path, bool feet, CancellationToken token)
    {
        var start = new ProcessStartInfo(Path.Combine(AppContext.BaseDirectory, "SlimePanda.exe"))
        {
            UseShellExecute = false,
            CreateNoWindow = true,
            RedirectStandardOutput = true,
            RedirectStandardError = true
        };
        start.ArgumentList.Add("desktop-replay");
        if (path != null)
        {
            start.ArgumentList.Add("--");
            start.ArgumentList.Add(Path.GetFullPath(path));
        }
        else if (feet) start.ArgumentList.Add("--feet");
        using var process = Process.Start(start) ?? throw new IOException("Unable to start SlimePanda.exe.");
        using var cancel = token.Register(() =>
        {
            try { if (!process.HasExited) process.Kill(); }
            catch (InvalidOperationException) { } // Raced normal exit.
            catch (System.ComponentModel.Win32Exception) { } // Closing the read end also stops writes.
        });
        var error = process.StandardError.ReadToEndAsync(token);
        try
        {
            var replay = await Parse(process.StandardOutput, token);
            await process.WaitForExitAsync(token);
            if (process.ExitCode != 0) throw new InvalidDataException("Replay did not finish.");
            return replay;
        }
        catch (EndOfStreamException) when (!token.IsCancellationRequested)
        {
            var reason = (await error).Trim();
            if (reason.Length > 0) throw new InvalidDataException(reason[..Math.Min(300, reason.Length)]);
            throw;
        }
    }
}
