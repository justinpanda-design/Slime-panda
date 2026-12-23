using Microsoft.Win32;
using System.ComponentModel;
using System.Diagnostics;
using System.IO;
using System.Windows;
using System.Windows.Automation;
using System.Windows.Controls;
using System.Windows.Input;
using System.Windows.Threading;

namespace SlimePanda.Desktop;

public partial class MainWindow : Window
{
    private readonly DispatcherTimer timer = new() { Interval = TimeSpan.FromMilliseconds(16) };
    private readonly Stopwatch elapsed = new();
    private readonly CancellationTokenSource lifetime = new();
    private Replay? session;
    private int index;
    private long origin;
    private bool updating;

    [STAThread]
    public static int Main(string[] args)
    {
        var app = new Application();
        var window = new MainWindow();
        if (args is ["--self-test"])
        {
            window.ShowActivated = false;
            window.Loaded += async (_, _) =>
            {
                try
                {
                    await window.Verify();
                    app.Shutdown(0);
                }
                catch (Exception ex)
                {
                    Console.Error.WriteLine(ex);
                    app.Shutdown(1);
                }
            };
        }
        else window.Loaded += async (_, _) => await window.LoadSession(null, false);
        return app.Run(window);
    }

    public MainWindow()
    {
        InitializeComponent();
        timer.Tick += (_, _) => Advance();
    }

    private async Task LoadSession(string? path, bool feet)
    {
        Pause();
        Sources.IsEnabled = Transport.IsEnabled = false;
        session = null;
        Events.ItemsSource = null;
        State.Text = Anchors.Text = Knees.Text = Inputs.Text = Report.Text = Time.Text = "";
        Stage.Show(null, 0);
        Notice.Text = "Validating session and checking mock output…";
        try
        {
            var replay = await Task.Run(() => Replay.Load(path, feet, lifetime.Token));
            if (lifetime.IsCancellationRequested) return;
            session = replay;
            var s = replay.Header.Summary;
            string source = path == null ? $"{replay.Roles.Length}-board example" : Path.GetFileName(path);
            Notice.Text = $"{source}   ·   {s.Packets:N0} packets   ·   {s.AnchoredTicks:N0}/{s.Ticks:N0} ticks anchored   ·   {s.CalibrationCompletions} calibrations   ·   {s.RecorderDrops} recorder drops";
            Report.Text = $"Hip / left foot / right foot\nPoses: {string.Join(" / ", s.Positions)}\nInvalidations: {string.Join(" / ", s.Invalidations)}";
            if (!replay.Roles.Contains("left_foot") && !replay.Roles.Contains("right_foot"))
                Report.Text += "\nFeet inferred. No foot trackers published.";
            Events.ItemsSource = replay.Changes.Select(c => $"{replay.Frames[c.Index].Us / 1000,6} ms   {c.Text}").ToList();
            Position.Maximum = replay.Frames.Length - 1;
            Transport.IsEnabled = true;
            Display(0);
        }
        catch (Exception e) when (e is IOException or InvalidDataException or Win32Exception or
            System.Text.Json.JsonException or UnauthorizedAccessException or OperationCanceledException)
        {
            Notice.Text = $"Could not load replay. {e.Message}";
        }
        finally { Sources.IsEnabled = true; }
    }

    private void Display(int next)
    {
        if (session == null) return;
        index = Math.Clamp(next, 0, session.Frames.Length - 1);
        if (Events.SelectedIndex >= 0 && session.Changes[Events.SelectedIndex].Index != index)
            Events.SelectedIndex = -1;
        var f = session.Frames[index];
        updating = true;
        Position.Value = index;
        updating = false;
        Time.Text = $"{f.Us / 1000} / {session.Header.EndUs / 1000} ms";
        AutomationProperties.SetHelpText(Position, Time.Text);
        Stage.Show(f, View.SelectedIndex);
        State.Text = f.Status switch
        {
            "calibrating" => $"Calibrating {f.Progress:P0}",
            "waiting" => "Waiting for inputs",
            "moving" => "Motion during calibration",
            "lost" => "Inputs lost",
            "partial" => "Partial tracking",
            _ => "Tracking"
        };
        Knees.Text = f.Joints.Count == 0 ? "No solved pose" :
            $"Knees    Left {f.KneeDeg[0]:F1}°     Right {f.KneeDeg[1]:F1}°";
        Anchors.Text = $"Head {(f.Anchored ? "anchored" : "unanchored")}   ·   Hand IK: left {(f.HandIk[0] ? "on" : "off")}, right {(f.HandIk[1] ? "on" : "off")}";
        Inputs.Text = string.Join("\n", session.Roles.Select(role =>
        {
            string age = f.InputAgeUs.TryGetValue(role, out var us) ? $"{us / 1000.0:0.#} ms" : "—";
            string confidence = f.Inputs.TryGetValue(role, out var c) ? $"{c:P0}" : "—";
            return $"{role.Replace('_', ' '),-16}{(f.Issue(role) ?? "ready").Replace('_', ' '),-15}{age,7}{confidence,6}";
        }));
    }

    private void Pause()
    {
        timer.Stop();
        elapsed.Reset();
        Toggle.Content = "_Play";
    }

    private void Play(object sender, RoutedEventArgs e)
    {
        if (session == null || session.Frames.Length < 2) return;
        if (timer.IsEnabled) { Pause(); return; }
        if (index == session.Frames.Length - 1) Display(0);
        origin = session.Frames[index].Us;
        elapsed.Restart();
        timer.Start();
        Toggle.Content = "_Pause";
    }

    private void Advance()
    {
        if (session == null) return;
        double speed = Speed.SelectedIndex switch { 0 => .25, 1 => .5, 3 => 2, _ => 1 };
        long target = origin + (long)(elapsed.Elapsed.TotalMicroseconds * speed);
        int next = session.IndexAt(target);
        if (next != index) Display(next);
        if (target >= session.Header.EndUs) Pause();
    }

    private void SpeedChanged(object sender, SelectionChangedEventArgs e)
    {
        if (session == null || !timer.IsEnabled) return;
        origin = session.Frames[index].Us;
        elapsed.Restart();
    }
    private void ViewChanged(object sender, SelectionChangedEventArgs e)
    {
        if (session != null) Stage.Show(session.Frames[index], View.SelectedIndex);
    }
    private void Go(int next) { Pause(); Display(next); }
    private void Seek(object sender, RoutedPropertyChangedEventArgs<double> e)
    {
        if (!updating && session != null) Go((int)e.NewValue);
    }
    private void Jump(object sender, SelectionChangedEventArgs e)
    {
        if (session != null && Events.SelectedIndex >= 0)
            Go(session.Changes[Events.SelectedIndex].Index);
    }
    private void Back(object sender, RoutedEventArgs e) => Go(index - 1);
    private void Forward(object sender, RoutedEventArgs e) => Go(index + 1);
    private void Change(object sender, RoutedEventArgs e) => Go(session?.Next(index, false) ?? index);
    private void Recovery(object sender, RoutedEventArgs e) => Go(session?.Next(index, true) ?? index);
    private void KeyPressed(object sender, KeyEventArgs e)
    {
        if (Keyboard.Modifiers != ModifierKeys.Control || session == null) return;
        if (e.Key == Key.Left) Go(index - 1);
        else if (e.Key == Key.Right) Go(index + 1);
        else if (e.Key == Key.Space) Play(sender, e);
        else return;
        e.Handled = true;
    }
    private async void Six(object sender, RoutedEventArgs e) => await LoadSession(null, false);
    private async void Eight(object sender, RoutedEventArgs e) => await LoadSession(null, true);
    private async void OpenSession(object sender, RoutedEventArgs e)
    {
        Pause();
        var picker = new OpenFileDialog { Filter = "Synthetic SVN3 session|*.svr", AddToRecent = false };
        if (picker.ShowDialog(this) == true) await LoadSession(picker.FileName, false);
    }
    private void WindowClosing(object? sender, CancelEventArgs e)
    {
        Pause();
        lifetime.Cancel();
    }

    private async Task Verify()
    {
        static void Check(bool valid, string message)
        {
            if (!valid) throw new InvalidDataException(message);
        }
        var duration = Stopwatch.StartNew();
        foreach (bool feet in new[] { false, true, false })
        {
            await LoadSession(null, feet);
            var replay = session ?? throw new InvalidDataException(Notice.Text);
            Check(replay.Roles.Length == (feet ? 8 : 6), "Wrong role count");
            Check(!timer.IsEnabled && index == 0 && State.Text == "Waiting for inputs", "Initial state");
            Go(replay.IndexAt(810000));
            Check(Inputs.Text.Contains("sensor error") && replay.Frames[index].KneeDeg[0] > 89, "Missing fault or knee pose");
            int fault = index;
            Recovery(this, new RoutedEventArgs());
            Check(index > fault && replay.Changes.Any(c => c.Index == index && c.Recovered), "Recovery navigation");
            Events.SelectedIndex = replay.Changes.FindIndex(c => c.Text == "hip: stale");
            Check(Inputs.Text.Contains("stale"), "Stale transition");
            Position.Value = replay.IndexAt(1_800_000);
            Check(Knees.Text == "No solved pose", "Reset");
            Position.Value = replay.IndexAt(2_500_000);
            Check(State.Text == "Tracking" && replay.Frames[index].Anchored, "Recalibration");
            var bitmap = new System.Windows.Media.Imaging.RenderTargetBitmap((int)Stage.ActualWidth, (int)Stage.ActualHeight, 96, 96, System.Windows.Media.PixelFormats.Pbgra32);
            foreach (var view in new[] { 0, 1, 2 })
            {
                View.SelectedIndex = view;
                UpdateLayout();
                bitmap.Clear();
                bitmap.Render(Stage);
                var pixels = new int[bitmap.PixelWidth * bitmap.PixelHeight];
                bitmap.CopyPixels(pixels, bitmap.PixelWidth * 4, 0);
                Check(pixels.Count(p => p == unchecked((int)0xff91e5ac)) > 20, "Missing rendered limb");
            }
            var times = new List<double>();
            for (int i = 0; i < replay.Frames.Length; i++)
            {
                long before = Stopwatch.GetTimestamp();
                Go(i);
                UpdateLayout();
                bitmap.Clear();
                bitmap.Render(Stage);
                times.Add(Stopwatch.GetElapsedTime(before).TotalMilliseconds);
            }
            times.Sort();
            Console.WriteLine($"{replay.Roles.Length} roles: {times.Count} snapshots, offscreen median {times[(times.Count - 1) / 2]:F3} ms, p95 {times[(int)Math.Ceiling(.95 * times.Count) - 1]:F3} ms, max {times[^1]:F3} ms.");
            Go(replay.Frames.Length);
            Play(this, new RoutedEventArgs());
            Check(index == 0 && timer.IsEnabled, "Restart playback");
            Pause();
        }
        using var invalid = new StreamReader(new MemoryStream("{}\n"u8.ToArray()));
        try
        {
            await Replay.Parse(invalid, default);
            throw new InvalidOperationException("Invalid protocol accepted");
        }
        catch (InvalidDataException) { }
        Console.WriteLine($"Desktop self-test passed in {duration.Elapsed.TotalMilliseconds:F1} ms.");
    }
}
