using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Drawing;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Threading.Tasks;
using System.Windows.Forms;

internal static class SlicerProgram
{
    [STAThread]
    private static void Main()
    {
        Application.EnableVisualStyles();
        Application.SetCompatibleTextRenderingDefault(false);
        Application.Run(new SlicerWindow());
    }
}

internal sealed class SlicerWindow : Form
{
    private readonly TextBox file = new TextBox();
    private readonly TextBox domain = new TextBox();
    private readonly TextBox log = new TextBox();
    private readonly Label status = new Label();
    private readonly Button preview = new Button { Text = "Preview in RViz", AutoSize = true };
    private readonly Button execute = new Button { Text = "Run in simulation", AutoSize = true };
    private readonly TableLayoutPanel settings = new TableLayoutPanel();
    private readonly Dictionary<string, TextBox> fields = new Dictionary<string, TextBox>();
    private readonly List<Control> toolControls = new List<Control>();
    private bool running;

    public SlicerWindow()
    {
        Text = "RobotPainterCNC Paint Slicer";
        StartPosition = FormStartPosition.CenterScreen;
        Font = new Font("Segoe UI", 10);
        MinimumSize = new Size(790, 550);
        Size = new Size(850, 600);

        var layout = new TableLayoutPanel { Dock = DockStyle.Fill, Padding = new Padding(16), ColumnCount = 1 };
        for (int row = 0; row < 5; row++)
            layout.RowStyles.Add(new RowStyle(SizeType.AutoSize));
        layout.RowStyles.Add(new RowStyle(SizeType.Percent, 100));

        var fileRow = new TableLayoutPanel { AutoSize = true, Dock = DockStyle.Fill, ColumnCount = 4 };
        fileRow.ColumnStyles.Add(new ColumnStyle(SizeType.AutoSize));
        fileRow.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 100));
        fileRow.ColumnStyles.Add(new ColumnStyle(SizeType.AutoSize));
        fileRow.ColumnStyles.Add(new ColumnStyle(SizeType.AutoSize));
        file.AccessibleName = "Figurine STL";
        file.Dock = DockStyle.Fill;
        file.TextChanged += (sender, args) => UpdateToolControls();
        var browse = new Button { Text = "Browse STL...", AutoSize = true };
        browse.Click += (sender, args) => PickStl();
        var demo = new Button { Text = "Use cylinder demo", AutoSize = true };
        demo.Click += (sender, args) => file.Clear();
        fileRow.Controls.Add(Caption("Figurine STL"), 0, 0);
        fileRow.Controls.Add(file, 1, 0);
        fileRow.Controls.Add(browse, 2, 0);
        fileRow.Controls.Add(demo, 3, 0);
        layout.Controls.Add(fileRow, 0, 0);
        layout.Controls.Add(Caption("Leave the STL blank for the off-center cylinder demo."), 0, 1);

        settings.Dock = DockStyle.Fill;
        settings.AutoSize = true;
        settings.ColumnCount = 4;
        settings.Margin = new Padding(0, 8, 0, 4);
        settings.ColumnStyles.Add(new ColumnStyle(SizeType.AutoSize));
        settings.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 50));
        settings.ColumnStyles.Add(new ColumnStyle(SizeType.AutoSize));
        settings.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 50));
        AddField(0, 0, "Start height (mm)", "start-mm", "85");
        AddField(0, 2, "End height (mm)", "end-mm", "90");
        AddField(1, 0, "Rise per turn (mm)", "rise-mm", "5");
        AddField(1, 2, "Nozzle distance (mm)", "distance-mm", "40");
        AddField(2, 0, "Table speed (RPM)", "rpm", "3");
        AddField(2, 2, "Spray pitch (deg)", "pitch-deg", "0");
        AddField(3, 0, "Part shift X (mm)", "part-x", "0");
        AddField(3, 2, "Part shift Y (mm)", "part-y", "0");
        AddField(4, 0, "Nozzle offset X (mm)", "tool-x", "", true);
        AddField(4, 2, "Nozzle offset Y (mm)", "tool-y", "", true);
        AddField(5, 0, "Nozzle offset Z (mm)", "tool-z", "", true);
        AddField(5, 2, "Nozzle pitch at zero (deg)", "tool-pitch", "", true);
        layout.Controls.Add(settings, 0, 2);

        var commands = new FlowLayoutPanel { AutoSize = true, Dock = DockStyle.Fill, WrapContents = false };
        domain.Width = 55;
        domain.AccessibleName = "ROS domain override";
        commands.Controls.AddRange(new Control[] { preview, execute, Caption("ROS domain override"), domain });
        preview.Click += async (sender, args) => await Slice(false);
        execute.Click += async (sender, args) => await Slice(true);
        layout.Controls.Add(commands, 0, 3);
        status.AutoSize = true;
        status.Margin = new Padding(3, 8, 3, 7);
        status.Text = "Start RobotPainterCNC with the ESP32 bridge OFF and wait for RViz.";
        layout.Controls.Add(status, 0, 4);
        log.Dock = DockStyle.Fill;
        log.Multiline = true;
        log.ReadOnly = true;
        log.ScrollBars = ScrollBars.Vertical;
        log.Font = new Font("Consolas", 9);
        log.AccessibleName = "Slicer output";
        layout.Controls.Add(log, 0, 5);
        Controls.Add(layout);
        FormClosing += (sender, args) => {
            if (running && args.CloseReason == CloseReason.UserClosing)
            {
                args.Cancel = true;
                status.Text = "The slicer is still running. Wait for the result before closing.";
            }
        };
        UpdateToolControls();
    }

    private static Label Caption(string text)
    {
        return new Label { Text = text, AutoSize = true, Margin = new Padding(3, 6, 6, 3) };
    }

    private void AddField(int row, int column, string label, string name, string value, bool tool = false)
    {
        var caption = Caption(label);
        var input = new TextBox { Text = value, AccessibleName = label, Width = 105 };
        settings.Controls.Add(caption, column, row);
        settings.Controls.Add(input, column + 1, row);
        fields.Add(name, input);
        if (tool)
            toolControls.AddRange(new Control[] { caption, input });
    }

    private void UpdateToolControls()
    {
        foreach (var control in toolControls)
            control.Enabled = !String.IsNullOrWhiteSpace(file.Text);
    }

    private void PickStl()
    {
        using (var dialog = new OpenFileDialog { Filter = "STL models (*.stl)|*.stl", CheckFileExists = true })
            if (dialog.ShowDialog(this) == DialogResult.OK)
                file.Text = dialog.FileName;
    }

    private string Number(string key)
    {
        var input = fields[key];
        double value;
        if ((!Double.TryParse(input.Text, NumberStyles.Float, CultureInfo.CurrentCulture, out value)
            && !Double.TryParse(input.Text, NumberStyles.Float, CultureInfo.InvariantCulture, out value))
            || Double.IsNaN(value) || Double.IsInfinity(value))
            throw new ArgumentException("Enter a number for " + input.AccessibleName + ".");
        return value.ToString("R", CultureInfo.InvariantCulture);
    }

    private int FindDomain()
    {
        if (!String.IsNullOrWhiteSpace(domain.Text))
        {
            int value;
            if (!Int32.TryParse(domain.Text, out value) || value < 0 || value > 232)
                throw new ArgumentException("Enter a valid ROS domain from the RobotPainterCNC session log.");
            return value;
        }
        var launchers = Process.GetProcessesByName("RobotPainterCNC");
        try
        {
            if (launchers.Length == 1)
                return PainterRuntime.DomainForProcess(launchers[0].Id);
            throw new InvalidOperationException(launchers.Length == 0
                ? "Open RobotPainterCNC.exe with the ESP32 bridge OFF first."
                : "Enter the ROS domain from the launcher window you want to use.");
        }
        finally
        {
            foreach (var launcher in launchers)
                launcher.Dispose();
        }
    }

    private string[] SliceArguments(bool run)
    {
        var args = new List<string>();
        string stl = file.Text.Trim();
        if (stl.Length == 0)
            args.Add("--demo");
        else
        {
            if (!File.Exists(stl))
                throw new FileNotFoundException("Choose an existing STL file.");
            args.AddRange(new[] { "--stl", Path.GetFullPath(stl), "--tool",
                Number("tool-x"), Number("tool-y"), Number("tool-z"), Number("tool-pitch") });
        }
        foreach (string key in new[] { "start-mm", "end-mm", "rise-mm", "distance-mm", "rpm", "pitch-deg" })
            args.AddRange(new[] { "--" + key, Number(key) });
        args.AddRange(new[] { "--xy-mm", Number("part-x"), Number("part-y"),
            "--domain", FindDomain().ToString(CultureInfo.InvariantCulture) });
        if (run)
            args.Add("--execute");
        return args.ToArray();
    }

    private async Task Slice(bool run)
    {
        if (running)
            return;
        try
        {
            string[] args = SliceArguments(run);
            running = true;
            preview.Enabled = execute.Enabled = false;
            log.Clear();
            status.Text = run ? "Checking the path and running the simulated pass..." : "Checking the path for RViz...";
            int result = await Task.Run(() => RunSlicer(args));
            status.Text = result == 0
                ? (run ? "Simulation pass complete." : "Paint path sent to RViz.")
                : "The slicer stopped. See the output for details.";
        }
        catch (Exception error)
        {
            status.Text = error.Message;
            Append(error.Message);
        }
        finally
        {
            running = false;
            preview.Enabled = execute.Enabled = true;
        }
    }

    private int RunSlicer(string[] args)
    {
        string prefix = Path.Combine(Environment.GetEnvironmentVariable("USERPROFILE"),
            @"cnc-painter\.pixi\envs\default");
        string python = Path.Combine(prefix, "python.exe");
        if (!File.Exists(python))
            throw new FileNotFoundException("Run RobotPainterCNC.exe once to set up MoveIt.");
        string directory = Path.Combine(Path.GetTempPath(), "RobotPainterSlicer-" + Guid.NewGuid().ToString("N"));
        string[] scripts = { "slicer.py", "moveit_link.py", "model.py" };
        Directory.CreateDirectory(directory);
        try
        {
            var assembly = typeof(SlicerWindow).Assembly;
            foreach (string name in scripts)
                using (var source = assembly.GetManifestResourceStream(name))
                using (var destination = File.Create(Path.Combine(directory, name)))
                    source.CopyTo(destination);

            var arguments = new[] { "-B", Path.Combine(directory, "slicer.py") }.Concat(args);
            var info = new ProcessStartInfo(python, String.Join(" ", arguments.Select(PainterRuntime.Quote))) {
                UseShellExecute = false, CreateNoWindow = true, RedirectStandardError = true,
                RedirectStandardOutput = true
            };
            string library = Path.Combine(prefix, "Library");
            info.EnvironmentVariables["PATH"] = String.Join(";", prefix, Path.Combine(library, "bin"),
                Path.Combine(prefix, "Scripts"), info.EnvironmentVariables["PATH"]);
            info.EnvironmentVariables["AMENT_PREFIX_PATH"] = library;
            info.EnvironmentVariables["PYTHONUNBUFFERED"] = "1";
            using (var child = new ChildProcess(info, Append))
            {
                child.Process.WaitForExit();
                return child.Process.ExitCode;
            }
        }
        finally
        {
            foreach (string name in scripts)
                File.Delete(Path.Combine(directory, name));
            Directory.Delete(directory);
        }
    }

    private void Append(string line)
    {
        if (String.IsNullOrWhiteSpace(line) || IsDisposed || !IsHandleCreated)
            return;
        if (InvokeRequired)
        {
            try { BeginInvoke(new Action<string>(Append), line); }
            catch (InvalidOperationException) { }
            return;
        }
        log.AppendText(line + Environment.NewLine);
    }
}
