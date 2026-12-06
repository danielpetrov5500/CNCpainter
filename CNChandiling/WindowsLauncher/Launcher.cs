using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Drawing;
using System.IO;
using System.IO.Ports;
using System.Linq;
using System.Management;
using System.Runtime.InteropServices;
using System.Text.RegularExpressions;
using System.Threading.Tasks;
using System.Windows.Forms;

internal static class Program
{
    [STAThread]
    private static int Main(string[] args)
    {
        string root = AppDomain.CurrentDomain.BaseDirectory;
        if (args.Length == 2 && args[0] == "--check")
        {
            try
            {
                var logLock = new object();
                var runtime = new PainterRuntime(root, line => {
                    if (line != null)
                        lock (logLock) File.AppendAllText(args[1], line + Environment.NewLine);
                });
                runtime.CheckWorkspace();
                return runtime.HasMoveIt() ? 0 : 1;
            }
            catch (Exception error)
            {
                File.AppendAllText(args[1], error + Environment.NewLine);
                return 1;
            }
        }
        Application.EnableVisualStyles();
        Application.SetCompatibleTextRenderingDefault(false);
        Application.Run(new PainterWindow(root));
        return 0;
    }
}

internal sealed class PainterRuntime
{
    private readonly string launcher;
    private readonly string manifest;
    private readonly string prefix;
    private readonly string rosDomain;
    private readonly Action<string> log;
    private string pixi;
    private string directPython;

    private const string Probe = "from ament_index_python.packages import get_package_prefix as p; " +
        "from ros2launch import api; from control_msgs.action import FollowJointTrajectory; " +
        "[p(n) for n in ('moveit_ros_move_group','rviz2','controller_manager'," +
        "'joint_trajectory_controller','joint_state_broadcaster','robot_state_publisher')]; print('MoveIt is ready')";

    public PainterRuntime(string root, Action<string> log)
    {
        launcher = Path.Combine(root, "CNChandiling", "WindowsLauncher");
        var home = Environment.GetEnvironmentVariable("USERPROFILE");
        var environment = Path.Combine(home, "cnc-painter");
        manifest = Path.Combine(environment, "pixi.toml");
        prefix = Path.Combine(environment, ".pixi", "envs", "default");
        rosDomain = DomainForProcess(Process.GetCurrentProcess().Id).ToString();
        this.log = log;
        pixi = FindPixi();
    }

    public void CheckWorkspace()
    {
        if (!File.Exists(Path.Combine(launcher, "painter_session.py")))
            throw new FileNotFoundException("Keep RobotPainterCNC.exe in the RobotPainterCNC folder beside CNChandiling.");
    }

    private static string FindPixi()
    {
        var home = Environment.GetEnvironmentVariable("USERPROFILE");
        var local = Environment.GetEnvironmentVariable("LOCALAPPDATA");
        var candidates = new[] {
            Path.Combine(local, "pixi", "bin", "pixi.exe"),
            Path.Combine(home, ".pixi", "bin", "pixi.exe"),
            Path.Combine(local, "Microsoft", "WinGet", "Links", "pixi.exe"),
            Path.Combine(Environment.GetFolderPath(Environment.SpecialFolder.ProgramFiles), "Pixi", "bin", "pixi.exe")
        };
        return candidates.Concat((Environment.GetEnvironmentVariable("PATH") ?? "")
            .Split(';').Where(path => !String.IsNullOrWhiteSpace(path))
            .Select(path => Path.Combine(path.Trim().Trim('"'), "pixi.exe")))
            .FirstOrDefault(File.Exists);
    }

    private void EnsurePixi()
    {
        if (pixi != null)
            return;
        log("Installing Pixi with Windows Package Manager...");
        RunRequired(Info("winget.exe", "install", "--id", "prefix-dev.pixi", "--exact",
            "--accept-package-agreements", "--accept-source-agreements"), "Pixi installation");
        pixi = FindPixi();
        if (pixi == null)
            throw new InvalidOperationException("Pixi was installed but Windows hasn't exposed it yet. Reopen RobotPainterCNC.");
    }

    public bool HasMoveIt()
    {
        log("Checking ROS environment at " + prefix);
        directPython = null;
        if (pixi != null && File.Exists(manifest) && File.Exists(Path.Combine(prefix, "python.exe"))
            && Run(PixiPython("-B", "-c", Probe), 30000) == 0)
            return true;

        foreach (var directory in new[] { prefix, Environment.GetEnvironmentVariable("CONDA_PREFIX") })
        {
            if (String.IsNullOrEmpty(directory))
                continue;
            var python = Path.Combine(directory, "python.exe");
            if (File.Exists(python) && Run(DirectPython(python, "-B", "-c", Probe), 30000) == 0)
            {
                directPython = python;
                return true;
            }
        }
        return false;
    }

    public void EnsureMoveIt()
    {
        log("Checking for MoveIt, RViz and the ROS controllers...");
        if (HasMoveIt())
            return;

        EnsurePixi();
        Directory.CreateDirectory(Path.GetDirectoryName(manifest));
        bool newEnvironment = !File.Exists(manifest);
        if (newEnvironment)
            File.Copy(Path.Combine(launcher, "pixi.toml"), manifest);

        log("Installing MoveIt and its ROS dependencies. The first setup can take several minutes.");
        if (newEnvironment)
            RunRequired(Info(pixi, "install", "--manifest-path", manifest), "MoveIt installation");
        else
            RunRequired(Info(pixi, "add", "--manifest-path", manifest, "ros-humble-desktop",
                "ros-humble-moveit", "ros-humble-ros2-control", "ros-humble-ros2-controllers"),
                "MoveIt installation");
        if (!HasMoveIt())
            throw new InvalidOperationException("The installed MoveIt environment failed its startup check. See the log.");
    }

    public void EnsureSerial()
    {
        if (Run(Python("-B", "-c", "import importlib.util; raise SystemExit(importlib.util.find_spec('serial') is None)"),
            30000) == 0)
            return;
        if (directPython != null && !String.Equals(directPython, Path.Combine(prefix, "python.exe"),
            StringComparison.OrdinalIgnoreCase))
            throw new InvalidOperationException("Install pyserial in the active ROS environment, then switch the bridge on again.");
        EnsurePixi();
        log("Installing pyserial for the ESP32 bridge...");
        RunRequired(Info(pixi, "add", "--manifest-path", manifest, "pyserial"), "pyserial installation");
        if (Run(Python("-B", "-c", "import serial"), 30000) != 0)
            throw new InvalidOperationException("Pyserial is unavailable in the MoveIt environment.");
    }

    public ProcessStartInfo Session(string port, bool useMicroRos)
    {
        var script = Path.Combine(launcher, "painter_session.py");
        log("ROS domain " + (useMicroRos ? "18" : rosDomain));
        if (useMicroRos)
            return SessionEnvironment(Python("-B", script, "bridge_microros", port), true);
        return SessionEnvironment(port == null ? Python("-B", script, "simulate") : Python("-B", script, "hardware", port));
    }

    /// MoveIt and RViz on their own: beside a running micro-ROS bridge, or as a simulation.
    public ProcessStartInfo MoveItSession(bool besideBridge)
    {
        var script = Path.Combine(launcher, "painter_session.py");
        return besideBridge ? SessionEnvironment(Python("-B", script, "moveit_microros"), true)
            : SessionEnvironment(Python("-B", script, "simulate"));
    }

    public PulseClient OpenPulseClient(string mode = "pulse_microros")
    {
        var info = SessionEnvironment(Python("-B", Path.Combine(launcher, "painter_session.py"), mode), true);
        info.RedirectStandardInput = true;
        return new PulseClient(info, log);
    }

    /// The cylinder painting job. It is told "go" and "stop" on its standard input.
    public ProcessStartInfo PaintCylinder(int diameterMm, int heightMm)
    {
        var info = SessionEnvironment(Python("-B", Path.Combine(launcher, "painter_session.py"), "paint_cylinder",
            diameterMm.ToString(System.Globalization.CultureInfo.InvariantCulture),
            heightMm.ToString(System.Globalization.CultureInfo.InvariantCulture)), true);
        info.RedirectStandardInput = true;
        return info;
    }

    public int Turntable(bool start, bool useMicroRos)
    {
        return Run(SessionEnvironment(Python("-B", Path.Combine(launcher, "painter_session.py"),
            start ? "turntable_start" : "turntable_stop"), useMicroRos), 30000);
    }

    public string ReferenceZero(bool useMicroRos)
    {
        const string prefix = "Go to zero: ";
        string message = null;
        int code = Run(SessionEnvironment(Python("-B", Path.Combine(launcher, "painter_session.py"), "reference"), useMicroRos),
            45000, line => {
                log(line);
                if (line != null && line.StartsWith(prefix, StringComparison.Ordinal))
                    message = line.Substring(prefix.Length);
            });
        return message ?? (code == -1 ? "Go to zero timed out." : "Go to zero returned no result. See the session log.");
    }

    private ProcessStartInfo SessionEnvironment(ProcessStartInfo info, bool useMicroRos = false)
    {
        info.EnvironmentVariables["ROS_DOMAIN_ID"] = useMicroRos ? "18" : rosDomain;
        info.EnvironmentVariables["ROS_LOCALHOST_ONLY"] = "1";
        return info;
    }

    private ProcessStartInfo Python(params string[] args)
    {
        return directPython == null ? PixiPython(args) : DirectPython(directPython, args);
    }

    private ProcessStartInfo PixiPython(params string[] args)
    {
        return Info(pixi, new[] { "run", "--manifest-path", manifest, "--no-install", "--frozen", "python" }
            .Concat(args).ToArray());
    }

    private ProcessStartInfo DirectPython(string python, params string[] args)
    {
        var info = Info(python, args);
        string directory = Path.GetDirectoryName(python);
        string library = Path.Combine(directory, "Library");
        info.EnvironmentVariables["PATH"] = String.Join(";", directory, Path.Combine(directory, "Scripts"),
            Path.Combine(library, "bin"), Path.Combine(library, "usr", "bin"), info.EnvironmentVariables["PATH"]);
        info.EnvironmentVariables["CONDA_PREFIX"] = directory;
        info.EnvironmentVariables["AMENT_PREFIX_PATH"] = library;
        info.EnvironmentVariables["AMENT_PYTHON_EXECUTABLE"] = python;
        info.EnvironmentVariables["QT_PLUGIN_PATH"] = Path.Combine(library, "plugins");
        info.EnvironmentVariables["ROS_OS_OVERRIDE"] = "conda:win64";
        info.EnvironmentVariables["ROS_ETC_DIR"] = Path.Combine(library, "etc", "ros");
        info.EnvironmentVariables.Remove("PYTHONHOME");
        return info;
    }

    private static ProcessStartInfo Info(string exe, params string[] args)
    {
        var info = new ProcessStartInfo(exe, String.Join(" ", args.Select(Quote)))
        {
            UseShellExecute = false, CreateNoWindow = true,
            RedirectStandardOutput = true, RedirectStandardError = true
        };
        info.EnvironmentVariables["PYTHONUNBUFFERED"] = "1";
        return info;
    }

    internal static int DomainForProcess(int processId)
    {
        return 20 + processId % 81;
    }

    internal static string Quote(string value)
    {
        // Windows doubles backslashes immediately before a quote or the closing quote.
        return "\"" + Regex.Replace(value, @"(\\*)""", "$1$1\\\"").TrimEnd('\\')
            + new string('\\', 2 * (value.Length - value.TrimEnd('\\').Length)) + "\"";
    }

    private int Run(ProcessStartInfo info, int timeout, Action<string> output = null)
    {
        using (var child = new ChildProcess(info, output ?? log))
        {
            if (!child.Process.WaitForExit(timeout))
            {
                log("The command timed out.");
                return -1;
            }
            child.Process.WaitForExit();
            return child.Process.ExitCode;
        }
    }

    private void RunRequired(ProcessStartInfo info, string action)
    {
        int code = Run(info, -1);
        if (code != 0)
            throw new InvalidOperationException(action + " failed (exit " + code + "). See the log.");
    }
}

internal sealed class PainterWindow : Form
{
    private readonly PainterRuntime runtime;
    private readonly CheckBox bridgeSwitch = new CheckBox();
    private readonly CheckBox microRos = new CheckBox { Text = "micro-ROS (USB)", AutoSize = true, Checked = true };
    private readonly ComboBox ports = new ComboBox();
    private readonly Button refresh = new Button();
    private readonly Button reference = new Button();
    private readonly Button moveItButton = new Button();
    private readonly Button turntable = new Button();
    private bool turntableOn;
    private readonly Button wristLevel = new Button();
    private readonly Button paint = new Button();
    private readonly Button pulseFinder = new Button();
    private readonly Label status = new Label();
    private readonly TextBox output = new TextBox();
    private readonly string logFile;
    private ChildProcess session;
    private PulseClient commands;
    private ChildProcess painting;
    private ChildProcess moveIt;
    private bool moveItBesideBridge;
    private bool hardware;
    private bool busy;
    private bool updatingSwitch;

    public PainterWindow(string root)
    {
        Text = "RobotPainterCNC";
        StartPosition = FormStartPosition.CenterScreen;
        Size = new Size(960, 465);
        MinimumSize = new Size(900, 385);
        Font = new Font("Segoe UI", 10);
        logFile = Path.Combine(root, "RobotPainterCNC.log");
        try
        {
            // Keep the last session's log: a problem is often reported after a restart.
            if (File.Exists(logFile))
                File.Copy(logFile, Path.Combine(root, "RobotPainterCNC.previous.log"), true);
            File.WriteAllText(logFile, "");
        }
        catch (IOException) { }
        catch (UnauthorizedAccessException) { }
        runtime = new PainterRuntime(root, Log);

        var layout = new TableLayoutPanel { Dock = DockStyle.Fill, Padding = new Padding(16), RowCount = 4, ColumnCount = 1 };
        layout.RowStyles.Add(new RowStyle(SizeType.AutoSize));
        layout.RowStyles.Add(new RowStyle(SizeType.AutoSize));
        layout.RowStyles.Add(new RowStyle(SizeType.AutoSize));
        layout.RowStyles.Add(new RowStyle(SizeType.Percent, 100));
        var controls = new FlowLayoutPanel { AutoSize = true, WrapContents = false, Dock = DockStyle.Fill };
        bridgeSwitch.Appearance = Appearance.Button;
        bridgeSwitch.TextAlign = ContentAlignment.MiddleCenter;
        bridgeSwitch.Size = new Size(130, 34);
        bridgeSwitch.CheckedChanged += async (sender, args) => {
            if (!updatingSwitch)
                await SwitchMode(bridgeSwitch.Checked);
        };
        var label = new Label { Text = "ESP32 port", AutoSize = true, Margin = new Padding(12, 10, 4, 0) };
        ports.DropDownStyle = ComboBoxStyle.DropDownList;
        ports.Width = 250;
        ports.Margin = new Padding(3, 6, 3, 3);
        ports.DropDown += (sender, args) => RefreshPorts();
        ports.SelectedIndexChanged += (sender, args) => UpdateControls();
        refresh.Text = "Refresh";
        refresh.Size = new Size(78, 34);
        refresh.Click += (sender, args) => RefreshPorts();
        reference.Text = "Go to zero";
        reference.Size = new Size(122, 34);
        reference.Click += async (sender, args) => await ReferenceZero();
        moveItButton.Size = new Size(122, 34);
        moveItButton.Click += (sender, args) => ToggleMoveIt();
        controls.Controls.AddRange(new Control[] { bridgeSwitch, label, ports, refresh, reference, moveItButton });
        microRos.CheckedChanged += (sender, args) => UpdateControls();
        microRos.Margin = new Padding(3, 10, 3, 3);
        status.AutoSize = true;
        status.Margin = new Padding(3, 10, 3, 3);
        var caption = new Label { Text = "Session log", AutoSize = true, Margin = new Padding(3, 8, 3, 3) };
        output.Dock = DockStyle.Fill;
        output.Multiline = true;
        output.ScrollBars = ScrollBars.Vertical;
        output.ReadOnly = true;
        output.Font = new Font("Consolas", 9);
        layout.Controls.Add(controls, 0, 0);
        turntable.AutoSize = true;
        turntable.Click += async (sender, args) => await ToggleTurntable();
        pulseFinder.Text = "Find zero pulse";
        pulseFinder.AutoSize = true;
        pulseFinder.Click += (sender, args) => {
            using (var client = runtime.OpenPulseClient())
            using (var dialog = new PulseFinderDialog(
                (servo, pulseUs, durationMs) => Task.Run(() => client.Send(servo, pulseUs, durationMs))))
                dialog.ShowDialog(this);
            status.Text = "The pulse test released the servos. Use Go to zero before moving the arm.";
        };
        wristLevel.Text = "Level wrist";
        wristLevel.AutoSize = true;
        wristLevel.Click += (sender, args) => {
            using (var client = runtime.OpenPulseClient("trim_microros"))
            using (var dialog = new WristLevelDialog(word => Task.Run(() => client.SendLine(word))))
                dialog.ShowDialog(this);
        };
        // The painting jobs. Insert STL is a placeholder until it is implemented.
        var paintMenu = new ContextMenuStrip();
        paintMenu.Items.Add("Insert STL");
        paintMenu.Items.Add("Cylinder example").Click += (sender, args) => StartCylinder();
        paint.AutoSize = true;
        paint.Click += (sender, args) => {
            if (painting != null)
                StopPainting("stop");
            else
                paintMenu.Show(paint, new Point(0, paint.Height));
        };
        var statusRow = new TableLayoutPanel { Dock = DockStyle.Fill, AutoSize = true, ColumnCount = 6 };
        statusRow.ColumnStyles.Add(new ColumnStyle(SizeType.AutoSize));
        statusRow.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 100));
        statusRow.ColumnStyles.Add(new ColumnStyle(SizeType.AutoSize));
        statusRow.ColumnStyles.Add(new ColumnStyle(SizeType.AutoSize));
        statusRow.ColumnStyles.Add(new ColumnStyle(SizeType.AutoSize));
        statusRow.ColumnStyles.Add(new ColumnStyle(SizeType.AutoSize));
        statusRow.Controls.Add(microRos, 0, 0);
        statusRow.Controls.Add(status, 1, 0);
        statusRow.Controls.Add(pulseFinder, 2, 0);
        statusRow.Controls.Add(wristLevel, 3, 0);
        statusRow.Controls.Add(turntable, 4, 0);
        statusRow.Controls.Add(paint, 5, 0);
        layout.Controls.Add(statusRow, 0, 1);
        layout.Controls.Add(caption, 0, 2);
        layout.Controls.Add(output, 0, 3);
        Controls.Add(layout);
        FormClosed += (sender, args) => { StopMoveIt(); StopSession(); };
        Shown += async (sender, args) => {
            RefreshPorts();
            await Initialize();
        };
        UpdateControls();
    }

    private void Log(string line)
    {
        if (String.IsNullOrWhiteSpace(line) || IsDisposed || !IsHandleCreated)
            return;
        if (InvokeRequired)
        {
            try { BeginInvoke(new Action<string>(Log), line); }
            catch (InvalidOperationException) { }
            return;
        }
        try { File.AppendAllText(logFile, DateTime.Now.ToString("HH:mm:ss.fff ") + line + Environment.NewLine); }
        catch (IOException) { }
        catch (UnauthorizedAccessException) { }
        if (output.TextLength > 100000)
            output.Text = output.Text.Substring(output.TextLength - 75000);
        output.AppendText(line + Environment.NewLine);
    }

    private string SelectedPort { get { return (ports.SelectedItem as PortOption ?? PortOption.Empty).Name; } }

    private void RefreshPorts()
    {
        string selection = SelectedPort;
        var names = new Dictionary<string, string>(StringComparer.OrdinalIgnoreCase);
        try
        {
            using (var search = new ManagementObjectSearcher(
                "SELECT Name FROM Win32_PnPEntity WHERE Name LIKE '%(COM%'"))
            using (var devices = search.Get())
            {
                foreach (var device in devices)
                {
                    string name = device["Name"] as string ?? "";
                    var match = Regex.Match(name, @"\((COM\d+)\)$", RegexOptions.IgnoreCase);
                    if (match.Success)
                        names[match.Groups[1].Value] = name;
                }
            }
        }
        catch (ManagementException) { }
        catch (UnauthorizedAccessException) { }
        catch (COMException) { }

        var available = SerialPort.GetPortNames().Distinct(StringComparer.OrdinalIgnoreCase)
            .OrderBy(name => name.Length).ThenBy(name => name).ToArray();
        ports.BeginUpdate();
        ports.Items.Clear();
        foreach (string port in available)
            ports.Items.Add(new PortOption(port, names.ContainsKey(port) ? names[port] : port));
        if (available.Length == 0)
            ports.Items.Add(PortOption.Empty);
        int index = Array.FindIndex(available, port => String.Equals(port, selection, StringComparison.OrdinalIgnoreCase));
        ports.SelectedIndex = index < 0 ? 0 : index;
        ports.EndUpdate();
        UpdateControls();
    }

    private void UpdateControls()
    {
        updatingSwitch = true;
        bridgeSwitch.Checked = hardware;
        bridgeSwitch.Text = hardware ? "ESP32 bridge ON" : "ESP32 bridge OFF";
        bridgeSwitch.Enabled = !busy && (hardware || SelectedPort != null);
        moveItButton.Text = moveIt != null ? "Stop MoveIt" : "Start MoveIt";
        // The legacy serial session starts MoveIt together with its bridge.
        moveItButton.Enabled = !busy && (moveIt != null || !hardware || microRos.Checked);
        microRos.Enabled = !busy && !hardware;
        ports.Enabled = !busy && !hardware;
        refresh.Enabled = ports.Enabled;
        reference.Enabled = !busy && hardware && session != null;
        wristLevel.Enabled = reference.Enabled && microRos.Checked;
        turntable.Enabled = reference.Enabled;
        turntable.Text = turntableOn ? "Stop turntable" : "Turntable 3 RPM";
        paint.Text = painting != null ? "Stop painting" : "Paint \u25be";
        pulseFinder.Enabled = reference.Enabled && microRos.Checked;
        updatingSwitch = false;
    }

    private async Task Initialize()
    {
        busy = true;
        status.Text = "Checking the MoveIt installation...";
        UpdateControls();
        try
        {
            await Task.Run(() => { runtime.CheckWorkspace(); runtime.EnsureMoveIt(); });
            status.Text = "Ready. Switch the ESP32 bridge on, or start MoveIt alone for a simulation.";
        }
        catch (Exception error)
        {
            status.Text = error.Message;
            Log(error.ToString());
        }
        finally
        {
            busy = false;
            if (!IsDisposed)
                UpdateControls();
        }
    }

    private async Task SwitchMode(bool enable)
    {
        if (busy || enable == hardware)
            return;
        bool useMicroRos = enable && microRos.Checked;
        string port = enable ? SelectedPort : null;
        if (enable && port == null)
        {
            UpdateControls();
            return;
        }
        busy = true;
        status.Text = enable ? "Preparing the ESP32 bridge…" : "Stopping the ESP32 bridge…";
        UpdateControls();
        try
        {
            if (enable)
                await Task.Run(() => runtime.EnsureSerial());
            if (IsDisposed)
                return;
            // MoveIt belongs to one mode: a simulation cannot stay beside the bridge, or the other way round.
            StopMoveIt();
            if (enable)
            {
                StartSession(port, useMicroRos);
            }
            else
            {
                StopSession();
                status.Text = "ESP32 bridge off.";
                Log("Stopped the ESP32 bridge");
            }
        }
        catch (Exception error)
        {
            status.Text = error.Message;
            Log(error.ToString());
        }
        finally
        {
            busy = false;
            if (!IsDisposed)
                UpdateControls();
        }
    }

    private void StartSession(string port, bool useMicroRos = false)
    {
        StopSession();
        var child = new ChildProcess(runtime.Session(port, useMicroRos), Log);
        session = child;
        hardware = true;
        if (useMicroRos)
        {
            try { commands = runtime.OpenPulseClient("trigger_microros"); }
            catch (Exception error) { Log(error.ToString()); }
        }
        string connection = useMicroRos ? "micro-ROS on " + port : port;
        status.Text = useMicroRos ? connection + ". Use Go to zero, then Start MoveIt."
            : connection + " hardware mode. Use Go to zero before executing a plan.";
        Log(useMicroRos ? "Starting the ESP32 bridge via " + connection : "Starting MoveIt and the ESP32 bridge via " + connection);
        child.Process.Exited += (sender, args) => {
            if (IsDisposed || !IsHandleCreated)
                return;
            try
            {
                BeginInvoke(new Action(() => {
                    if (session != child)
                        return;
                    int code = child.Process.ExitCode;
                    StopSession();
                    if (moveItBesideBridge)
                        StopMoveIt();
                    status.Text = "ESP32 bridge ended (exit " + code + "). See the session log.";
                    UpdateControls();
                }));
            }
            catch (InvalidOperationException) { }
        };
        child.Process.EnableRaisingEvents = true;
    }

    private void StopSession()
    {
        var previous = session;
        session = null;
        hardware = false;
        // Without the bridge the ESP32 stops the turntable by itself after a few seconds.
        turntableOn = false;
        StopPainting(null);
        if (commands != null)
            commands.Dispose();
        commands = null;
        if (previous != null)
            previous.Dispose();
    }

    private void ToggleMoveIt()
    {
        if (moveIt != null)
        {
            StopMoveIt();
            status.Text = "MoveIt stopped.";
            Log("Stopped MoveIt");
            UpdateControls();
            return;
        }
        try
        {
            bool besideBridge = hardware;
            var child = new ChildProcess(runtime.MoveItSession(besideBridge), Log);
            moveIt = child;
            moveItBesideBridge = besideBridge;
            status.Text = besideBridge ? "MoveIt is starting beside the ESP32 bridge. Use Go to zero before executing a plan."
                : "MoveIt is starting in simulation. Plan & Execute runs without an ESP32.";
            Log(besideBridge ? "Starting MoveIt and RViz beside the ESP32 bridge" : "Starting MoveIt and RViz in simulation");
            child.Process.Exited += (sender, args) => {
                if (IsDisposed || !IsHandleCreated)
                    return;
                try
                {
                    BeginInvoke(new Action(() => {
                        if (moveIt != child)
                            return;
                        int code = child.Process.ExitCode;
                        StopMoveIt();
                        status.Text = "MoveIt ended (exit " + code + "). See the session log.";
                        UpdateControls();
                    }));
                }
                catch (InvalidOperationException) { }
            };
            child.Process.EnableRaisingEvents = true;
        }
        catch (Exception error)
        {
            status.Text = error.Message;
            Log(error.ToString());
        }
        UpdateControls();
    }

    private void StopMoveIt()
    {
        var previous = moveIt;
        moveIt = null;
        if (previous != null)
            previous.Dispose();
    }

    private void StartCylinder()
    {
        if (!hardware || moveIt == null || !moveItBesideBridge)
        {
            status.Text = "Painting needs the ESP32 bridge and MoveIt: switch the bridge on, use Go to zero, then Start MoveIt.";
            return;
        }
        int diameter, height;
        using (var dialog = new CylinderDialog())
        {
            if (dialog.ShowDialog(this) != DialogResult.OK)
                return;
            diameter = dialog.DiameterMm;
            height = dialog.HeightMm;
        }
        try
        {
            ChildProcess child = null;
            child = new ChildProcess(runtime.PaintCylinder(diameter, height), line => PaintOutput(child, line));
            painting = child;
            status.Text = "Preparing to paint a " + diameter + " \u00d7 " + height + " mm cylinder\u2026";
            Log("Cylinder example: diameter " + diameter + " mm, height " + height + " mm");
        }
        catch (Exception error)
        {
            status.Text = error.Message;
            Log(error.ToString());
        }
        UpdateControls();
    }

    /// A line from the painting job, or null when it has ended. Called on a worker thread.
    private void PaintOutput(ChildProcess child, string line)
    {
        if (IsDisposed || !IsHandleCreated)
            return;
        try
        {
            BeginInvoke(new Action(() => {
                if (child == null || painting != child)
                    return;
                if (line == null)
                {
                    if (child.Process.HasExited)
                        StopPainting(null);
                    UpdateControls();
                }
                else if (line.StartsWith("PAINT_READY ", StringComparison.Ordinal))
                {
                    string text = line.Substring("PAINT_READY ".Length);
                    Log(text);
                    status.Text = "Waiting for the cylinder to be placed.";
                    bool go = MessageBox.Show(this, text + "\r\n\r\nPress OK when the cylinder is in place and the airbrush is ready.",
                        "Cylinder example", MessageBoxButtons.OKCancel, MessageBoxIcon.Information) == DialogResult.OK;
                    if (painting != child)
                        return;
                    if (go)
                    {
                        child.Process.StandardInput.WriteLine("go");
                        status.Text = "Painting the cylinder. The Paint button stops it.";
                    }
                    else
                        StopPainting("stop");
                }
                else if (line.StartsWith("PAINT_DONE ", StringComparison.Ordinal) || line.StartsWith("PAINT_FAILED ", StringComparison.Ordinal))
                {
                    string text = line.Substring(line.IndexOf(' ') + 1);
                    Log(text);
                    status.Text = text;
                }
                else
                    Log(line);
            }));
        }
        catch (InvalidOperationException) { }
    }

    /// Ends the painting job. With a word, the job is asked to stop tidily and ends by itself.
    private void StopPainting(string word)
    {
        var job = painting;
        if (job == null)
            return;
        if (word != null && !job.Process.HasExited)
        {
            try
            {
                job.Process.StandardInput.WriteLine(word);
                status.Text = "Stopping the painting\u2026";
                return;
            }
            catch (IOException) { }
            catch (InvalidOperationException) { }
        }
        painting = null;
        job.Dispose();
        if (!IsDisposed)
            UpdateControls();
    }

    private async Task ToggleTurntable()
    {
        bool start = !turntableOn;
        busy = true;
        status.Text = start ? "Starting the turntable…" : "Stopping the turntable…";
        UpdateControls();
        try
        {
            bool useMicroRos = microRos.Checked;
            var client = commands;
            if (client != null)
            {
                // Throws with the bridge's reason when the command is refused.
                await Task.Run(() => client.SendLine(start ? "turntable_start" : "turntable_stop"));
                turntableOn = start;
                if (hardware)
                    status.Text = start ? "Turntable turning clockwise at 3 RPM." : "Turntable stopped.";
                return;
            }
            int code = await Task.Run(() => runtime.Turntable(start, useMicroRos));
            if (code == 0)
                turntableOn = start;
            if (hardware)
                status.Text = code != 0 ? "The turntable command failed. See the session log."
                    : start ? "Turntable turning clockwise at 3 RPM." : "Turntable stopped.";
        }
        catch (Exception error)
        {
            status.Text = error.Message;
            Log(error.ToString());
        }
        finally
        {
            busy = false;
            if (!IsDisposed)
                UpdateControls();
        }
    }

    private async Task ReferenceZero()
    {
        if (MessageBox.Show(this, "The arm will drive to its zero position. After an ESP32 restart the servos get there at full speed, " +
            "so keep clear of the arm. The wrist and table count from where they are now.", "Go to zero",
            MessageBoxButtons.OKCancel, MessageBoxIcon.Warning) != DialogResult.OK)
            return;
        busy = true;
        UpdateControls();
        try
        {
            bool useMicroRos = microRos.Checked;
            string message = await Task.Run(() => runtime.ReferenceZero(useMicroRos));
            if (hardware)
                status.Text = message;
        }
        catch (Exception error)
        {
            status.Text = error.Message;
            Log(error.ToString());
        }
        finally
        {
            busy = false;
            if (!IsDisposed)
                UpdateControls();
        }
    }

    private sealed class PortOption
    {
        public static readonly PortOption Empty = new PortOption(null, "No COM ports detected");
        public readonly string Name;
        private readonly string caption;
        public PortOption(string name, string caption) { Name = name; this.caption = caption; }
        public override string ToString() { return caption; }
    }
}

/// Asks for the size of the cylinder to paint.
internal sealed class CylinderDialog : Form
{
    private readonly NumericUpDown diameter = new NumericUpDown { Minimum = 5, Maximum = 240, Value = 60, Width = 90 };
    private readonly NumericUpDown height = new NumericUpDown { Minimum = 5, Maximum = 300, Value = 100, Width = 90 };

    public int DiameterMm { get { return (int)diameter.Value; } }
    public int HeightMm { get { return (int)height.Value; } }

    public CylinderDialog()
    {
        Text = "Cylinder example";
        FormBorderStyle = FormBorderStyle.FixedDialog;
        MaximizeBox = false;
        MinimizeBox = false;
        ShowInTaskbar = false;
        StartPosition = FormStartPosition.CenterParent;
        ClientSize = new Size(470, 250);
        Font = new Font("Segoe UI", 10);
        var layout = new TableLayoutPanel { Dock = DockStyle.Fill, Padding = new Padding(14), RowCount = 4, ColumnCount = 2 };
        layout.ColumnStyles.Add(new ColumnStyle(SizeType.AutoSize));
        layout.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 100));
        layout.RowStyles.Add(new RowStyle(SizeType.Percent, 100));
        layout.RowStyles.Add(new RowStyle(SizeType.AutoSize));
        layout.RowStyles.Add(new RowStyle(SizeType.AutoSize));
        layout.RowStyles.Add(new RowStyle(SizeType.AutoSize));
        var text = new Label {
            Dock = DockStyle.Fill,
            Text = "Paints the side of a cylinder standing on the centre of the turntable. The table turns it " +
                "while the airbrush moves down its side, 40 mm away.\r\n\r\n" +
                "The arm moves to the start first. Put the cylinder on the turntable only when you are asked to."
        };
        layout.Controls.Add(text, 0, 0);
        layout.SetColumnSpan(text, 2);
        layout.Controls.Add(new Label { Text = "Diameter (mm)", AutoSize = true, Margin = new Padding(3, 6, 12, 3) }, 0, 1);
        layout.Controls.Add(diameter, 1, 1);
        layout.Controls.Add(new Label { Text = "Height (mm)", AutoSize = true, Margin = new Padding(3, 6, 12, 3) }, 0, 2);
        layout.Controls.Add(height, 1, 2);
        var buttons = new FlowLayoutPanel { AutoSize = true, FlowDirection = FlowDirection.RightToLeft, Dock = DockStyle.Fill };
        var cancel = new Button { Text = "Cancel", DialogResult = DialogResult.Cancel, Size = new Size(96, 34) };
        var start = new Button { Text = "Start", DialogResult = DialogResult.OK, Size = new Size(96, 34) };
        buttons.Controls.Add(cancel);
        buttons.Controls.Add(start);
        layout.Controls.Add(buttons, 0, 3);
        layout.SetColumnSpan(buttons, 2);
        Controls.Add(layout);
        AcceptButton = start;
        CancelButton = cancel;
    }
}

/// Turns the wrist in small amounts until the airbrush is level, and saves that level.
internal sealed class WristLevelDialog : Form
{
    public WristLevelDialog(Func<string, Task<string>> send)
    {
        Text = "Level the wrist";
        FormBorderStyle = FormBorderStyle.FixedDialog;
        MaximizeBox = false;
        MinimizeBox = false;
        ShowInTaskbar = false;
        StartPosition = FormStartPosition.CenterParent;
        ClientSize = new Size(540, 330);
        Font = new Font("Segoe UI", 10);
        var layout = new TableLayoutPanel { Dock = DockStyle.Fill, Padding = new Padding(14), RowCount = 4, ColumnCount = 1 };
        layout.RowStyles.Add(new RowStyle(SizeType.Percent, 100));
        layout.RowStyles.Add(new RowStyle(SizeType.AutoSize));
        layout.RowStyles.Add(new RowStyle(SizeType.AutoSize));
        layout.RowStyles.Add(new RowStyle(SizeType.AutoSize));
        layout.Controls.Add(new Label {
            Dock = DockStyle.Fill,
            Text = "Turn the wrist until the flat sides of its axis stand vertical, then confirm. " +
                "This works in any arm position. From then on the wrist keeps the airbrush at that angle " +
                "while the arm moves, and returns to it after the next power-up.\r\n\r\n" +
                "If the airbrush tips further instead of staying level when the arm moves, " +
                "use Reverse and level it again.\r\n\r\n" +
                "The first click takes a few seconds."
        }, 0, 0);
        var turns = new FlowLayoutPanel { AutoSize = true, WrapContents = false, Dock = DockStyle.Fill };
        var actions = new FlowLayoutPanel { AutoSize = true, WrapContents = false, Dock = DockStyle.Fill };
        var note = new Label { AutoSize = true, Margin = new Padding(3, 8, 3, 0), Text = " " };
        Action<Button, string> bind = (button, word) => {
            button.Click += async (sender, args) => {
                turns.Enabled = actions.Enabled = false;
                try
                {
                    note.Text = await send(word);
                }
                catch (Exception error)
                {
                    note.Text = error.Message;
                }
                if (!IsDisposed)
                    turns.Enabled = actions.Enabled = true;
            };
        };
        foreach (int degrees in new[] { -10, -1, 1, 10 })
        {
            var button = new Button { Text = (degrees > 0 ? "+" : "\u2212") + Math.Abs(degrees) + "\u00b0", Size = new Size(104, 36) };
            bind(button, degrees.ToString(System.Globalization.CultureInfo.InvariantCulture));
            turns.Controls.Add(button);
        }
        var confirm = new Button { Text = "Confirm wrist level", Size = new Size(214, 36) };
        bind(confirm, "confirm");
        var reverse = new Button { Text = "Reverse", Size = new Size(104, 36) };
        bind(reverse, "reverse");
        actions.Controls.Add(confirm);
        actions.Controls.Add(reverse);
        layout.Controls.Add(turns, 0, 1);
        layout.Controls.Add(actions, 0, 2);
        layout.Controls.Add(note, 0, 3);
        Controls.Add(layout);
    }
}

/// One ROS client process that stays open for every burst of the pulse finder.
internal sealed class PulseClient : IDisposable
{
    private readonly System.Collections.Concurrent.BlockingCollection<string> replies =
        new System.Collections.Concurrent.BlockingCollection<string>();
    private readonly ChildProcess child;

    public PulseClient(ProcessStartInfo info, Action<string> log)
    {
        child = new ChildProcess(info, line => {
            if (line == null)
                replies.Add("PULSE_ERR The pulse helper stopped. Close this window and open it again.");
            else if (line.StartsWith("PULSE_", StringComparison.Ordinal))
                replies.Add(line);
            else
                log(line);
        });
    }

    public void Send(int servo, int pulseUs, int durationMs)
    {
        SendLine(servo + " " + pulseUs + " " + durationMs);
    }

    /// Sends one request and returns the bridge's answer, or throws with its reason.
    public string SendLine(string line)
    {
        string reply;
        if (child.Process.HasExited)
            throw new InvalidOperationException("The helper stopped. Close this window and open it again.");
        while (replies.TryTake(out reply)) { }
        child.Process.StandardInput.WriteLine(line);
        if (!replies.TryTake(out reply, 30000))
            throw new InvalidOperationException("The command was not confirmed. See the session log.");
        if (!reply.StartsWith("PULSE_OK", StringComparison.Ordinal))
            throw new InvalidOperationException(reply.Substring("PULSE_ERR".Length).Trim());
        return reply.Substring("PULSE_OK".Length).Trim();
    }

    public void Dispose()
    {
        child.Dispose();
    }
}

internal sealed class ChildProcess : IDisposable
{
    public Process Process { get; private set; }
    private IntPtr job;

    public ChildProcess(ProcessStartInfo info, Action<string> log)
    {
        job = CreateJobObject(IntPtr.Zero, null);
        if (job == IntPtr.Zero)
            throw new System.ComponentModel.Win32Exception();
        var limits = new JobLimits { BasicLimitInformation = new BasicLimits { LimitFlags = 0x2000 } };
        try
        {
            if (!SetInformationJobObject(job, 9, ref limits, (uint)Marshal.SizeOf(typeof(JobLimits))))
                throw new System.ComponentModel.Win32Exception();
            Process = new Process { StartInfo = info };
            Process.OutputDataReceived += (sender, args) => log(args.Data);
            Process.ErrorDataReceived += (sender, args) => log(args.Data);
            Process.Start();
            if (!AssignProcessToJobObject(job, Process.Handle) && !Process.HasExited)
            {
                var error = new System.ComponentModel.Win32Exception();
                Process.Kill();
                throw error;
            }
            Process.BeginOutputReadLine();
            Process.BeginErrorReadLine();
        }
        catch
        {
            Dispose();
            throw;
        }
    }

    public void Dispose()
    {
        if (job != IntPtr.Zero)
        {
            // Closing the job terminates the launch and its RViz, MoveIt and bridge children.
            CloseHandle(job);
            job = IntPtr.Zero;
        }
        if (Process != null)
            Process.Dispose();
    }

    [StructLayout(LayoutKind.Sequential)]
    private struct BasicLimits
    {
        public long ProcessTime, JobTime;
        public uint LimitFlags;
        public UIntPtr MinWorkingSet, MaxWorkingSet;
        public uint ActiveProcessLimit;
        public UIntPtr Affinity;
        public uint PriorityClass, SchedulingClass;
    }

    [StructLayout(LayoutKind.Sequential)]
    private struct JobLimits
    {
        public BasicLimits BasicLimitInformation;
        public ulong ReadOperations, WriteOperations, OtherOperations, ReadBytes, WriteBytes, OtherBytes;
        public UIntPtr ProcessMemoryLimit, JobMemoryLimit, PeakProcessMemory, PeakJobMemory;
    }

    [DllImport("kernel32.dll", SetLastError = true, CharSet = CharSet.Unicode)]
    private static extern IntPtr CreateJobObject(IntPtr attributes, string name);
    [DllImport("kernel32.dll", SetLastError = true)]
    private static extern bool SetInformationJobObject(IntPtr job, int infoClass, ref JobLimits limits, uint length);
    [DllImport("kernel32.dll", SetLastError = true)]
    private static extern bool AssignProcessToJobObject(IntPtr job, IntPtr process);
    [DllImport("kernel32.dll", SetLastError = true)]
    private static extern bool CloseHandle(IntPtr handle);
}
