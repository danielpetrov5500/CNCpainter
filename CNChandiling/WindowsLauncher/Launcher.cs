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

    public ProcessStartInfo Session(string port)
    {
        var script = Path.Combine(launcher, "painter_session.py");
        log("ROS domain " + rosDomain);
        return SessionEnvironment(port == null ? Python("-B", script, "simulate") : Python("-B", script, "hardware", port));
    }

    public int ReferenceZero()
    {
        return Run(SessionEnvironment(Python("-B", Path.Combine(launcher, "painter_session.py"), "reference")), 15000);
    }

    private ProcessStartInfo SessionEnvironment(ProcessStartInfo info)
    {
        info.EnvironmentVariables["ROS_DOMAIN_ID"] = rosDomain;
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

    private int Run(ProcessStartInfo info, int timeout)
    {
        using (var child = new ChildProcess(info, log))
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
    private readonly ComboBox ports = new ComboBox();
    private readonly Button refresh = new Button();
    private readonly Button reference = new Button();
    private readonly Label status = new Label();
    private readonly TextBox output = new TextBox();
    private ChildProcess session;
    private bool hardware;
    private bool busy;
    private bool updatingSwitch;

    public PainterWindow(string root)
    {
        Text = "RobotPainterCNC";
        StartPosition = FormStartPosition.CenterScreen;
        Size = new Size(750, 465);
        MinimumSize = new Size(680, 385);
        Font = new Font("Segoe UI", 10);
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
        reference.Text = "Reference zero";
        reference.Size = new Size(122, 34);
        reference.Click += async (sender, args) => await ReferenceZero();
        controls.Controls.AddRange(new Control[] { bridgeSwitch, label, ports, refresh, reference });
        status.AutoSize = true;
        status.Margin = new Padding(3, 10, 3, 3);
        var caption = new Label { Text = "Session log", AutoSize = true, Margin = new Padding(3, 8, 3, 3) };
        output.Dock = DockStyle.Fill;
        output.Multiline = true;
        output.ScrollBars = ScrollBars.Vertical;
        output.ReadOnly = true;
        output.Font = new Font("Consolas", 9);
        layout.Controls.Add(controls, 0, 0);
        layout.Controls.Add(status, 0, 1);
        layout.Controls.Add(caption, 0, 2);
        layout.Controls.Add(output, 0, 3);
        Controls.Add(layout);
        FormClosed += (sender, args) => StopSession();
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
        bridgeSwitch.Enabled = !busy && session != null && (hardware || SelectedPort != null);
        ports.Enabled = !busy && !hardware;
        refresh.Enabled = !busy && !hardware;
        reference.Enabled = !busy && hardware && session != null;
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
            if (!IsDisposed)
                StartSession(null);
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
        string port = enable ? SelectedPort : null;
        if (enable && port == null)
        {
            UpdateControls();
            return;
        }
        busy = true;
        status.Text = enable ? "Preparing the ESP32 bridge on " + port + "..." : "Returning to simulation...";
        UpdateControls();
        try
        {
            if (enable)
                await Task.Run(() => runtime.EnsureSerial());
            if (!IsDisposed)
                StartSession(port);
        }
        catch (Exception error)
        {
            status.Text = error.Message;
            Log(error.ToString());
            if (!IsDisposed && session == null && enable)
            {
                try { StartSession(null); }
                catch (Exception fallback) { Log(fallback.ToString()); }
            }
        }
        finally
        {
            busy = false;
            if (!IsDisposed)
                UpdateControls();
        }
    }

    private void StartSession(string port)
    {
        StopSession();
        var child = new ChildProcess(runtime.Session(port), Log);
        session = child;
        hardware = port != null;
        status.Text = hardware ? "Hardware mode on " + port + ". Reference the ESP32 before executing a plan."
            : "Simulation mode. Plan & Execute runs without an ESP32.";
        Log(hardware ? "Starting MoveIt and the ESP32 bridge on " + port : "Starting MoveIt and RViz in simulation");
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
                    status.Text = "MoveIt session ended (exit " + code + ").";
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
        if (previous != null)
            previous.Dispose();
    }

    private async Task ReferenceZero()
    {
        if (MessageBox.Show(this, "For the first reference after an ESP32 reset, align the machine to its calibrated zero. " +
            "The servos can move when PWM starts. Continue?", "Reference ESP32",
            MessageBoxButtons.OKCancel, MessageBoxIcon.Information) != DialogResult.OK)
            return;
        busy = true;
        UpdateControls();
        try
        {
            int code = await Task.Run(() => runtime.ReferenceZero());
            if (hardware)
                status.Text = code == 0 ? "Hardware mode. See the session log for the ESP32 reference result."
                    : "Reference request failed. See the session log.";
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
