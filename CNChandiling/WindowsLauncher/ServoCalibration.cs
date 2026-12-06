using System;
using System.Collections.Generic;
using System.Drawing;
using System.Globalization;
using System.Threading.Tasks;
using System.Windows.Forms;

internal sealed class ServoCalibrationDialog : Form
{
    private readonly bool useMicroRos;
    private static readonly string[] Servos = { "GPIO10 · Left shoulder", "GPIO11 · Right shoulder", "GPIO12 · Elbow" };
    private readonly TextBox[] zeros = new TextBox[3];
    private readonly ComboBox[] directions = new ComboBox[3];
    private readonly TextBox[] scales = new TextBox[3];
    private readonly Button save = new Button { AutoSize = true, Text = "Save to ESP32" };
    private readonly Button close = new Button { AutoSize = true, Text = "Close", DialogResult = DialogResult.Cancel };
    private readonly Label status = new Label { AutoSize = true, Dock = DockStyle.Fill };
    private bool saving;

    public string[] SavedValues { get; private set; }

    public ServoCalibrationDialog(string port, Func<string[], Task> apply, string[] previous = null, bool useMicroRos = false)
    {
        this.useMicroRos = useMicroRos;
        Text = "Servo calibration";
        StartPosition = FormStartPosition.CenterParent;
        Size = new Size(740, 535);
        MinimumSize = new Size(640, 440);
        Font = new Font("Segoe UI", 10);
        var tabs = new TabControl { Dock = DockStyle.Fill };
        var instructions = new TabPage("Instructions");
        instructions.Controls.Add(new TextBox {
            Dock = DockStyle.Fill, Multiline = true, ReadOnly = true, ScrollBars = ScrollBars.Vertical,
            Text = (useMicroRos ? MicroRosInstructions : Instructions).Replace("\n", Environment.NewLine)
        });
        var settings = new TabPage("Servo settings");
        var fields = new TableLayoutPanel { Dock = DockStyle.Top, AutoSize = true, Padding = new Padding(12), ColumnCount = 4 };
        fields.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 28));
        fields.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 19));
        fields.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 33));
        fields.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 20));
        string[] labels = { "Servo", "Zero pulse (µs)", "Pulse change for forward", "µs per joint degree" };
        for (int column = 0; column < labels.Length; column++)
            fields.Controls.Add(new Label { Text = labels[column], AutoSize = true }, column, 0);
        for (int i = 0; i < Servos.Length; i++)
        {
            zeros[i] = new TextBox { Dock = DockStyle.Fill, AccessibleName = Servos[i] + " zero pulse" };
            directions[i] = new ComboBox {
                Dock = DockStyle.Fill, DropDownStyle = ComboBoxStyle.DropDownList,
                AccessibleName = Servos[i] + " pulse change for forward"
            };
            directions[i].Items.AddRange(new[] { "Increasing pulse", "Decreasing pulse" });
            scales[i] = new TextBox { Dock = DockStyle.Fill, AccessibleName = Servos[i] + " pulse change per joint degree" };
            fields.Controls.Add(new Label { Text = Servos[i], AutoSize = true }, 0, i + 1);
            fields.Controls.Add(zeros[i], 1, i + 1);
            fields.Controls.Add(directions[i], 2, i + 1);
            fields.Controls.Add(scales[i], 3, i + 1);
            if (previous != null)
            {
                zeros[i].Text = previous[i * 3];
                directions[i].SelectedIndex = previous[i * 3 + 1] == "1" ? 0 : 1;
                scales[i].Text = previous[i * 3 + 2];
            }
        }
        FillStartingValues();
        var preset = new Button { AutoSize = true, Text = "Fill MG996R starting values" };
        preset.Click += (sender, args) => {
            FillStartingValues();
            status.Text = "Check that each uncoupled horn lines up at its zero pulse and choose its forward direction.";
        };
        fields.Controls.Add(preset, 0, Servos.Length + 1);
        fields.SetColumnSpan(preset, 4);
        settings.Controls.Add(fields);
        tabs.TabPages.Add(settings);
        tabs.TabPages.Add(instructions);

        var buttons = new FlowLayoutPanel { Dock = DockStyle.Fill, AutoSize = true, FlowDirection = FlowDirection.RightToLeft };
        buttons.Controls.Add(close);
        buttons.Controls.Add(save);
        var layout = new TableLayoutPanel { Dock = DockStyle.Fill, Padding = new Padding(12), RowCount = 3, ColumnCount = 1 };
        layout.RowStyles.Add(new RowStyle(SizeType.Percent, 100));
        layout.RowStyles.Add(new RowStyle(SizeType.AutoSize));
        layout.RowStyles.Add(new RowStyle(SizeType.AutoSize));
        layout.Controls.Add(tabs, 0, 0);
        layout.Controls.Add(status, 0, 1);
        layout.Controls.Add(buttons, 0, 2);
        Controls.Add(layout);
        CancelButton = close;
        if (useMicroRos)
            status.Text = apply == null ? "Turn on the micro-ROS bridge to save calibration."
                : "Saving clears the current reference. Set the arm by hand and use Reference zero again.";
        else
            status.Text = apply == null ? "To save, turn off ESP32 bridge and select the board’s COM port."
                : "Selected board " + port + ". Saving restarts it. Set the pose by hand and use Reference zero again.";
        save.Enabled = apply != null;
        tabs.SelectedIndexChanged += (sender, args) => save.Enabled = apply != null && tabs.SelectedTab == settings && !saving;
        save.Click += async (sender, args) => await Save(apply, port, tabs);
        FormClosing += (sender, args) => { if (saving) args.Cancel = true; };
    }

    private void FillStartingValues()
    {
        for (int i = 0; i < Servos.Length; i++)
        {
            if (String.IsNullOrWhiteSpace(zeros[i].Text))
                zeros[i].Text = "1500";
            if (String.IsNullOrWhiteSpace(scales[i].Text))
                scales[i].Text = "5.56";
        }
    }

    private async Task Save(Func<string[], Task> apply, string port, Control tabs)
    {
        var values = new List<string>();
        for (int i = 0; i < Servos.Length; i++)
        {
            int zero;
            double scale;
            if (!Int32.TryParse(zeros[i].Text, out zero) || zero <= 0 || zero >= 20000)
            {
                status.Text = "Enter the zero pulse in whole microseconds for " + Servos[i] + ".";
                zeros[i].Focus();
                return;
            }
            if (directions[i].SelectedIndex < 0)
            {
                status.Text = "Choose which pulse change moves " + Servos[i] + " forward.";
                directions[i].Focus();
                return;
            }
            string scaleText = scales[i].Text.Trim().Replace(',', '.');
            if (!Double.TryParse(scaleText, NumberStyles.AllowDecimalPoint, CultureInfo.InvariantCulture, out scale)
                || scale <= 0 || Double.IsInfinity(scale) || Double.IsNaN(scale))
            {
                status.Text = "Enter the microseconds per joint degree for " + Servos[i] + ".";
                scales[i].Focus();
                return;
            }
            values.Add(zero.ToString(CultureInfo.InvariantCulture));
            values.Add(directions[i].SelectedIndex == 0 ? "1" : "0");
            values.Add(scale.ToString("R", CultureInfo.InvariantCulture));
        }
        string saveEffect = useMicroRos ? "Saving clears the reference without applying motor power."
            : "Support the arm and close Thonny. Saving restarts the controller on " + port + " and clears its position reference.";
        if (MessageBox.Show(this, "Confirm that each horn lines up at its entered zero pulse and both shoulder servos drive the joint in the same direction. " +
            saveEffect, "Save servo calibration", MessageBoxButtons.OKCancel,
            MessageBoxIcon.Warning) != DialogResult.OK)
            return;

        saving = true;
        tabs.Enabled = save.Enabled = close.Enabled = false;
        status.Text = "Saving and verifying calibration on " + port + "…";
        bool saved = false;
        try
        {
            string[] measurements = values.ToArray();
            await apply(measurements);
            SavedValues = measurements;
            saved = true;
        }
        catch (Exception error)
        {
            status.Text = error.Message;
        }
        finally
        {
            saving = false;
            tabs.Enabled = close.Enabled = save.Enabled = true;
        }
        if (saved)
        {
            DialogResult = DialogResult.OK;
            Close();
        }
    }

    private const string MicroRosInstructions =
        "1. Use the zero pulses and physical directions for your mounted servos. For a new bench setup, power down, support the arm and uncouple the horns. " +
        "Use an external servo tester to line up each horn independently at the hand-set pose and check its direction.\n\n" +
        "2. The hand-set pose is upper arm 21.8° back and forearm 8.5° forward from vertical. The shoulder servos share one joint and each needs its own direction.\n\n" +
        "3. The HandsOn MG996R guide uses 50 Hz, 1000–2000 µs, and 1500 µs for shaft centre. Blank numeric fields start at 1500 µs and 5.56 µs per shaft degree from the timing diagram. " +
        "Use it as a rough joint scale for direct drive and adjust for gearing or linkage. Enter your own starting pulse for each mounted servo.\n\n" +
        "4. Turn on the micro-ROS bridge. Save to the ESP32 before commanding motion. If motion has already been commanded since boot, restart the board first. " +
        "Set the arm by hand, use Reference zero, and try the arm_small_forward goal in RViz.";

    private const string Instructions =
        "1. Turn off ESP32 bridge in the launcher. Support the arm and switch off servo power. " +
        "Disconnect both shoulder horns and the elbow horn before powering any servo for this test.\n\n" +
        "2. Place the arm in its startup pose by hand. The upper arm is 21.8° back from vertical and the forearm is " +
        "8.5° forward from vertical. Keep it supported and mark where each horn must line up.\n\n" +
        "3. Open Thonny on the ESP32 port. Stop the running program and wait for the >>> prompt. " +
        "With the linkages clear, restore servo power. Test one uncoupled servo at a time. Use 10 for left shoulder, " +
        "11 for right shoulder, and 12 for elbow. The following is the GPIO10 example.\n\n" +
        "from machine import Pin, PWM\n" +
        "servo = PWM(Pin(10), freq=50, duty_u16=0)\n" +
        "servo.duty_ns(1500 * 1000)\n\n" +
        "4. Use 1500 µs as a starting pulse for the uncoupled servo. Line up the horn on its splines with your mark. " +
        "Adjust the pulse in small increments with the linkage clear until it lines up without force. " +
        "Write down the pulse in µs.\n\n" +
        "5. Change the pulse slightly and observe which direction the horn turns in its mounted orientation. " +
        "Record whether increasing or decreasing the pulse would move the link toward the table. The elbow’s " +
        "forward rotation is relative to the upper arm. Measure the angle change at the joint, accounting for " +
        "any gearing. Divide the absolute pulse change by the absolute joint angle change to get µs per joint degree.\n\n" +
        "6. Return to the recorded zero pulse, mark the horn position and run servo.deinit(). Repeat for the other " +
        "servos. Turn off servo power before reconnecting the horns. Verify both shoulder servos would drive " +
        "the joint in the same direction. Restart the ESP32 to run the controller, then close Thonny.\n\n" +
        "7. Blank numeric fields start at 1500 µs and a 5.56 µs per degree trial scale for direct drive. " +
        "Adjust the pulses for the actual horn alignment and choose each direction. Save to the selected ESP32. " +
        "Turn ESP32 bridge back on, place the arm in its startup pose by hand, and click Reference zero. " +
        "Start with a small single-joint forward move.";
}
