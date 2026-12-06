using System;
using System.Drawing;
using System.Threading.Tasks;
using System.Windows.Forms;

/// Finds the pulse that matches a position the arm is held in.
/// Each burst drives one servo briefly and releases it again.
internal sealed class PulseFinderDialog : Form
{
    private static readonly string[] Servos = { "GPIO9· Left shoulder", "GPIO11 · Right shoulder", "GPIO12 · Elbow" };
    private readonly ComboBox servo = new ComboBox { DropDownStyle = ComboBoxStyle.DropDownList, Width = 210 };
    private readonly NumericUpDown pulse = new NumericUpDown { Minimum = 0, Maximum = 10000, Value = 1500, Increment = 10, Width = 80 };
    private readonly NumericUpDown duration = new NumericUpDown { Minimum = 20, Maximum = 200, Value = 60, Increment = 20, Width = 80 };
    private readonly Button send = new Button { AutoSize = true, Text = "Send burst" };
    private readonly Label status = new Label { AutoSize = true, MaximumSize = new Size(560, 0) };
    private readonly FlowLayoutPanel steps = new FlowLayoutPanel { AutoSize = true };

    public PulseFinderDialog(Func<int, int, int, Task> sendPulse)
    {
        Text = "Find zero pulse";
        StartPosition = FormStartPosition.CenterParent;
        Size = new Size(620, 470);
        MinimumSize = new Size(560, 420);
        Font = new Font("Segoe UI", 10);
        servo.Items.AddRange(Servos);
        servo.SelectedIndex = 2;

        var help = new TextBox {
            Dock = DockStyle.Fill, Multiline = true, ReadOnly = true, ScrollBars = ScrollBars.Vertical,
            Text = Instructions.Replace("\n", Environment.NewLine)
        };
        var row = new FlowLayoutPanel { AutoSize = true, Dock = DockStyle.Fill };
        row.Controls.Add(servo);
        row.Controls.Add(new Label { Text = "Pulse (µs)", AutoSize = true, Padding = new Padding(8, 6, 0, 0) });
        row.Controls.Add(pulse);
        row.Controls.Add(new Label { Text = "Burst (ms)", AutoSize = true, Padding = new Padding(8, 6, 0, 0) });
        row.Controls.Add(duration);
        foreach (int change in new[] { -100, -20, -5, 5, 20, 100 })
        {
            int amount = change;
            var button = new Button { AutoSize = true, Text = (amount > 0 ? "+" : "−") + Math.Abs(amount) };
            button.Click += (sender, args) =>
                pulse.Value = Math.Max(pulse.Minimum, Math.Min(pulse.Maximum, pulse.Value + amount));
            steps.Controls.Add(button);
        }
        steps.Controls.Add(send);

        var layout = new TableLayoutPanel { Dock = DockStyle.Fill, Padding = new Padding(12), RowCount = 4, ColumnCount = 1 };
        layout.RowStyles.Add(new RowStyle(SizeType.Percent, 100));
        layout.RowStyles.Add(new RowStyle(SizeType.AutoSize));
        layout.RowStyles.Add(new RowStyle(SizeType.AutoSize));
        layout.RowStyles.Add(new RowStyle(SizeType.AutoSize));
        layout.Controls.Add(help, 0, 0);
        layout.Controls.Add(row, 0, 1);
        layout.Controls.Add(steps, 0, 2);
        layout.Controls.Add(status, 0, 3);
        Controls.Add(layout);
        status.Text = "Support the arm. Nothing is sent until you click Send burst.";

        send.Click += async (sender, args) => {
            int index = servo.SelectedIndex, width = (int)pulse.Value, time = (int)duration.Value;
            row.Enabled = steps.Enabled = false;
            status.Text = "Sending " + width + " µs for " + time + " ms to " + Servos[index] + "…";
            try
            {
                await sendPulse(index, width, time);
                status.Text = "Sent " + width + " µs for " + time + " ms. Which way did the link twitch?";
            }
            catch (Exception error)
            {
                status.Text = error.Message;
            }
            finally
            {
                row.Enabled = steps.Enabled = true;
            }
        };
        FormClosing += (sender, args) => { if (!steps.Enabled) args.Cancel = true; };
    }

    private const string Instructions =
        "Each burst drives one servo for a fraction of a second and then switches its signal off, so the link only twitches " +
        "toward where that pulse would take it. The other servos stay off.\n\n" +
        "1. Restart the ESP32, turn on the micro-ROS bridge and hold the arm in the position you want to measure, " +
        "a little away from any end stop. For a shoulder servo, expect the other shoulder servo to resist a little.\n\n" +
        "2. Send a burst and note which way the link twitches. Put the link back after every burst.\n\n" +
        "3. Change the pulse by 100 and send again. If the twitch gets weaker, keep going that way. If it gets stronger, go the " +
        "other way. When the twitch changes direction you have passed the right value. Narrow it down with the 20 and 5 buttons " +
        "until the link stays still.\n\n" +
        "4. That is the pulse for this position. The zero position and the shoulder pulse pairs are built into the " +
        "ESP32 firmware, so new measurements need a firmware update.\n\n" +
        "Every burst releases the servos. Use Go to zero again before moving the arm.";
}
