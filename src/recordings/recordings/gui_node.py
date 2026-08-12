"""
GUI node — simple Tk control panel for the recording / playback system.

A thin frontend: every button just calls the same services the CLI does,
so recorder_node / player_node must be running (recordings.launch.py).

  ros2 run recordings gui

Plot reads the recording files directly, so if recordings.launch.py was given a
non-default save_dir, pass it here too:

  ros2 run recordings gui --ros-args -p save_dir:=~/other_recordings

Layout
------
  [move name entry]  ● Record   ■ Stop Rec
  [list of saved moves]                     ↻ Refresh
  speed slider (0.25× – 2×)
  ▶ Play   ■ Stop Play   📈 Plot   ✕ Delete
  Torque ON / Torque OFF (manual override)
  Max velocity [deg/s] Set  (0 = no limit; → /set_velocity)
  status bar (last service response)

Torque handling (via /set_torque → arm_driver):
  Record start → torque OFF (hand-guide; support the arm, it goes limp)
  Record stop  → torque ON  (arm holds pose)
  Play         → torque ON, 300 ms grace, then play
"""

import json
import queue
import threading
import tkinter as tk
from pathlib import Path
from tkinter import ttk, messagebox

import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool, Float64
from std_srvs.srv import Trigger

from recordings_interfaces.srv import DeleteRecording, PlayRecording, StartRecording


class GuiBackend(Node):
    """ROS side: service clients + torque publisher, spun in a background thread."""

    def __init__(self):
        super().__init__('recordings_gui')

        # Plotting reads the JSON directly rather than going through a service,
        # so the GUI needs to know where recorder_node is saving.
        self.declare_parameter('save_dir', str(Path.home() / 'arm_recordings'))
        self.save_dir = Path(self.get_parameter('save_dir').value).expanduser()

        self.cli_start     = self.create_client(StartRecording,  '/recordings/start')
        self.cli_stop      = self.create_client(Trigger,         '/recordings/stop')
        self.cli_list      = self.create_client(Trigger,         '/recordings/list')
        self.cli_delete    = self.create_client(DeleteRecording, '/recordings/delete')
        self.cli_play      = self.create_client(PlayRecording,   '/recordings/play')
        self.cli_stop_play = self.create_client(Trigger,         '/recordings/stop_play')
        self.pub_torque    = self.create_publisher(Bool,    '/set_torque',   10)
        self.pub_velocity  = self.create_publisher(Float64, '/set_velocity', 10)

    def set_torque(self, enable: bool):
        self.pub_torque.publish(Bool(data=enable))

    def set_velocity(self, degps: float):
        """Max joint speed in deg/s; 0 = no limit (driver's /set_velocity)."""
        self.pub_velocity.publish(Float64(data=degps))


class RecordingsGui:

    def __init__(self, node: GuiBackend):
        self._node = node

        self.root = tk.Tk()
        self.root.title('Arm Recordings')
        self.root.minsize(340, 380)

        pad = {'padx': 8, 'pady': 4}

        # ── Record row ────────────────────────────────────────────────────────
        rec_frame = ttk.LabelFrame(self.root, text='Record')
        rec_frame.pack(fill='x', **pad)

        self.name_var = tk.StringVar()
        ttk.Entry(rec_frame, textvariable=self.name_var).pack(
            side='left', fill='x', expand=True, padx=6, pady=6)

        self.btn_rec = ttk.Button(rec_frame, text='● Record', command=self._on_record)
        self.btn_rec.pack(side='left', padx=3, pady=6)
        self.btn_rec_stop = ttk.Button(rec_frame, text='■ Stop', state='disabled',
                                       command=self._on_record_stop)
        self.btn_rec_stop.pack(side='left', padx=3, pady=6)

        # Bottom widgets are packed side='bottom' BEFORE the list: pack clips
        # the last-packed widget first when the window is short, so this order
        # makes the list shrink instead of the controls disappearing.

        # ── Status bar ────────────────────────────────────────────────────────
        self.status_var = tk.StringVar(value='Ready.')
        ttk.Label(self.root, textvariable=self.status_var, relief='sunken',
                  anchor='w').pack(fill='x', side='bottom')

        # ── Max velocity (deg/s; 0 = no limit) ────────────────────────────────
        vel_frame = ttk.LabelFrame(self.root, text='Max velocity (deg/s, 0 = no limit)')
        vel_frame.pack(fill='x', side='bottom', **pad)
        self.vel_var = tk.StringVar(value='0')
        vel_entry = ttk.Entry(vel_frame, textvariable=self.vel_var, width=8)
        vel_entry.pack(side='left', padx=6, pady=4)
        vel_entry.bind('<Return>', lambda _e: self._set_velocity())
        ttk.Button(vel_frame, text='Set',
                   command=self._set_velocity).pack(side='left', padx=3, pady=4)

        # ── Torque (manual override; record/play toggle it automatically) ─────
        torque_frame = ttk.LabelFrame(self.root, text='Torque')
        torque_frame.pack(fill='x', side='bottom', **pad)
        ttk.Button(torque_frame, text='Torque ON',
                   command=lambda: self._set_torque(True)).pack(side='left', padx=6, pady=4)
        ttk.Button(torque_frame, text='Torque OFF',
                   command=lambda: self._set_torque(False)).pack(side='left', padx=3, pady=4)

        # ── Playback controls ─────────────────────────────────────────────────
        play_frame = ttk.LabelFrame(self.root, text='Playback')
        play_frame.pack(fill='x', side='bottom', **pad)

        # ── Saved moves list (packed last: shrinks first when window is short) ─
        list_frame = ttk.LabelFrame(self.root, text='Saved moves')
        list_frame.pack(fill='both', expand=True, **pad)

        self.listbox = tk.Listbox(list_frame, height=8)
        self.listbox.pack(side='left', fill='both', expand=True, padx=6, pady=6)
        scroll = ttk.Scrollbar(list_frame, command=self.listbox.yview)
        scroll.pack(side='left', fill='y', pady=6)
        self.listbox.config(yscrollcommand=scroll.set)

        speed_row = ttk.Frame(play_frame)
        speed_row.pack(fill='x', padx=6, pady=2)
        ttk.Label(speed_row, text='Speed:').pack(side='left')
        self.speed_var = tk.DoubleVar(value=1.0)
        ttk.Scale(speed_row, from_=0.25, to=2.0, variable=self.speed_var,
                  command=lambda _v: self.speed_label.config(
                      text=f'{self.speed_var.get():.2f}×')).pack(
            side='left', fill='x', expand=True, padx=6)
        self.speed_label = ttk.Label(speed_row, text='1.00×', width=6)
        self.speed_label.pack(side='left')

        btn_row = ttk.Frame(play_frame)
        btn_row.pack(fill='x', padx=6, pady=6)
        # Two play buttons, because the capture is not free: it adds a 100 Hz
        # subscription to player_node's single-threaded executor, which makes
        # setpoint spacing less even and shows up as jitter. Plain Play is the
        # clean path; Play+Log is for when you want to look at a run afterwards.
        ttk.Button(btn_row, text='▶ Play',      command=self._on_play).pack(side='left', padx=3)
        ttk.Button(btn_row, text='▶ Play+Log',  command=self._on_play_capture).pack(side='left', padx=3)
        ttk.Button(btn_row, text='■ Stop Play', command=self._on_stop_play).pack(side='left', padx=3)
        ttk.Button(btn_row, text='📈 Plot',     command=self._on_plot).pack(side='left', padx=3)
        ttk.Button(btn_row, text='📉 Output',   command=self._on_output_plot).pack(side='left', padx=3)
        ttk.Button(btn_row, text='✕ Delete',    command=self._on_delete).pack(side='left', padx=3)
        ttk.Button(btn_row, text='↻ Refresh',   command=self._refresh_list).pack(side='right', padx=3)

        # One reused window each, so repeated clicks don't stack up Toplevels.
        # Separate, because comparing the plan against the outcome means having
        # both open at once.
        self._plot_win = None
        self._run_win  = None

        # Service responses arrive on the ROS spin thread; Tk is not thread-safe,
        # so they're queued here and drained by the Tk thread.
        self._q: queue.Queue = queue.Queue()
        self.root.after(50, self._poll_queue)

        self._refresh_list()

    # ── Helpers ───────────────────────────────────────────────────────────────

    def _status(self, text: str):
        self.status_var.set(text)

    def _set_torque(self, enable: bool):
        self._node.set_torque(enable)
        self._status(f'Torque {"ON" if enable else "OFF"} sent.')

    def _set_velocity(self):
        raw = self.vel_var.get().strip()
        try:
            degps = float(raw)
        except ValueError:
            self._status(f'Invalid velocity "{raw}" — enter a number (0 = no limit).')
            return
        if degps < 0:
            self._status('Velocity must be ≥ 0 (0 = no limit).')
            return
        self._node.set_velocity(degps)
        self._status('Max velocity: no limit (0) sent.' if degps == 0
                     else f'Max velocity {degps:.1f} deg/s sent.')

    def _selected_move(self) -> str | None:
        sel = self.listbox.curselection()
        if not sel:
            self._status('Select a move from the list first.')
            return None
        return self.listbox.get(sel[0])

    def _poll_queue(self):
        """Drain queued (on_done, response) pairs on the Tk thread."""
        try:
            while True:
                on_done, resp = self._q.get_nowait()
                on_done(resp)
        except queue.Empty:
            pass
        self.root.after(50, self._poll_queue)

    def _call(self, client, request, on_done):
        """Fire an async service call; marshal the response back to the Tk thread.

        on_done receives the response, or None if the service is unavailable.
        """
        if not client.service_is_ready():
            self._status(f'{client.srv_name} unavailable — is recordings.launch.py running?')
            on_done(None)
            return
        future = client.call_async(request)
        # add_done_callback fires on the ROS spin thread — queue, don't touch Tk.
        future.add_done_callback(
            lambda f: self._q.put((on_done, f.result())))

    # ── Record ────────────────────────────────────────────────────────────────

    def _on_record(self):
        name = self.name_var.get().strip()
        if not name:
            self._status('Enter a move name first.')
            return
        # Torque OFF so the arm can be hand-guided — support it, it will go limp!
        self._node.set_torque(False)
        req = StartRecording.Request()
        req.move_name = name
        self._call(self._node.cli_start, req, self._record_started)

    def _record_started(self, resp):
        if resp is None:
            self._node.set_torque(True)   # recording didn't start — re-engage hold
            return
        self._status(resp.message + '  (torque OFF — hand-guide the arm)')
        if resp.success:
            self.btn_rec.config(state='disabled')
            self.btn_rec_stop.config(state='normal')
        else:
            self._node.set_torque(True)   # recording didn't start — re-engage hold

    def _on_record_stop(self):
        self._call(self._node.cli_stop, Trigger.Request(), self._record_stopped)

    def _record_stopped(self, resp):
        self.btn_rec.config(state='normal')
        self.btn_rec_stop.config(state='disabled')
        # Torque back ON so the arm holds its pose instead of sagging
        self._node.set_torque(True)
        if resp is None:
            return
        self._status(resp.message + '  (torque ON)')
        if resp.success:
            self._refresh_list()

    # ── List / delete ─────────────────────────────────────────────────────────

    def _refresh_list(self):
        self._call(self._node.cli_list, Trigger.Request(), self._list_received)

    def _list_received(self, resp):
        if resp is None:
            return
        self.listbox.delete(0, 'end')
        for name in json.loads(resp.message):
            self.listbox.insert('end', name)

    def _on_delete(self):
        name = self._selected_move()
        if name is None:
            return
        if not messagebox.askyesno('Delete recording', f'Delete "{name}"?'):
            return
        req = DeleteRecording.Request()
        req.move_name = name
        self._call(self._node.cli_delete, req, self._deleted)

    def _deleted(self, resp):
        if resp is None:
            return
        self._status(resp.message)
        self._refresh_list()

    # ── Play ──────────────────────────────────────────────────────────────────

    def _on_play(self):
        """Run the move. Nothing is logged — this is the clean playback path."""
        self._play(capture=False)

    def _on_play_capture(self):
        """Run the move AND log it for the Output plot.

        Kept separate from Play because logging costs setpoint-timing evenness
        (see the button row), so it should be something you ask for rather than
        something every playback pays for.
        """
        self._play(capture=True)

    def _play(self, capture: bool):
        name = self._selected_move()
        if name is None:
            return
        # Torque ON first, with a short grace period so the servos are holding
        # before the first setpoint arrives.
        self._node.set_torque(True)
        self._status(f'Torque ON — playing "{name}"'
                     f'{" with logging" if capture else ""} …')
        req = PlayRecording.Request()
        req.move_name = name
        req.speed = float(self.speed_var.get())
        req.capture = capture
        self.root.after(300, lambda: self._call(
            self._node.cli_play, req, lambda r: r and self._status(r.message)))

    def _on_stop_play(self):
        self._call(self._node.cli_stop_play, Trigger.Request(),
                   lambda r: r and self._status(r.message))

    # ── Plot ──────────────────────────────────────────────────────────────────

    def _on_plot(self):
        """Draw the selected move: raw samples with the playback curve on top.

        Reads the JSON directly and fits it with the same code player_node
        runs, so this shows the real setpoint stream — no service call, and it
        works with nothing but recorder_node having saved the file.
        """
        name = self._selected_move()
        if name is None:
            return

        # Imported lazily: a missing matplotlib should cost you the Plot button,
        # not the whole control panel.
        try:
            from matplotlib.backends.backend_tkagg import (
                FigureCanvasTkAgg, NavigationToolbar2Tk)
            from matplotlib.figure import Figure

            from recordings.plot_node import build_figure
            from recordings.trajectory_fit import (
                RecordingError, load_and_fit, resolve_path)
        except ImportError as exc:
            self._status(f'Plotting needs matplotlib — {exc}')
            return

        # Plot at the slider's speed so the time axis matches what Play would do.
        speed = float(self.speed_var.get())
        try:
            fit = load_and_fit(resolve_path(self._node.save_dir, name), speed)
        except RecordingError as exc:
            self._status(str(exc))
            return

        if self._plot_win is not None and self._plot_win.winfo_exists():
            self._plot_win.destroy()

        self._plot_win = tk.Toplevel(self.root)
        self._plot_win.title(f'{name} — joint angles vs time')

        fig = Figure(figsize=(8.0, 1.15 * len(fit.joint_names) + 1.4))
        build_figure(fit, fig=fig)

        canvas = FigureCanvasTkAgg(fig, master=self._plot_win)
        NavigationToolbar2Tk(canvas, self._plot_win).update()   # zoom / pan / save
        canvas.get_tk_widget().pack(fill='both', expand=True)
        canvas.draw()

        self._status(
            f'"{name}": {len(fit.t_raw)} frames, {fit.n_dropped} stale dropped, '
            f'{fit.t_end:.2f}s at ×{speed:.2f}.'
        )

    # ── Output plot ───────────────────────────────────────────────────────────

    def _on_output_plot(self):
        """Draw the last playback of the selected move: commanded vs actual
        position, with servo current behind them.

        Where Plot shows the PLAN (the curve player_node will execute), this
        shows the OUTCOME — written by player_node on every play, so the move
        has to have been played at least once.
        """
        name = self._selected_move()
        if name is None:
            return

        try:
            from matplotlib.backends.backend_tkagg import (
                FigureCanvasTkAgg, NavigationToolbar2Tk)
            from matplotlib.figure import Figure

            from recordings.run_plot import (
                RunError, active_joints, build_run_figure, load_run,
                resolve_run_path)
        except ImportError as exc:
            self._status(f'Plotting needs matplotlib — {exc}')
            return

        try:
            data = load_run(resolve_run_path(self._node.save_dir, name))
        except RunError as exc:
            # The "play it once first" case lands here and is the common one,
            # so keep the message on a single status line.
            self._status(str(exc).replace('\n', ' '))
            return

        joints = active_joints(data)
        if not joints:
            self._status(f'"{name}": every joint is flat in the last run.')
            return

        if self._run_win is not None and self._run_win.winfo_exists():
            self._run_win.destroy()

        self._run_win = tk.Toplevel(self.root)
        self._run_win.title(f'{name} — playback output')

        fig = Figure(figsize=(9.0, 1.5 * len(joints) + 1.6))
        build_run_figure(data, joints, fig=fig)

        canvas = FigureCanvasTkAgg(fig, master=self._run_win)
        NavigationToolbar2Tk(canvas, self._run_win).update()   # zoom / pan / save
        canvas.get_tk_widget().pack(fill='both', expand=True)
        canvas.draw()

        self._status(
            f'"{name}" last run ({data.get("played_at", "?")}): '
            f'{len(data["command"])} setpoints, {len(data["actual"])} feedback '
            f'frames at ×{data.get("speed", 1.0):.2f}.'
        )


def main(args=None):
    rclpy.init(args=args)
    node = GuiBackend()

    # rclpy spins in the background; Tk owns the main thread.
    spin_thread = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    spin_thread.start()

    gui = RecordingsGui(node)
    try:
        gui.root.mainloop()
    except KeyboardInterrupt:
        pass
    finally:
        rclpy.try_shutdown()
        spin_thread.join(timeout=2.0)


if __name__ == '__main__':
    main()
