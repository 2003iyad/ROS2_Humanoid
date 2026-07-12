"""
traj_gui — Tk control panel for the trajectory planner.

GUI version of traj_gen: same planning core (arm_trajectory.planner), but with
a "Move real arm" checkbox choosing where the plan is executed:

  ☐ unchecked (default) → waypoints to /ghost/arm_trajectory/waypoints:
        the ghost traj_exec streams to /ghost/joint_commands, so only the
        ghost model in RViz moves — a real-speed preview of the trajectory.
  ☑ checked             → waypoints to /arm_trajectory/waypoints:
        the real traj_exec streams to /joint_commands and the arm moves.

Needs (see trajectory_gui.launch.py): the real traj_exec, a second traj_exec
remapped onto the /ghost/... topics, and the arm_ghost overlay display.

Endpoints: 3 numbers = Cartesian xyz (world frame, IK-solved),
           7 numbers = joint angles in rad (used directly),
           empty start = plan from the arm's current pose.

  publishes /arm_trajectory/waypoints        (Float64MultiArray) ← real run
  publishes /ghost/arm_trajectory/waypoints  (Float64MultiArray) ← preview
  publishes /ghost/reset                     (std_msgs/Empty)    ← snap ghost back
  subscribes /joint_states                   (sensor_msgs/JointState)
"""

import queue
import threading
import tkinter as tk
from tkinter import ttk
from tkinter.scrolledtext import ScrolledText

import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Empty, Float64MultiArray

from arm_trajectory.planner import N_JOINTS, plan_trajectory

FULL_JOINTS = ['torso_joint', 'joint1', 'joint2', 'joint3', 'joint4', 'joint5', 'joint6']

ELBOW_CHOICES = ['0 down', '1 up', '2 front', '3 back']


class GuiBackend(Node):
    """ROS side, spun in a background thread (same pattern as recordings gui)."""

    def __init__(self):
        super().__init__('traj_gui')
        self.pub_real  = self.create_publisher(Float64MultiArray, '/arm_trajectory/waypoints', 10)
        self.pub_ghost = self.create_publisher(Float64MultiArray, '/ghost/arm_trajectory/waypoints', 10)
        self.pub_ghost_reset = self.create_publisher(Empty, '/ghost/reset', 10)
        self.current_q = None
        self.create_subscription(JointState, '/joint_states', self._on_state, 10)

    def _on_state(self, msg: JointState):
        q = np.zeros(N_JOINTS)
        for name, pos in zip(msg.name, msg.position):
            if name in FULL_JOINTS:
                q[FULL_JOINTS.index(name)] = pos
        self.current_q = q


class TrajGui:

    def __init__(self, node: GuiBackend):
        self._node = node
        self._planning = False

        self.root = tk.Tk()
        self.root.title('Trajectory Planner')
        self.root.minsize(480, 420)
        pad = {'padx': 8, 'pady': 4}

        # ── Endpoints ─────────────────────────────────────────────────────────
        ep_frame = ttk.LabelFrame(
            self.root, text='Endpoints — 3 values: x y z (m, world) | 7 values: q1..q7 (rad)')
        ep_frame.pack(fill='x', **pad)
        ep_frame.columnconfigure(1, weight=1)

        ttk.Label(ep_frame, text='Start:').grid(row=0, column=0, sticky='w', padx=6, pady=3)
        self.start_var = tk.StringVar()
        ttk.Entry(ep_frame, textvariable=self.start_var).grid(
            row=0, column=1, sticky='ew', padx=6, pady=3)
        ttk.Label(ep_frame, text='(empty = current pose)').grid(
            row=0, column=2, sticky='w', padx=6)

        ttk.Label(ep_frame, text='End:').grid(row=1, column=0, sticky='w', padx=6, pady=3)
        self.end_var = tk.StringVar()
        ttk.Entry(ep_frame, textvariable=self.end_var).grid(
            row=1, column=1, sticky='ew', padx=6, pady=3)

        # ── Options ───────────────────────────────────────────────────────────
        opt_frame = ttk.LabelFrame(self.root, text='Options')
        opt_frame.pack(fill='x', **pad)

        self.wrist_var = tk.StringVar(value='0')
        self.elbow_var = tk.StringVar(value=ELBOW_CHOICES[0])
        self.nmid_var  = tk.StringVar(value='5')
        self.lift_var  = tk.StringVar(value='0')

        for col, (label, var, width) in enumerate([
                ('Wrist °:', self.wrist_var, 6),
                ('Elbow:',   self.elbow_var, 8),
                ('Midpts:',  self.nmid_var,  4),
                ('Lift m:',  self.lift_var,  6)]):
            ttk.Label(opt_frame, text=label).grid(row=0, column=2 * col, sticky='e', padx=(8, 2), pady=4)
            if var is self.elbow_var:
                ttk.Combobox(opt_frame, textvariable=var, values=ELBOW_CHOICES,
                             state='readonly', width=width).grid(row=0, column=2 * col + 1, pady=4)
            else:
                ttk.Entry(opt_frame, textvariable=var, width=width).grid(
                    row=0, column=2 * col + 1, pady=4)

        # ── Run controls ──────────────────────────────────────────────────────
        run_frame = ttk.Frame(self.root)
        run_frame.pack(fill='x', **pad)

        self.real_var = tk.BooleanVar(value=False)
        self.real_check = ttk.Checkbutton(
            run_frame, text='Move REAL arm (unchecked = ghost preview only)',
            variable=self.real_var, command=self._on_real_toggle)
        self.real_check.pack(side='top', anchor='w', padx=6)

        btn_row = ttk.Frame(run_frame)
        btn_row.pack(fill='x', pady=4)
        self.btn_run = ttk.Button(btn_row, text='▶ Plan && Run (ghost)', command=self._on_run)
        self.btn_run.pack(side='left', padx=6)
        ttk.Button(btn_row, text='■ Stop', command=self._on_stop).pack(side='left', padx=3)
        ttk.Button(btn_row, text='Ghost → actual',
                   command=self._on_ghost_reset).pack(side='left', padx=3)
        ttk.Button(btn_row, text='Insert current q',
                   command=self._on_insert_q).pack(side='right', padx=6)

        # ── Log ───────────────────────────────────────────────────────────────
        log_frame = ttk.LabelFrame(self.root, text='Planner log')
        log_frame.pack(fill='both', expand=True, **pad)
        self.log_text = ScrolledText(log_frame, height=12, state='disabled',
                                     font=('monospace', 9))
        self.log_text.pack(fill='both', expand=True, padx=6, pady=6)

        # Planner runs in a worker thread; log lines are queued and drained on
        # the Tk thread (Tk is not thread-safe).
        self._q: queue.Queue = queue.Queue()
        self.root.after(50, self._poll_queue)

    # ── Helpers ───────────────────────────────────────────────────────────────

    def _log(self, text: str):
        self._q.put(text)

    def _poll_queue(self):
        try:
            while True:
                line = self._q.get_nowait()
                if line == '__enable_run__':
                    self.btn_run.config(state='normal')
                    continue
                self.log_text.config(state='normal')
                self.log_text.insert('end', line + '\n')
                self.log_text.see('end')
                self.log_text.config(state='disabled')
        except queue.Empty:
            pass
        self.root.after(50, self._poll_queue)

    def _on_real_toggle(self):
        real = self.real_var.get()
        self.btn_run.config(text='▶ Plan && Run (REAL ARM)' if real
                            else '▶ Plan && Run (ghost)')

    def _parse_endpoint(self, raw: str, what: str):
        """Return ('xyz'|'q'|'current'|None, value). None = parse error (logged)."""
        vals = raw.split()
        if not vals:
            return 'current', None
        try:
            nums = [float(v) for v in vals]
        except ValueError as e:
            self._log(f'{what}: parse error: {e}')
            return None, None
        if len(nums) == 3:
            return 'xyz', nums
        if len(nums) == N_JOINTS:
            return 'q', np.array(nums)
        self._log(f'{what}: need 3 (xyz) or {N_JOINTS} (joints) values, got {len(nums)}.')
        return None, None

    def _on_insert_q(self):
        q = self._node.current_q
        if q is None:
            self._log('No /joint_states yet — is the driver running?')
            return
        self.start_var.set(' '.join(f'{v:.4f}' for v in q))

    # ── Run / stop ────────────────────────────────────────────────────────────

    def _on_run(self):
        if self._planning:
            self._log('Planner is already running — wait for it to finish.')
            return

        kind_s, val_s = self._parse_endpoint(self.start_var.get().strip(), 'Start')
        kind_e, val_e = self._parse_endpoint(self.end_var.get().strip(), 'End')
        if kind_s is None or kind_e is None:
            return
        if kind_e == 'current':
            self._log('End: cannot be empty — give xyz or joint values.')
            return

        q_current = self._node.current_q
        if kind_s == 'current':
            if q_current is None:
                self._log('Start: no /joint_states yet — is the driver running?')
                return
            kind_s, val_s = 'q', q_current.copy()

        try:
            wrist = float(self.wrist_var.get())
            elbow = int(self.elbow_var.get().split()[0])
            n_mid = int(self.nmid_var.get())
            lift  = float(self.lift_var.get())
        except ValueError as e:
            self._log(f'Options: parse error: {e}')
            return

        real = self.real_var.get()
        kwargs = dict(
            start_xyz=val_s if kind_s == 'xyz' else None,
            q_start=val_s if kind_s == 'q' else None,
            end_xyz=val_e if kind_e == 'xyz' else None,
            q_end=val_e if kind_e == 'q' else None,
            wrist_deg=wrist, elbow=elbow, n_mid=n_mid, lift=lift,
            q_current=q_current,
        )

        self._planning = True
        self.btn_run.config(state='disabled')
        self._log('─' * 60)
        threading.Thread(target=self._plan_worker, args=(kwargs, real),
                         daemon=True).start()

    def _plan_worker(self, kwargs, real: bool):
        try:
            wps = plan_trajectory(log=self._log, **kwargs)
            if wps is not None:
                msg = Float64MultiArray()
                msg.data = [float(v) for wp in wps for v in wp]
                if real:
                    self._node.pub_real.publish(msg)
                    self._log(f'Published {len(wps)} waypoints → REAL ARM MOVING.')
                else:
                    self._node.pub_ghost.publish(msg)
                    self._log(f'Published {len(wps)} waypoints → ghost preview '
                              '(check the box and run again to execute for real).')
        finally:
            self._planning = False
            self._q.put('__enable_run__')  # re-enable via queue (Tk thread)

    def _on_stop(self):
        """Replace any running trajectory with a hold-here one (both executors)."""
        q = self._node.current_q
        if q is None:
            self._log('Stop: no /joint_states — nothing sent.')
            return
        msg = Float64MultiArray()
        msg.data = [float(v) for v in q] * 2   # 2 identical waypoints = stop here
        self._node.pub_real.publish(msg)
        self._node.pub_ghost.publish(msg)
        self._log('Stop sent (real + ghost executors hold at current pose).')

    def _on_ghost_reset(self):
        self._node.pub_ghost_reset.publish(Empty())
        self._log('Ghost snapped back to actual arm pose.')


def main(args=None):
    rclpy.init(args=args)
    node = GuiBackend()

    spin_thread = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    spin_thread.start()

    gui = TrajGui(node)
    try:
        gui.root.mainloop()
    except KeyboardInterrupt:
        pass
    finally:
        rclpy.try_shutdown()
        spin_thread.join(timeout=2.0)


if __name__ == '__main__':
    main()
