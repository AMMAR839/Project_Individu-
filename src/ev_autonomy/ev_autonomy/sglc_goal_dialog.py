"""Confirm RViz indoor picks after the first SGLC leg."""

import tkinter as tk
from tkinter import ttk

from geometry_msgs.msg import PoseStamped
import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from std_srvs.srv import Trigger


class IndoorGoalDialog(Node):
    def __init__(self, window):
        super().__init__('sglc_goal_dialog')
        self.window = window
        self.phase = ''
        self.pending = None
        self.client = self.create_client(Trigger, '/navigation/sglc_indoor_confirm')
        self.create_subscription(String, '/navigation/sglc_phase', self.update_phase, 1)
        self.create_subscription(PoseStamped, '/navigation/sglc_indoor_preview', self.show_pick, 1)
        window.title('Tujuan di dalam SGLC')
        window.protocol('WM_DELETE_WINDOW', window.iconify)
        panel = ttk.Frame(window, padding=16)
        panel.pack(fill='both', expand=True)
        self.message = tk.StringVar()
        ttk.Label(panel, textvariable=self.message, wraplength=310).pack(anchor='w')
        self.button = ttk.Button(panel, text='Konfirmasi tujuan', command=self.confirm, state='disabled')
        self.button.pack(anchor='e', pady=(12, 0))
        window.after(50, self.poll)

    def update_phase(self, msg):
        if self.phase == msg.data:
            return
        self.phase = msg.data
        self.button.configure(state='disabled')
        if self.phase == 'SGLC_PILIH_TUJUAN':
            self.message.set('Klik Publish Point di RViz, lalu pilih titik pada garis hijau di lorong.')
            self.window.deiconify()
            self.window.lift()
        elif self.phase == 'SGLC_LORONG':
            self.message.set('Kursi sedang menuju tujuan di lorong.')
        elif self.phase == 'SGLC_SELESAI':
            self.message.set('Tujuan di lorong tercapai.')

    def show_pick(self, msg):
        if self.phase != 'SGLC_PILIH_TUJUAN':
            return
        if msg.header.frame_id == 'map':
            p = msg.pose.position
            self.message.set(f'Tujuan dipilih di X {p.x:.2f}, Y {p.y:.2f} m.')
            self.button.configure(state='normal')
        else:
            self.message.set('Pilih titik pada garis hijau di RViz.')
            self.button.configure(state='disabled')

    def confirm(self):
        if not self.client.service_is_ready():
            self.message.set('Menunggu layanan Nav2 untuk konfirmasi.')
        elif self.pending is None:
            self.button.configure(state='disabled')
            self.pending = self.client.call_async(Trigger.Request())

    def poll(self):
        if not rclpy.ok():
            self.window.quit()
            return
        rclpy.spin_once(self, timeout_sec=0)
        if self.pending is not None and self.pending.done():
            result, self.pending = self.pending, None
            if result.exception() is not None:
                self.message.set('Konfirmasi gagal. Pilih kembali titik pada garis hijau.')
            else:
                response = result.result()
                self.message.set(response.message)
                if not response.success and self.phase == 'SGLC_PILIH_TUJUAN':
                    self.button.configure(state='normal')
        self.window.after(50, self.poll)


def main():
    rclpy.init()
    window = tk.Tk()
    window.withdraw()
    node = IndoorGoalDialog(window)
    try:
        window.mainloop()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        window.destroy()
        rclpy.try_shutdown()
