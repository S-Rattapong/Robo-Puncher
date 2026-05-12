import tkinter as tk
from tkinter import ttk
import time
import numpy as np
import matplotlib
matplotlib.use("TkAgg")
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
import matplotlib.pyplot as plt

class TimingChartWindow:
    def __init__(self, parent):
        self.top = tk.Toplevel(parent)
        self.top.title("Live Timing Chart Analyzer (Dual Axis)")
        self.top.geometry("850x550")
        self.top.attributes("-topmost", True)
        
        # UI Elements
        self.lbl_summary = ttk.Label(self.top, text="Waiting for first cycle...", font=("Arial", 12, "bold"), foreground="blue")
        self.lbl_summary.pack(pady=5)
        
        # Plot Setup
        self.fig, self.ax = plt.subplots(figsize=(8, 5), facecolor='#202020')
        self.ax.set_facecolor('#303030')
        
        self.canvas = FigureCanvasTkAgg(self.fig, master=self.top)
        self.canvas.get_tk_widget().pack(fill=tk.BOTH, expand=True)
        
        # Data Arrays (Store last 100 points ~ 5 seconds at 50ms)
        self.max_points = 100
        self.times = np.zeros(self.max_points)
        self.vision_sig = np.zeros(self.max_points) + 6  # Offset Y = 6
        self.servo_b_sig = np.zeros(self.max_points) + 4 # Offset Y = 4 (Base)
        self.servo_a_sig = np.zeros(self.max_points) + 2 # Offset Y = 2 (Punch)
        self.done_sig = np.zeros(self.max_points)        # Offset Y = 0
        
        # Signals lines (Step graph for logic analyzer feel)
        self.line_v, = self.ax.plot(self.times, self.vision_sig, color='cyan', drawstyle='steps-post', lw=2)
        self.line_sb, = self.ax.plot(self.times, self.servo_b_sig, color='#FF9800', drawstyle='steps-post', lw=2) # Orange
        self.line_sa, = self.ax.plot(self.times, self.servo_a_sig, color='#FFEA00', drawstyle='steps-post', lw=2) # Yellow
        self.line_d, = self.ax.plot(self.times, self.done_sig, color='#00ffaa', drawstyle='steps-post', lw=2)     # Green
        
        # Axis Settings
        self.ax.set_ylim(-1, 8)
        self.ax.set_yticks([0, 2, 4, 6])
        self.ax.set_yticklabels(['Cycle Done', 'Servo A (Punch)', 'Servo B (Base)', 'Vision Detect'], color='white')
        self.ax.tick_params(axis='x', colors='white')
        self.ax.grid(True, color='gray', linestyle=':', alpha=0.5)
        
        # State Variables (Thread-safe flags)
        self.start_time = time.time()
        self.vision_flag = 0
        self.servo_a_state = 0
        self.servo_b_state = 0
        self.done_flag = 0
        
        # Start Loop
        self.update_loop()

    # --- Methods to trigger signals from Main App ---
    def trigger_vision(self):
        self.vision_flag = 1
        
    def set_servo_a_active(self, is_active):
        self.servo_a_state = 1 if is_active else 0

    def set_servo_b_active(self, is_active):
        self.servo_b_state = 1 if is_active else 0
        
    def trigger_done(self, cycle_time_ms):
        self.done_flag = 1
        self.top.after(0, lambda: self.lbl_summary.config(
            text=f"✅ Last Cycle Completed | Total Time: {cycle_time_ms:.1f} ms", foreground="green"))

    # --- Real-time Plot Update Loop ---
    def update_loop(self):
        if not self.top.winfo_exists():
            return 
            
        current_t = time.time() - self.start_time
        
        self.times = np.roll(self.times, -1)
        self.times[-1] = current_t
        
        self.vision_sig = np.roll(self.vision_sig, -1)
        self.vision_sig[-1] = self.vision_flag + 6
        if self.vision_flag == 1: self.vision_flag = 0 
        
        self.servo_b_sig = np.roll(self.servo_b_sig, -1)
        self.servo_b_sig[-1] = self.servo_b_state + 4
        
        self.servo_a_sig = np.roll(self.servo_a_sig, -1)
        self.servo_a_sig[-1] = self.servo_a_state + 2
        
        self.done_sig = np.roll(self.done_sig, -1)
        self.done_sig[-1] = self.done_flag + 0
        if self.done_flag == 1: self.done_flag = 0 
        
        self.line_v.set_data(self.times, self.vision_sig)
        self.line_sb.set_data(self.times, self.servo_b_sig)
        self.line_sa.set_data(self.times, self.servo_a_sig)
        self.line_d.set_data(self.times, self.done_sig)
        
        self.ax.set_xlim(self.times[0], self.times[-1] + 0.1)
        self.canvas.draw_idle()
        
        self.top.after(50, self.update_loop)