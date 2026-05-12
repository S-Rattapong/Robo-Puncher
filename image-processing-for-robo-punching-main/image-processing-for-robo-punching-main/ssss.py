import tkinter as tk
from tkinter import ttk, messagebox, simpledialog
from PIL import Image, ImageTk
import threading
import time
import cv2
import numpy as np

# Import Local Modules
from camera_handler import CameraHandler
from vision_processor import process_frame
from plc_modbus.servo import mj4r_servo 

class MinimalVisionApp:
    def __init__(self, root):
        self.root = root
        self.root.title("Vision & JOG Control (Minimal)")
        self.root.geometry("1000x700")

        # 1. Hardware Config
        self.AXIS_A = 1  # Punch
        self.AXIS_B = 3  # Base
        self.ADDR_A = 5500 + (self.AXIS_A - 1) * 40
        self.ADDR_B = 5500 + (self.AXIS_B - 1) * 40

        # 2. Objects
        self.cam = CameraHandler()
        self.servo = mj4r_servo.ServoController(ip="192.168.3.250", port=502)
        threading.Thread(target=self.servo.start, daemon=True).start()

        # 3. State Variables
        self.is_camera_running = False
        self.is_servo_moving = False
        self.hsv_lower = np.array([41, 67, 83])
        self.hsv_upper = np.array([150, 235, 255])
        self.crop_rect = None
        self.crop_mode = False

        self.setup_ui()
        self.monitor_plc()

    def setup_ui(self):
        # --- Sidebar (Control Panel) ---
        sidebar = ttk.Frame(self.root, padding=10, width=300)
        sidebar.pack(side=tk.RIGHT, fill=tk.Y)

        # Section 1: Connection & Camera
        lf_conn = ttk.LabelFrame(sidebar, text="1. Connection & Camera", padding=10)
        lf_conn.pack(fill=tk.X, pady=5)
        ttk.Button(lf_conn, text="Open Camera", command=self.open_camera_dialog).pack(fill=tk.X, pady=2)
        ttk.Button(lf_conn, text="Set Crop Area", command=self.toggle_crop).pack(fill=tk.X, pady=2)
        ttk.Button(lf_conn, text="Reset Crop", command=self.reset_crop).pack(fill=tk.X, pady=2)

        # Section 2: Vision Tuning
        lf_tune = ttk.LabelFrame(sidebar, text="2. Vision Tuning", padding=10)
        lf_tune.pack(fill=tk.X, pady=5)
        self.var_inner_r = tk.IntVar(value=94)
        self.var_outer_r = tk.IntVar(value=125)
        self.create_slider(lf_tune, "Inner R:", self.var_inner_r, 0, 300)
        self.create_slider(lf_tune, "Outer R:", self.var_outer_r, 0, 400)
        ttk.Button(lf_tune, text="Tune HSV Color", command=self.open_color_settings).pack(fill=tk.X, pady=5)

        # Section 3: Manual JOG Control
        lf_jog = ttk.LabelFrame(sidebar, text="3. JOG Control", padding=10)
        lf_jog.pack(fill=tk.X, pady=5, expand=True)
        
        ttk.Label(lf_jog, text="Step (deg):").pack()
        self.jog_deg_var = tk.DoubleVar(value=10.0)
        ttk.Entry(lf_jog, textvariable=self.jog_deg_var, justify="center").pack(fill=tk.X, pady=2)

        # JOG Axis A (Punch)
        ttk.Label(lf_jog, text="Axis A (Punch)", font=("Arial", 9, "bold")).pack(pady=(10,0))
        btn_a_frame = ttk.Frame(lf_jog)
        btn_a_frame.pack()
        ttk.Button(btn_a_frame, text="CCW (-)", command=lambda: self.jog_servo("A", -1)).pack(side=tk.LEFT)
        ttk.Button(btn_a_frame, text="CW (+)", command=lambda: self.jog_servo("A", 1)).pack(side=tk.LEFT)

        # JOG Axis B (Base)
        ttk.Label(lf_jog, text="Axis B (Base)", font=("Arial", 9, "bold")).pack(pady=(10,0))
        btn_b_frame = ttk.Frame(lf_jog)
        btn_b_frame.pack()
        ttk.Button(btn_b_frame, text="CCW (-)", command=lambda: self.jog_servo("B", -1)).pack(side=tk.LEFT)
        ttk.Button(btn_b_frame, text="CW (+)", command=lambda: self.jog_servo("B", 1)).pack(side=tk.LEFT)

        ttk.Button(lf_jog, text="SET HOME", command=self.set_home).pack(fill=tk.X, pady=15)

        # --- Main Display (Camera) ---
        display_frame = ttk.Frame(self.root, padding=10)
        display_frame.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)
        
        self.canvas = tk.Canvas(display_frame, bg="black", cursor="cross")
        self.canvas.pack(fill=tk.BOTH, expand=True)
        self.canvas.bind("<Button-1>", self.on_mouse_down)
        self.canvas.bind("<B1-Motion>", self.on_mouse_drag)
        self.canvas.bind("<ButtonRelease-1>", self.on_mouse_up)
        self.canvas.bind("<Button-3>", self.pick_color)

        # Status Bar
        self.lbl_status = ttk.Label(self.root, text="System Ready | PLC: Connecting...", relief=tk.SUNKEN, anchor=tk.W)
        self.lbl_status.pack(side=tk.BOTTOM, fill=tk.X)

    # --- Utility Functions ---
    def create_slider(self, parent, label, var, vmin, vmax):
        f = ttk.Frame(parent)
        f.pack(fill=tk.X)
        ttk.Label(f, text=label, width=8).pack(side=tk.LEFT)
        ttk.Scale(f, from_=vmin, to=vmax, variable=var, orient=tk.HORIZONTAL).pack(side=tk.LEFT, fill=tk.X, expand=True)

    def open_camera_dialog(self):
        idx = simpledialog.askinteger("Camera", "Camera Index:", initialvalue=0)
        if idx is not None and self.cam.open_camera(idx):
            self.is_camera_running = True
            self.update_video()

    def update_video(self):
        if not self.is_camera_running: return
        ret, frame = self.cam.read_frame()
        if ret:
            if self.crop_rect:
                x1, y1, x2, y2 = self.crop_rect
                frame = frame[y1:y2, x1:x2]
            
            self.current_frame = frame.copy()
            proc_frame, *_ = process_frame(frame, inner_r=self.var_inner_r.get(), 
                                           outer_r=self.var_outer_r.get(),
                                           hsv_lower=self.hsv_lower, hsv_upper=self.hsv_upper)
            
            img = cv2.cvtColor(proc_frame, cv2.COLOR_BGR2RGB)
            img = ImageTk.PhotoImage(Image.fromarray(img))
            self.canvas.create_image(0, 0, image=img, anchor=tk.NW)
            self.canvas.image = img
        self.root.after(33, self.update_video)

    def jog_servo(self, axis, direction):
        if self.is_servo_moving: return
        self.is_servo_moving = True
        
        target_axis = self.AXIS_A if axis == "A" else self.AXIS_B
        ppr = 3600 if axis == "A" else 36000
        deg = self.jog_deg_var.get() * direction
        
        def task():
            self.servo.ddrvi(ENO=True, MODE="deg", TARGET=deg, SPEED=10.0, PPR=ppr, AXIS=target_axis)
            time.sleep(0.5) # Wait for move
            self.is_servo_moving = False
        threading.Thread(target=task, daemon=True).start()

    def set_home(self):
        # ในที่นี้คือการเคลียร์ Offset ในโค้ด หรือสั่ง PLC Home
        messagebox.showinfo("Home", "Position Zeroed!")

    # --- Mouse Events for Crop & Color Pick ---
    def toggle_crop(self): self.crop_mode = True
    def reset_crop(self): self.crop_rect = None
    
    def on_mouse_down(self, e): self.start_x, self.start_y = e.x, e.y
    def on_mouse_drag(self, e):
        if self.crop_mode:
            self.canvas.delete("crop")
            self.canvas.create_rectangle(self.start_x, self.start_y, e.x, e.y, outline="red", tag="crop")
    def on_mouse_up(self, e):
        if self.crop_mode:
            self.crop_rect = (min(self.start_x, e.x), min(self.start_y, e.y), max(self.start_x, e.x), max(self.start_y, e.y))
            self.crop_mode = False

    def pick_color(self, e):
        if hasattr(self, 'current_frame'):
            hsv = cv2.cvtColor(self.current_frame, cv2.COLOR_BGR2HSV)
            pixel = hsv[e.y, e.x]
            self.hsv_lower = np.array([max(0, pixel[0]-15), 50, 50])
            self.hsv_upper = np.array([min(179, pixel[0]+15), 255, 255])

    def open_color_settings(self):
        messagebox.showinfo("HSV", f"Current HSV:\nL: {self.hsv_lower}\nU: {self.hsv_upper}")

    def monitor_plc(self):
        status = "Online" if self.servo.plc.client.is_socket_open() else "Offline"
        self.lbl_status.config(text=f"System Ready | PLC: {status} | Axis A: {self.AXIS_A} | Axis B: {self.AXIS_B}")
        self.root.after(1000, self.monitor_plc)

if __name__ == "__main__":
    root = tk.Tk()
    app = MinimalVisionApp(root)
    root.mainloop()