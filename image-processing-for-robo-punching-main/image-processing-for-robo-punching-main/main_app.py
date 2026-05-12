import tkinter as tk
from tkinter import ttk, messagebox, simpledialog
from PIL import Image, ImageTk
import threading
import time
import cv2
import numpy as np

# Import ไฟล์ Local ของเรา 
from camera_handler import CameraHandler
from vision_processor import process_frame
from plc_modbus.servo import mj4r_servo 
from timing_chart import TimingChartWindow

# 💡 [เรียกใช้โมดูล FK_app]
import FK_app

class VisionControlApp:
    def __init__(self, root):
        self.root = root
        self.root.title("Vision PLC Integration Controller (Smart Punch & Interpolation)")
        self.root.geometry("1100x850") 

        self.AXIS_A = 1  # แกนต่อย (Punch)
        self.AXIS_B = 3  # แกนฐานหมุน (Base)
        
        # คำนวณ Address ให้อัตโนมัติ (แกน 1 = 5500, แกน 2 = 5540)
        self.ADDR_A = 5500 + (self.AXIS_A - 1) * 40
        self.ADDR_B = 5500 + (self.AXIS_B - 1) * 40

        self.cam = CameraHandler()
        self.is_camera_running = False
        
        self.servo = mj4r_servo.ServoController(ip="192.168.3.250", port=502)
        threading.Thread(target=self.servo.start, daemon=True).start()
        
        self.plc_start_enabled = False
        self.is_servo_moving = False  
        
        self.current_pos_pulse_A = 0
        self.zero_pulse_offset_A = 0
        self.has_set_initial_zero = False
        
        self.hsv_lower = np.array([90,67,151])
        self.hsv_upper = np.array([140, 235, 255])
        self.current_roi_frame = None 
        
        self.current_stable_zone = None
        self.stable_zone_count = 0
        self.last_target_zone = None
        self.empty_frames_count = 0
        self.punch_angle = 57
        self.target_angle = 15 
        self.waypoints = {
        1: {"base": 0.0,   "punch": self.punch_angle},
        2: {"base": -self.target_angle,  "punch": self.punch_angle},
        3: {"base": self.target_angle, "punch": -self.punch_angle},
        4: {"base": 0, "punch": -self.punch_angle},
        5: {"base": -self.target_angle, "punch": -self.punch_angle},
        6: {"base": self.target_angle, "punch": self.punch_angle},
        }
        
        self.crop_mode = False
        self.crop_rect = None 
        self.start_x = self.start_y = 0
        
        self.cycle_start_time = 0.0
        self.chart_win = None

        self.setup_ui()
        self.start_plc_monitor()

    def setup_ui(self):
        toolbar = ttk.Frame(self.root, relief=tk.RAISED, borderwidth=1)
        toolbar.pack(side=tk.TOP, fill=tk.X)

        ttk.Button(toolbar, text="Camera Settings", command=self.open_camera_settings).pack(side=tk.LEFT, padx=5, pady=5)
        self.btn_crop = ttk.Button(toolbar, text="Set Crop Area", command=self.toggle_crop)
        self.btn_crop.pack(side=tk.LEFT, padx=5, pady=5)
        ttk.Button(toolbar, text="Reset Crop", command=self.reset_crop).pack(side=tk.LEFT, padx=5, pady=5)
        
        ttk.Button(toolbar, text="📈 Open Timing Chart", command=self.open_timing_chart).pack(side=tk.LEFT, padx=5, pady=5)
        ttk.Button(toolbar, text="🤖 Open 3D FK Monitor", command=self.open_simulation).pack(side=tk.LEFT, padx=5, pady=5)
        
        ttk.Label(toolbar, text="(Right-Click on image to Pick Color)", foreground="gray").pack(side=tk.LEFT, padx=10, pady=5)

        self.canvas = tk.Canvas(self.root, width=640, height=480, bg="black", cursor="cross")
        self.canvas.pack(side=tk.LEFT, padx=10, pady=10)
        
        self.canvas.bind("<ButtonPress-1>", self.on_mouse_down)
        self.canvas.bind("<B1-Motion>", self.on_mouse_drag)
        self.canvas.bind("<ButtonRelease-1>", self.on_mouse_up)
        self.canvas.bind("<Button-3>", self.pick_color) 

        control_frame = ttk.Frame(self.root, padding=10)
        control_frame.pack(side=tk.RIGHT, fill=tk.BOTH, expand=True)

        lf_params = ttk.LabelFrame(control_frame, text="Detection Parameters", padding=5)
        lf_params.pack(fill=tk.X, pady=2)

        self.var_inner_r = tk.IntVar(value=52)
        self.var_outer_r = tk.IntVar(value=85)
        self.var_cx = tk.IntVar(value=-30)
        self.var_cy = tk.IntVar(value=46)
        self.var_confirm_frames = tk.IntVar(value=2)

        self.create_slider(lf_params, "Inner Radius:", self.var_inner_r, 10, 300)
        self.create_slider(lf_params, "Outer Radius:", self.var_outer_r, 50, 400)
        self.create_slider(lf_params, "Center X:", self.var_cx, -200, 200)
        self.create_slider(lf_params, "Center Y:", self.var_cy, -200, 200)
        self.create_slider(lf_params, "Confirm Frames:", self.var_confirm_frames, 1, 30)

        self.lbl_hsv = ttk.Label(lf_params, text=f"HSV Range: {self.hsv_lower} - {self.hsv_upper}", font=("Arial", 8))
        self.lbl_hsv.pack(pady=2)
        ttk.Button(lf_params, text="Fine-tune HSV Range", command=self.open_color_settings).pack(fill=tk.X, pady=2)

        lf_motor = ttk.LabelFrame(control_frame, text="Servo Motor Settings (Auto Mode)", padding=5)
        lf_motor.pack(fill=tk.X, pady=2)

        # --- Axis A (Punch) ---
        ttk.Label(lf_motor, text="Axis A PPR:").grid(row=0, column=0, padx=5, pady=2, sticky="e")
        self.var_ppr_A = tk.IntVar(value=6000)
        ttk.Entry(lf_motor, textvariable=self.var_ppr_A, width=8).grid(row=0, column=1, padx=5, pady=2)

        ttk.Label(lf_motor, text="Auto Spd A:").grid(row=0, column=2, padx=5, pady=2, sticky="e")
        self.var_auto_spd_A = tk.IntVar(value=2500)
        ttk.Entry(lf_motor, textvariable=self.var_auto_spd_A, width=8).grid(row=0, column=3, padx=5, pady=2)

        # --- Axis B (Base) ---
        ttk.Label(lf_motor, text="Axis B PPR:").grid(row=1, column=0, padx=5, pady=2, sticky="e")
        self.var_ppr_B = tk.IntVar(value=36000)
        ttk.Entry(lf_motor, textvariable=self.var_ppr_B, width=8).grid(row=1, column=1, padx=5, pady=2)

        ttk.Label(lf_motor, text="Auto Spd B:").grid(row=1, column=2, padx=5, pady=2, sticky="e")
        self.var_auto_spd_B = tk.IntVar(value=25000)
        ttk.Entry(lf_motor, textvariable=self.var_auto_spd_B, width=8).grid(row=1, column=3, padx=5, pady=2)

        lf_jog = ttk.LabelFrame(control_frame, text="Manual JOG Control", padding=5)
        lf_jog.pack(fill=tk.X, pady=2)

        ttk.Label(lf_jog, text="JOG Spd A:").grid(row=0, column=0, padx=5, pady=2, sticky="e")
        self.var_jog_spd_A = tk.IntVar(value=6000)
        ttk.Entry(lf_jog, textvariable=self.var_jog_spd_A, width=8).grid(row=0, column=1, padx=5, pady=2)

        ttk.Label(lf_jog, text="JOG Spd B:").grid(row=0, column=2, padx=5, pady=2, sticky="e")
        self.var_jog_spd_B = tk.IntVar(value=36000)
        ttk.Entry(lf_jog, textvariable=self.var_jog_spd_B, width=8).grid(row=0, column=3, padx=5, pady=2)

        ttk.Label(lf_jog, text="Step (deg):").grid(row=1, column=0, padx=5, pady=2, sticky="e")
        self.jog_deg_var = tk.DoubleVar(value=10)
        ttk.Entry(lf_jog, textvariable=self.jog_deg_var, width=8).grid(row=1, column=1, padx=5, pady=2)

        ttk.Label(lf_jog, text="Axis A (Punch):").grid(row=2, column=0, padx=5, pady=2, sticky="e")
        ttk.Button(lf_jog, text="CCW (-)", command=lambda: self.jog_servo("A", -1)).grid(row=2, column=1, padx=5, pady=2)
        ttk.Button(lf_jog, text="CW (+)", command=lambda: self.jog_servo("A", 1)).grid(row=2, column=2, padx=5, pady=2)

        ttk.Label(lf_jog, text="Axis B (Base):").grid(row=3, column=0, padx=5, pady=2, sticky="e")
        ttk.Button(lf_jog, text="CCW (-)", command=lambda: self.jog_servo("B", -1)).grid(row=3, column=1, padx=5, pady=2)
        ttk.Button(lf_jog, text="CW (+)", command=lambda: self.jog_servo("B", 1)).grid(row=3, column=2, padx=5, pady=2)

        lf_plc = ttk.LabelFrame(control_frame, text="System Control & Monitor", padding=5)
        lf_plc.pack(fill=tk.X, pady=2)

        mode_frame = ttk.Frame(lf_plc)
        mode_frame.pack(fill=tk.X, pady=2)
        ttk.Label(mode_frame, text="Punch Mode:", font=("Arial", 10, "bold")).pack(side=tk.LEFT, padx=5)
        self.var_punch_mode = tk.StringVar(value="Sequential")
        ttk.Combobox(mode_frame, textvariable=self.var_punch_mode, values=["Sequential", "Interpolation"], state="readonly", width=15).pack(side=tk.LEFT)

        self.btn_plc = tk.Button(lf_plc, text="PLC START (OFF)", bg="gray", fg="white", font=("Arial", 12, "bold"), command=self.toggle_plc)
        self.btn_plc.pack(fill=tk.X, pady=2)
        
        ttk.Button(lf_plc, text="SET ZERO (HOME)", command=self.set_zero_position).pack(fill=tk.X, pady=2)

        self.var_inverse_dir = tk.BooleanVar(value=False)
        ttk.Checkbutton(lf_plc, text="Inverse Rotation Direction", variable=self.var_inverse_dir).pack(pady=2)

        self.lbl_status = ttk.Label(lf_plc, text="Status: Ready", font=("Arial", 10, "bold"))
        self.lbl_status.pack(pady=2)
        
        self.lbl_pos_A = ttk.Label(lf_plc, text="Axis A Pos: 0.0°", foreground="black")
        self.lbl_pos_A.pack(pady=2)
        
        self.lbl_pos_B = ttk.Label(lf_plc, text="Axis B Pos: 0.0°", foreground="black")
        self.lbl_pos_B.pack(pady=2)

        self.lbl_vision_time = ttk.Label(lf_plc, text="Vision Cycle Time: 0.0 ms", foreground="blue")
        self.lbl_vision_time.pack(pady=2)
        
        self.lbl_plc_time = ttk.Label(lf_plc, text="PLC Exec Time: 0.0 ms", foreground="purple")
        self.lbl_plc_time.pack(pady=2)

    def open_timing_chart(self):
        if self.chart_win is None or not self.chart_win.top.winfo_exists():
            self.chart_win = TimingChartWindow(self.root)

    def open_simulation(self):
        try:
            ppr_a = self.var_ppr_A.get()
            ppr_a = ppr_a if ppr_a > 0 else 6000
            
            ppr_b = self.var_ppr_B.get()
            ppr_b = ppr_b if ppr_b > 0 else 36000
            
            fk_app = FK_app.FKMonitor(self.root, axis_a=self.AXIS_A, axis_b=self.AXIS_B)
            
            threading.Thread(
                target=fk_app.update_from_servo, 
                args=(self.servo, ppr_a, ppr_b), 
                daemon=True
            ).start()
            
            fk_app.start()
        except Exception as e:
            messagebox.showerror("Error", f"ไม่สามารถเปิด 3D Simulation ได้: {e}")

    def create_slider(self, parent, label, variable, vmin, vmax):
        frame = ttk.Frame(parent)
        frame.pack(fill=tk.X, pady=2)
        ttk.Label(frame, text=label, width=15).pack(side=tk.LEFT)
        ttk.Scale(frame, from_=vmin, to=vmax, variable=variable, orient=tk.HORIZONTAL).pack(side=tk.LEFT, fill=tk.X, expand=True)
        ttk.Label(frame, textvariable=variable, width=5).pack(side=tk.LEFT)

    def open_camera_settings(self):
        idx = simpledialog.askinteger("Camera", "Camera Index (e.g., 0, 1):", initialvalue=1)
        if idx is not None:
            scale = simpledialog.askinteger("Scale", "Image Scale %:", initialvalue=100)
            if scale and self.cam.open_camera(idx, scale):
                self.is_camera_running = True
                self.process_video_loop()

    def set_zero_position(self):
        self.zero_pulse_offset_A = self.current_pos_pulse_A
        self.lbl_status.config(text="Status: Position Zeroed!", foreground="blue")

    def pick_color(self, event):
        if self.current_roi_frame is not None:
            x, y = event.x, event.y
            h, w = self.current_roi_frame.shape[:2]
            
            if 0 <= x < w and 0 <= y < h:
                hsv_img = cv2.cvtColor(self.current_roi_frame, cv2.COLOR_BGR2HSV)
                pixel_hsv = hsv_img[y, x]
                hue, sat, val = pixel_hsv
                self.hsv_lower = np.array([max(0, hue-15), max(50, sat-60), max(50, val-60)])
                self.hsv_upper = np.array([min(179, hue+15), 255, 255])
                self.lbl_hsv.config(text=f"HSV Range: {self.hsv_lower} - {self.hsv_upper}")

    def open_color_settings(self):
        top = tk.Toplevel(self.root)
        top.title("Adjust HSV Color Range")
        top.geometry("400x380")
        top.attributes("-topmost", True)

        var_h_min, var_s_min, var_v_min = tk.IntVar(value=self.hsv_lower[0]), tk.IntVar(value=self.hsv_lower[1]), tk.IntVar(value=self.hsv_lower[2])
        var_h_max, var_s_max, var_v_max = tk.IntVar(value=self.hsv_upper[0]), tk.IntVar(value=self.hsv_upper[1]), tk.IntVar(value=self.hsv_upper[2])

        def update_hsv(*args):
            self.hsv_lower = np.array([var_h_min.get(), var_s_min.get(), var_v_min.get()])
            self.hsv_upper = np.array([var_h_max.get(), var_s_max.get(), var_v_max.get()])
            self.lbl_hsv.config(text=f"HSV Range: {self.hsv_lower} - {self.hsv_upper}")

        for var in [var_h_min, var_s_min, var_v_min, var_h_max, var_s_max, var_v_max]:
            var.trace_add("write", update_hsv)

        frame_min = ttk.LabelFrame(top, text="Minimum Bound (Lower)", padding=10)
        frame_min.pack(fill=tk.X, padx=10, pady=5)
        self.create_slider(frame_min, "Hue Min:", var_h_min, 0, 179)
        self.create_slider(frame_min, "Sat Min:", var_s_min, 0, 255)
        self.create_slider(frame_min, "Val Min:", var_v_min, 0, 255)

        frame_max = ttk.LabelFrame(top, text="Maximum Bound (Upper)", padding=10)
        frame_max.pack(fill=tk.X, padx=10, pady=5)
        self.create_slider(frame_max, "Hue Max:", var_h_max, 0, 179)
        self.create_slider(frame_max, "Sat Max:", var_s_max, 0, 255)
        self.create_slider(frame_max, "Val Max:", var_v_max, 0, 255)

    def toggle_crop(self):
        self.crop_mode = True
        self.crop_rect = None
        self.btn_crop.config(text="Draw ROI on Image...")

    def reset_crop(self):
        self.crop_rect = None
        self.crop_mode = False
        self.btn_crop.config(text="Set Crop Area")

    def on_mouse_down(self, event):
        if self.crop_mode: self.start_x, self.start_y = event.x, event.y

    def on_mouse_drag(self, event):
        if self.crop_mode:
            self.canvas.delete("crop_rect")
            self.canvas.create_rectangle(self.start_x, self.start_y, event.x, event.y, outline="red", tag="crop_rect")

    def on_mouse_up(self, event):
        if self.crop_mode:
            end_x, end_y = event.x, event.y
            x1, x2 = min(self.start_x, end_x), max(self.start_x, end_x)
            y1, y2 = min(self.start_y, end_y), max(self.start_y, end_y)
            if x2 - x1 > 50 and y2 - y1 > 50: self.crop_rect = (x1, y1, x2, y2)
            self.crop_mode = False
            self.btn_crop.config(text="Set Crop Area")

    def process_video_loop(self):
        if not self.is_camera_running: return

        ret, frame = self.cam.read_frame()
        if ret:
            start_vision_time = time.time() 
            
            if self.crop_rect:
                x1, y1, x2, y2 = self.crop_rect
                roi_frame = frame[y1:y2, x1:x2]
            else:
                roi_frame = frame
                
            self.current_roi_frame = roi_frame.copy() 
                
            proc_frame, angle, dx, dy = process_frame(
                roi_frame, inner_r=self.var_inner_r.get(), outer_r=self.var_outer_r.get(),
                cx_offset=self.var_cx.get(), cy_offset=self.var_cy.get(),
                hsv_lower=self.hsv_lower, hsv_upper=self.hsv_upper
            )

            vision_elapsed = (time.time() - start_vision_time) * 1000
            self.lbl_vision_time.config(text=f"Vision Cycle Time: {vision_elapsed:.1f} ms")

            if proc_frame is not None:
                img = cv2.cvtColor(proc_frame, cv2.COLOR_BGR2RGB)
                img = Image.fromarray(img)
                self.photo = ImageTk.PhotoImage(image=img)
                self.canvas.create_image(0, 0, image=self.photo, anchor=tk.NW)

            if self.plc_start_enabled and not self.is_servo_moving:
                if angle is not None:
                    self.empty_frames_count = 0 
                    zone = int(((angle % 360 + 30) % 360) // 60) + 1
                    
                    if zone == self.current_stable_zone:
                        self.stable_zone_count += 1
                    else:
                        self.current_stable_zone = zone
                        self.stable_zone_count = 1
                        
                    if self.stable_zone_count >= self.var_confirm_frames.get():
                        if zone != self.last_target_zone:
                            self.last_target_zone = zone 
                            
                            self.cycle_start_time = time.time()
                            if self.chart_win and self.chart_win.top.winfo_exists():
                                self.chart_win.trigger_vision()
                                
                            self.trigger_smart_punch(zone)
                            
                        self.stable_zone_count = 0 
                        self.current_stable_zone = None
                else:
                    self.stable_zone_count = 0
                    self.current_stable_zone = None
                    self.empty_frames_count += 1
                    if self.empty_frames_count > 10: self.last_target_zone = None

        self.root.after(66, self.process_video_loop)

    def toggle_plc(self):
        self.plc_start_enabled = not self.plc_start_enabled
        if self.plc_start_enabled:
            self.btn_plc.config(text="PLC START (ON)", bg="green")
        else:
            self.btn_plc.config(text="PLC START (OFF)", bg="gray")

    def trigger_smart_punch(self, target_zone):
        if target_zone not in self.waypoints: return
        self.is_servo_moving = True
            
        # ดึงค่าเป้าหมายจาก Waypoint
        wp = self.waypoints[target_zone]
        target_base_deg = wp["base"]
        target_punch_deg = wp["punch"]

        # ดึงค่า Parameter ความเร็วและ PPR
        axis_a_ppr = self.var_ppr_A.get() or 6000
        axis_a_spd_pps = self.var_auto_spd_A.get()
        speed_a_deg_s = (axis_a_spd_pps / float(axis_a_ppr)) * 360.0

        axis_b_ppr = self.var_ppr_B.get() or 36000 
        axis_b_spd_pps = self.var_auto_spd_B.get()
        speed_b_deg_s = (axis_b_spd_pps / float(axis_b_ppr)) * 360.0
        
        self.lbl_status.config(text=f"Status: WAYPOINT Z{target_zone} (B:{target_base_deg}°, P:{target_punch_deg}°)", foreground="red")
        
        def drive_task():
            start_plc_time = time.time() 
            punch_mode = self.var_punch_mode.get()

            # --- อ่านค่าปัจจุบันเพื่อหาแกนอ้างอิงระยะ (สำหรับ Interpolation) ---
            pos_pulse_b, ok_b = self.servo.plc.read_holding_32bit(self.ADDR_B)
            cur_base_deg = (pos_pulse_b / float(axis_b_ppr)) * 360.0 if ok_b and axis_b_ppr > 0 else 0.0
            
            dist_b = abs(target_base_deg - cur_base_deg)
            dist_a = abs(target_punch_deg - 0) # จาก Home (0) ไปหาจุดเป้าหมาย

            t_b = dist_b / speed_b_deg_s if speed_b_deg_s > 0 else 0
            t_a = dist_a / speed_a_deg_s if speed_a_deg_s > 0 else 0

            # ---------------------------------------------------------
            # 📌 โหมด INTERPOLATION (ใช้ฟังก์ชัน linear_interpolation_abs ของ PLC)
            # ---------------------------------------------------------
            if punch_mode == "Interpolation":
                # เลือกแกนอ้างอิงจากแกนที่ใช้เวลา/ระยะเดินทางเยอะที่สุด เพื่อป้องกันการคำนวณ Error
                if t_b >= t_a and dist_b > 0.0001:
                    ref_ax = self.AXIS_B
                elif dist_a > 0.0001:
                    ref_ax = self.AXIS_A
                else:
                    ref_ax = self.AXIS_A
                
                commands = [
                    {"AXIS": self.AXIS_B, "TARGET": target_base_deg, "MODE": "deg", "SPEED": speed_b_deg_s, "PPR": axis_b_ppr},
                    {"AXIS": self.AXIS_A, "TARGET": target_punch_deg, "MODE": "deg", "SPEED": speed_a_deg_s, "PPR": axis_a_ppr}
                ]
                
                # เรียกใช้งาน Synchronized Interpolation (ฟังก์ชันนี้เป็น Blocking thread จะรอจนกว่าจะวิ่งเสร็จ)
                self.servo.linear_interpolation_abs(commands=commands, ref_axis=ref_ax)
                
                # หลังจาก Synchronized Move เสร็จแล้ว ดึงแกนต่อย (Axis A) กลับไปที่ Home (0°)
                self.servo.ddrva(ENO=True, MODE="deg", TARGET=0, SPEED=speed_a_deg_s, PPR=axis_a_ppr, AXIS=self.AXIS_A, REPORT=False)

            # ---------------------------------------------------------
            # 📌 โหมด SEQUENTIAL (หมุนฐานให้ถึงเป้าหมายก่อน แล้วค่อยต่อย)
            # ---------------------------------------------------------
            else:
                # 1. หมุนฐานไปที่มุมของ Waypoint
                self.servo.ddrva(ENO=True, MODE="deg", TARGET=target_base_deg, SPEED=speed_b_deg_s, PPR=axis_b_ppr, AXIS=self.AXIS_B)
                time.sleep(t_b + 0.15)
                
                # 2. ต่อยตามระยะของ Waypoint
                self.servo.ddrva(ENO=True, MODE="deg", TARGET=target_punch_deg, SPEED=speed_a_deg_s, PPR=axis_a_ppr, AXIS=self.AXIS_A)
                time.sleep(t_a + 0.15)
                
                # 3. ดึงกลับ
                self.servo.ddrva(ENO=True, MODE="deg", TARGET=0, SPEED=speed_a_deg_s, PPR=axis_a_ppr, AXIS=self.AXIS_A)
                time.sleep(t_a + 0.15)
            
            # จบ Cycle
            self.is_servo_moving = False
            self.root.after(0, lambda: self.lbl_status.config(text="Status: Ready", foreground="green"))
            
        threading.Thread(target=drive_task, daemon=True).start()

    def jog_servo(self, target_axis, direction):
        if self.is_servo_moving: return
        self.is_servo_moving = True
            
        if target_axis == "A":
            actual_axis = self.AXIS_A
            ppr_val = self.var_ppr_A.get()
            if ppr_val <= 0: ppr_val = 6000
            jog_spd_pps = self.var_jog_spd_A.get()
        else:
            actual_axis = self.AXIS_B
            ppr_val = self.var_ppr_B.get()
            if ppr_val <= 0: ppr_val = 36000
            jog_spd_pps = self.var_jog_spd_B.get()
            
        if self.chart_win and self.chart_win.top.winfo_exists():
            if target_axis == "A":
                self.chart_win.set_servo_a_active(True)
            else:
                self.chart_win.set_servo_b_active(True)
        
        speed_deg_s = (jog_spd_pps / float(ppr_val)) * 360.0
        step_deg = self.jog_deg_var.get() * direction
        cmd_deg = -step_deg if self.var_inverse_dir.get() else step_deg
        
        dir_text = "CW" if direction == 1 else "CCW"
        self.lbl_status.config(text=f"Status: JOG AXIS {target_axis} {dir_text} {abs(step_deg)}°", foreground="orange")
        
        def jog_task():
            start_plc_time = time.time()
            self.servo.ddrvi(ENO=True, MODE="deg", TARGET=cmd_deg, SPEED=speed_deg_s, PPR=ppr_val, AXIS=actual_axis, REPORT=False)
            
            t_jog = abs(step_deg) / speed_deg_s if speed_deg_s > 0 else 0
            time.sleep(t_jog + 0.15)
            
            plc_elapsed = (time.time() - start_plc_time) * 1000
            
            if self.chart_win and self.chart_win.top.winfo_exists():
                if target_axis == "A":
                    self.chart_win.set_servo_a_active(False)
                else:
                    self.chart_win.set_servo_b_active(False)
                
            self.root.after(0, lambda: self.lbl_plc_time.config(text=f"PLC Exec Time: {plc_elapsed:.1f} ms"))
            self.root.after(0, lambda: self.lbl_status.config(text="Status: Ready", foreground="green"))
            self.is_servo_moving = False
            
        threading.Thread(target=jog_task, daemon=True).start()

    def start_plc_monitor(self):
        if self.servo.plc and self.servo.plc.client and self.servo.plc.client.is_socket_open():
            pos_val_A, pos_ok_A = self.servo.plc.read_holding_32bit(self.ADDR_A)
            if pos_ok_A:
                self.current_pos_pulse_A = pos_val_A
                if not self.has_set_initial_zero:
                    self.zero_pulse_offset_A = pos_val_A
                    self.has_set_initial_zero = True
                    
                ppr_val_A = self.var_ppr_A.get()
                if ppr_val_A <= 0: ppr_val_A = 6000
                current_relative_pulse = pos_val_A - self.zero_pulse_offset_A
                current_deg_A = (current_relative_pulse / float(ppr_val_A)) * 360.0
                self.lbl_pos_A.config(text=f"Axis A Pos: {current_deg_A:.1f}° (Raw Pulse: {pos_val_A})")
            
            pos_val_B, pos_ok_B = self.servo.plc.read_holding_32bit(self.ADDR_B)
            if pos_ok_B:
                ppr_val_B = self.var_ppr_B.get()
                if ppr_val_B <= 0: ppr_val_B = 36000
                current_deg_B = (pos_val_B / float(ppr_val_B)) * 360.0
                self.lbl_pos_B.config(text=f"Axis B Pos: {current_deg_B:.1f}° (Raw Pulse: {pos_val_B})")
                
        self.root.after(100, self.start_plc_monitor)

    def on_closing(self):
        self.cam.release()
        self.root.destroy()

if __name__ == "__main__":
    root = tk.Tk()
    app = VisionControlApp(root)
    root.protocol("WM_DELETE_WINDOW", app.on_closing)
    root.mainloop()