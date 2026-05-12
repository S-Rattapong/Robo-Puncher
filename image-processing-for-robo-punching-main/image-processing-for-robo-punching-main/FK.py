import numpy as np
import matplotlib.pyplot as plt
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
from mpl_toolkits.mplot3d import Axes3D
import tkinter as tk
from tkinter import font
import time

# ==========================================
# 1. CONFIGURATION (Unit: cm)
# ==========================================
L1 = 0            # Base Height
L2 = 0.0          # Shaft Length
L3 = 91.2         # Propeller Width
L4 = 25.0         # Arm Length
R_ARM = L3 / 2.0  

class FKMonitor:
    def __init__(self):
        # --- Variables ---
        self.target_t1, self.target_t2 = 0.0, 0.0
        self.current_t1, self.current_t2 = 0.0, 0.0
        
        # --- THEME COLORS ---
        self.BG_MAIN = '#181818'
        self.BG_CARD = '#252526'
        self.FG_TEXT = '#E0E0E0'
        self.HL_CYAN = '#00E5FF'
        self.HL_ORANGE = '#FF9800'
        self.HL_YELLOW = '#FFEA00'
        self.HL_GREEN = '#00E676'

        # --- TKINTER SETUP ---
        self.root = tk.Tk()
        self.root.title("MJ4R Kinematics Dashboard")
        self.root.geometry("1280x720")
        self.root.configure(bg=self.BG_MAIN)
        self.root.protocol("WM_DELETE_WINDOW", self.on_closing)

        # Fonts
        self.font_title = font.Font(family="Helvetica", size=18, weight="bold")
        self.font_header = font.Font(family="Helvetica", size=11, weight="bold")
        self.font_mono = font.Font(family="Consolas", size=14)

        # --- LAYOUT FRAMES ---
        self.left_panel = tk.Frame(self.root, bg=self.BG_MAIN, width=320)
        self.left_panel.pack(side=tk.LEFT, fill=tk.Y, padx=20, pady=20)
        self.left_panel.pack_propagate(False) # ล็อคความกว้าง

        self.right_panel = tk.Frame(self.root, bg=self.BG_MAIN)
        self.right_panel.pack(side=tk.RIGHT, fill=tk.BOTH, expand=True)

        # --- BUILD LEFT PANEL (DASHBOARD) ---
        self._build_dashboard()

        # --- BUILD RIGHT PANEL (3D MATPLOTLIB) ---
        self._setup_3d_environment()

    def _build_dashboard(self):
        # 1. Title
        tk.Label(self.left_panel, text="FORWARD KINEMATICS", font=self.font_title, bg=self.BG_MAIN, fg="white").pack(anchor="w", pady=(0, 2))
        tk.Label(self.left_panel, text="REAL-TIME MONITOR", font=self.font_header, bg=self.BG_MAIN, fg=self.HL_CYAN).pack(anchor="w", pady=(0, 20))

        # 2. StringVars for updating text
        self.str_t1 = tk.StringVar(value=" 0.00°")
        self.str_t2 = tk.StringVar(value=" 0.00°")
        self.str_p3 = tk.StringVar(value="X:  0.00\nY:  0.00\nZ:  0.00")
        self.str_p4 = tk.StringVar(value="X:  0.00\nY:  0.00\nZ:  0.00")

        # 3. Helper function to create cards
        def create_card(parent, title, text_var, color):
            card = tk.Frame(parent, bg=self.BG_CARD, padx=15, pady=15)
            card.pack(fill=tk.X, pady=8)
            tk.Label(card, text=title, font=self.font_header, bg=self.BG_CARD, fg=color).pack(anchor="w", pady=(0, 10))
            if isinstance(text_var, list):
                # สำหรับ Input Axes (มี 2 บรรทัด)
                frame = tk.Frame(card, bg=self.BG_CARD)
                frame.pack(fill=tk.X)
                tk.Label(frame, text="Axis 1 (Pan) :", font=self.font_mono, bg=self.BG_CARD, fg=self.FG_TEXT).pack(side=tk.LEFT)
                tk.Label(frame, textvariable=text_var[0], font=self.font_mono, bg=self.BG_CARD, fg=self.HL_CYAN).pack(side=tk.RIGHT)
                
                frame2 = tk.Frame(card, bg=self.BG_CARD)
                frame2.pack(fill=tk.X, pady=(5,0))
                tk.Label(frame2, text="Axis 2 (Roll):", font=self.font_mono, bg=self.BG_CARD, fg=self.FG_TEXT).pack(side=tk.LEFT)
                tk.Label(frame2, textvariable=text_var[1], font=self.font_mono, bg=self.BG_CARD, fg=self.HL_CYAN).pack(side=tk.RIGHT)
            else:
                # สำหรับ XYZ
                tk.Label(card, textvariable=text_var, font=self.font_mono, bg=self.BG_CARD, fg=self.FG_TEXT, justify=tk.LEFT).pack(anchor="w")

        # Create Cards
        create_card(self.left_panel, "⚙️ AXIS ANGLES", [self.str_t1, self.str_t2], "white")
        create_card(self.left_panel, "🔸 P3 (LEFT ARM) [cm]", self.str_p3, self.HL_ORANGE)
        create_card(self.left_panel, "🔸 P4 (RIGHT ARM) [cm]", self.str_p4, self.HL_YELLOW)

        # 4. View Control Buttons
        view_frame = tk.Frame(self.left_panel, bg=self.BG_MAIN)
        view_frame.pack(fill=tk.X, pady=20)
        
        tk.Label(view_frame, text="CAMERA VIEW", font=self.font_header, bg=self.BG_MAIN, fg="#888888").pack(anchor="w", pady=(0, 10))
        
        btn_frame = tk.Frame(view_frame, bg=self.BG_MAIN)
        btn_frame.pack(fill=tk.X)

        btn_style = {"font": self.font_header, "bg": "#333", "fg": "white", "activebackground": "#555", "activeforeground": "white", "relief": "flat", "width": 6}
        
        tk.Button(btn_frame, text="TOP", command=lambda: self.ax_3d.view_init(elev=90, azim=-90), **btn_style).pack(side=tk.LEFT, padx=(0, 5))
        tk.Button(btn_frame, text="FRONT", command=lambda: self.ax_3d.view_init(elev=0, azim=-90), **btn_style).pack(side=tk.LEFT, padx=5)
        tk.Button(btn_frame, text="SIDE", command=lambda: self.ax_3d.view_init(elev=0, azim=0), **btn_style).pack(side=tk.LEFT, padx=5)
        
        btn_3d_style = btn_style.copy()
        btn_3d_style.update({"bg": self.HL_CYAN, "fg": "#000", "activebackground": "#00B8D4"})
        tk.Button(btn_frame, text="3D", command=lambda: self.ax_3d.view_init(elev=35, azim=-45), **btn_3d_style).pack(side=tk.RIGHT)

    def _setup_3d_environment(self):
        # Create Matplotlib Figure
        self.fig = plt.figure(facecolor=self.BG_MAIN)
        self.ax_3d = self.fig.add_subplot(111, projection='3d', facecolor=self.BG_MAIN)
        
        # Embed in Tkinter
        self.canvas = FigureCanvasTkAgg(self.fig, master=self.right_panel)
        self.canvas.get_tk_widget().pack(fill=tk.BOTH, expand=True)

        # 3D Grid & Structure
        xx, yy = np.meshgrid(np.linspace(-60, 60, 10), np.linspace(-60, 60, 10))
        self.ax_3d.plot_wireframe(xx, yy, np.zeros_like(xx), color='#333333', lw=0.5)
        
        self.ax_3d.plot([-60, 60], [0, 0], [0, 0], color='#555555', lw=1, linestyle='--')
        self.ax_3d.plot([0, 0], [-60, 60], [0, 0], color='#555555', lw=1, linestyle='--')
        self.ax_3d.plot([0, 0], [0, 0], [0, 80], color='#555555', lw=1, linestyle='--')

        # Robot Elements (Pre-allocate)
        self.line_base, = self.ax_3d.plot([], [], [], color=self.HL_CYAN, lw=8, solid_capstyle='round')
        self.line_link1, = self.ax_3d.plot([], [], [], color=self.HL_GREEN, lw=6, solid_capstyle='round')
        self.line_cross, = self.ax_3d.plot([], [], [], color='#FF1744', lw=5)
        
        self.line_arm_left, = self.ax_3d.plot([], [], [], color='#FFFFFF', lw=3)
        self.line_arm_right, = self.ax_3d.plot([], [], [], color='#FFFFFF', lw=3)
        
        self.drop_left, = self.ax_3d.plot([], [], [], color=self.HL_ORANGE, linestyle=':', alpha=0.6, lw=1.5)
        self.drop_right, = self.ax_3d.plot([], [], [], color=self.HL_YELLOW, linestyle=':', alpha=0.6, lw=1.5)

        self.scatter_left = self.ax_3d.scatter([], [], [], color=self.HL_ORANGE, s=150, edgecolors='white', zorder=5)
        self.scatter_right = self.ax_3d.scatter([], [], [], color=self.HL_YELLOW, s=150, edgecolors='white', zorder=5)

        self.ax_3d.set_xlim(-60, 60)
        self.ax_3d.set_ylim(-60, 60)
        self.ax_3d.set_zlim(0, 80)
        self.ax_3d.set_axis_off()
        self.ax_3d.view_init(elev=35, azim=-45) # Default View

    def calculate_fk(self, theta1, theta2):
        pan = np.radians(theta1)
        roll = np.radians(theta2)
        
        c1, s1 = np.cos(pan), np.sin(pan)
        c2, s2 = np.cos(roll), np.sin(roll)
        
        R1 = np.array([[c1, -s1, 0], [s1, c1, 0], [0, 0, 1]])
        R2 = np.array([[1, 0, 0], [0, c2, -s2], [0, s2, c2]])
        
        v_base = np.array([0, 0, L1])
        v_shaft = np.array([L2, 0, 0])
        
        def tf(v_local): return v_base + (R1 @ (v_shaft + (R2 @ v_local)))

        p0 = np.array([0,0,0])
        p1 = v_base
        p2 = tf(np.array([0,0,0]))
        e3 = tf(np.array([0, R_ARM, 0]))
        p3 = tf(np.array([L4, R_ARM, 0]))
        e4 = tf(np.array([0, -R_ARM, 0]))
        p4 = tf(np.array([L4, -R_ARM, 0]))
        
        return p0, p1, p2, e3, e4, p3, p4

    def update_from_servo(self, servo_controller, ppr=3600):
        """ ฟังก์ชันรันเบื้องหลังเพื่อดึงค่าจาก PLC """
        pulse_per_degree = ppr / 360.0
        print(f">> FK Monitor: Reading position (PPR={ppr}) ...")
        
        while True:
            try:
                pos1 = servo_controller.current_position(axis=1)
                pos2 = servo_controller.current_position(axis=2)
                
                if pos1 is not None and pos2 is not None:
                    self.target_t1 = pos1 / pulse_per_degree
                    self.target_t2 = pos2 / pulse_per_degree/10
            except Exception:
                pass
            time.sleep(0.02) 

    def _draw_frame(self):
        """ อัปเดต GUI และ 3D (เรียกซ้ำผ่าน Tkinter after) """
        # 1. EMA Smoothing (ทำให้สมูทขึ้นมาก)
        smoothing_factor = 0.3
        self.current_t1 += (self.target_t1 - self.current_t1) * smoothing_factor
        self.current_t2 += (self.target_t2 - self.current_t2) * smoothing_factor
        
        t1 = self.current_t1
        t2 = self.current_t2
        
        p0, p1, p2, e3, e4, p3, p4 = self.calculate_fk(t1, t2)
        
        # 2. อัปเดตข้อความใน Tkinter
        self.str_t1.set(f"{t1:>7.2f}°")
        self.str_t2.set(f"{t2:>7.2f}°")
        self.str_p3.set(f"X: {p3[0]:>7.2f}\nY: {p3[1]:>7.2f}\nZ: {p3[2]:>7.2f}")
        self.str_p4.set(f"X: {p4[0]:>7.2f}\nY: {p4[1]:>7.2f}\nZ: {p4[2]:>7.2f}")
        
        # 3. อัปเดตเส้นและจุดใน 3D Plot
        self.line_base.set_data_3d([p0[0], p1[0]], [p0[1], p1[1]], [p0[2], p1[2]])
        self.line_link1.set_data_3d([p1[0], p2[0]], [p1[1], p2[1]], [p1[2], p2[2]])
        self.line_cross.set_data_3d([e3[0], e4[0]], [e3[1], e4[1]], [e3[2], e4[2]])
        
        self.line_arm_left.set_data_3d([e3[0], p3[0]], [e3[1], p3[1]], [e3[2], p3[2]])
        self.line_arm_right.set_data_3d([e4[0], p4[0]], [e4[1], p4[1]], [e4[2], p4[2]])
        
        self.drop_left.set_data_3d([p3[0], p3[0]], [p3[1], p3[1]], [0, p3[2]])
        self.drop_right.set_data_3d([p4[0], p4[0]], [p4[1], p4[1]], [0, p4[2]])
        
        self.scatter_left._offsets3d = ([p3[0]], [p3[1]], [p3[2]])
        self.scatter_right._offsets3d = ([p4[0]], [p4[1]], [p4[2]])

        # 4. สั่งวาด Canvas ใหม่แบบลดภาระ CPU
        self.canvas.draw_idle()

        # สั่งให้ฟังก์ชันนี้ทำงานซ้ำทุกๆ 16ms (~60 FPS)
        self.root.after(16, self._draw_frame)

    def start(self, interval_ms=16):
        """ เริ่มการทำงานของ GUI หลัก """
        # สั่งให้เริ่มวาดเฟรมแรก
        self.root.after(16, self._draw_frame)
        # เปิดหน้าต่างโปรแกรม
        self.root.mainloop()

    def on_closing(self):
        """ จัดการเมื่อกดปุ่ม X ปิดโปรแกรม """
        self.root.destroy()
        self.root.quit()

if __name__ == "__main__":
    print(">> FK.py is a module and should be imported into your main control script.")