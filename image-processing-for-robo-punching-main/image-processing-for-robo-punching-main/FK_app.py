import numpy as np
import matplotlib.pyplot as plt
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
from mpl_toolkits.mplot3d import Axes3D
import tkinter as tk
from tkinter import font
import time

# ==========================================
# CONFIGURATION (Unit: cm)
# ==========================================
L1 = 0            # Base Height
L2 = 0.0          # Shaft Length
L3 = 91.2         # Propeller Width
L4 = 25.0         # Arm Length
R_ARM = L3 / 2.0  

class FKMonitor:
    def __init__(self, master=None, axis_a=1, axis_b=3):
        self.target_t1, self.target_t2 = 0.0, 0.0
        self.current_t1, self.current_t2 = 0.0, 0.0
        
        # รับค่าหมายเลขแกนมาจาก Main App
        self.AXIS_A = axis_a
        self.AXIS_B = axis_b
        
        # คำนวณ Address ของ PLC ให้ตรงกับแกนที่ส่งมา
        self.ADDR_A = 5500 + (self.AXIS_A - 1) * 40
        self.ADDR_B = 5500 + (self.AXIS_B - 1) * 40
        
        self.BG_MAIN = '#181818'
        self.BG_CARD = '#252526'
        self.FG_TEXT = '#E0E0E0'
        self.HL_CYAN = '#00E5FF'
        self.HL_ORANGE = '#FF9800'
        self.HL_YELLOW = '#FFEA00'
        self.HL_GREEN = '#00E676'

        self.is_toplevel = (master is not None)
        self.root = tk.Toplevel(master) if self.is_toplevel else tk.Tk()
        
        self.root.title("MJ4R Kinematics Dashboard")
        self.root.geometry("1280x720")
        self.root.configure(bg=self.BG_MAIN)
        self.root.protocol("WM_DELETE_WINDOW", self.on_closing)

        self.font_title = font.Font(family="Helvetica", size=18, weight="bold")
        self.font_header = font.Font(family="Helvetica", size=11, weight="bold")
        self.font_mono = font.Font(family="Consolas", size=14)

        self.left_panel = tk.Frame(self.root, bg=self.BG_MAIN, width=320)
        self.left_panel.pack(side=tk.LEFT, fill=tk.Y, padx=20, pady=20)
        self.left_panel.pack_propagate(False)

        self.right_panel = tk.Frame(self.root, bg=self.BG_MAIN)
        self.right_panel.pack(side=tk.RIGHT, fill=tk.BOTH, expand=True)

        self._build_dashboard()
        self._setup_3d_environment()

    def _build_dashboard(self):
        tk.Label(self.left_panel, text="FORWARD KINEMATICS", font=self.font_title, bg=self.BG_MAIN, fg="white").pack(anchor="w", pady=(0, 2))
        tk.Label(self.left_panel, text="REAL-TIME MONITOR", font=self.font_header, bg=self.BG_MAIN, fg=self.HL_CYAN).pack(anchor="w", pady=(0, 20))

        self.str_tA = tk.StringVar(value=" 0.00°")
        self.str_tB = tk.StringVar(value=" 0.00°")
        self.str_p3 = tk.StringVar(value="X:  0.00\nY:  0.00\nZ:  0.00")
        self.str_p4 = tk.StringVar(value="X:  0.00\nY:  0.00\nZ:  0.00")

        def create_card(parent, title, text_var, color):
            card = tk.Frame(parent, bg=self.BG_CARD, padx=15, pady=15)
            card.pack(fill=tk.X, pady=8)
            tk.Label(card, text=title, font=self.font_header, bg=self.BG_CARD, fg=color).pack(anchor="w", pady=(0, 10))
            if isinstance(text_var, list):
                frame = tk.Frame(card, bg=self.BG_CARD)
                frame.pack(fill=tk.X)
                
                # 💡 อัปเดตข้อความใน UI ให้ตรงกับแกนที่สลับ
                tk.Label(frame, text="Axis A (Base):", font=self.font_mono, bg=self.BG_CARD, fg=self.FG_TEXT).pack(side=tk.LEFT)
                tk.Label(frame, textvariable=text_var[0], font=self.font_mono, bg=self.BG_CARD, fg=self.HL_CYAN).pack(side=tk.RIGHT)
                
                frame2 = tk.Frame(card, bg=self.BG_CARD)
                frame2.pack(fill=tk.X, pady=(5,0))
                tk.Label(frame2, text="Axis B (Punch):", font=self.font_mono, bg=self.BG_CARD, fg=self.FG_TEXT).pack(side=tk.LEFT)
                tk.Label(frame2, textvariable=text_var[1], font=self.font_mono, bg=self.BG_CARD, fg=self.HL_CYAN).pack(side=tk.RIGHT)
            else:
                tk.Label(card, textvariable=text_var, font=self.font_mono, bg=self.BG_CARD, fg=self.FG_TEXT, justify=tk.LEFT).pack(anchor="w")

        create_card(self.left_panel, "⚙️ AXIS ANGLES", [self.str_tA, self.str_tB], "white")
        create_card(self.left_panel, "🔸 P3 (LEFT ARM) [cm]", self.str_p3, self.HL_ORANGE)
        create_card(self.left_panel, "🔸 P4 (RIGHT ARM) [cm]", self.str_p4, self.HL_YELLOW)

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
        self.fig = plt.figure(facecolor=self.BG_MAIN)
        self.ax_3d = self.fig.add_subplot(111, projection='3d', facecolor=self.BG_MAIN)
        
        self.canvas = FigureCanvasTkAgg(self.fig, master=self.right_panel)
        self.canvas.get_tk_widget().pack(fill=tk.BOTH, expand=True)

        xx, yy = np.meshgrid(np.linspace(-60, 60, 10), np.linspace(-60, 60, 10))
        self.ax_3d.plot_wireframe(xx, yy, np.zeros_like(xx), color='#333333', lw=0.5)
        
        self.ax_3d.plot([-60, 60], [0, 0], [0, 0], color='#555555', lw=1, linestyle='--')
        self.ax_3d.plot([0, 0], [-60, 60], [0, 0], color='#555555', lw=1, linestyle='--')
        self.ax_3d.plot([0, 0], [0, 0], [0, 80], color='#555555', lw=1, linestyle='--')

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
        self.ax_3d.view_init(elev=35, azim=-45)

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

    def update_from_servo(self, servo_controller, ppr_A=3600, ppr_B=36000):
        print(f">> FK Monitor: Reading from ADDR_A={self.ADDR_A} (Base), ADDR_B={self.ADDR_B} (Punch)")
        while True:
            if not self.root.winfo_exists(): 
                break 
                
            try:
                if servo_controller.plc and servo_controller.plc.client and servo_controller.plc.client.is_socket_open():
                    posA, okA = servo_controller.plc.read_holding_32bit(self.ADDR_A) 
                    posB, okB = servo_controller.plc.read_holding_32bit(self.ADDR_B) 
                    
                    if okA and okB:
                        # 💡 สลับแกนตรงนี้: 
                        # ให้ Axis A เป็นฐานหมุน (Pan -> target_t1)
                        # ให้ Axis B เป็นแกนต่อย (Roll -> target_t2)
                        self.target_t1 = (posA / float(ppr_A)) * 360.0 
                        self.target_t2 = (posB / float(ppr_B)) * 360.0 
            except Exception:
                pass
            time.sleep(0.05) 

    def _draw_frame(self):
        if not self.root.winfo_exists(): return

        smoothing_factor = 0.3
        self.current_t1 += (self.target_t1 - self.current_t1) * smoothing_factor
        self.current_t2 += (self.target_t2 - self.current_t2) * smoothing_factor
        
        t1 = self.current_t1
        t2 = self.current_t2
        
        p0, p1, p2, e3, e4, p3, p4 = self.calculate_fk(t1, t2)
        
        # 💡 อัปเดตข้อความใน UI: tA คือค่าของ t1(ฐาน), tB คือค่าของ t2(หมัด)
        self.str_tA.set(f"{t1:>7.2f}°")
        self.str_tB.set(f"{t2:>7.2f}°")
        self.str_p3.set(f"X: {p3[0]:>7.2f}\nY: {p3[1]:>7.2f}\nZ: {p3[2]:>7.2f}")
        self.str_p4.set(f"X: {p4[0]:>7.2f}\nY: {p4[1]:>7.2f}\nZ: {p4[2]:>7.2f}")
        
        self.line_base.set_data_3d([p0[0], p1[0]], [p0[1], p1[1]], [p0[2], p1[2]])
        self.line_link1.set_data_3d([p1[0], p2[0]], [p1[1], p2[1]], [p1[2], p2[2]])
        self.line_cross.set_data_3d([e3[0], e4[0]], [e3[1], e4[1]], [e3[2], e4[2]])
        
        self.line_arm_left.set_data_3d([e3[0], p3[0]], [e3[1], p3[1]], [e3[2], p3[2]])
        self.line_arm_right.set_data_3d([e4[0], p4[0]], [e4[1], p4[1]], [e4[2], p4[2]])
        
        self.drop_left.set_data_3d([p3[0], p3[0]], [p3[1], p3[1]], [0, p3[2]])
        self.drop_right.set_data_3d([p4[0], p4[0]], [p4[1], p4[1]], [0, p4[2]])
        
        self.scatter_left._offsets3d = ([p3[0]], [p3[1]], [p3[2]])
        self.scatter_right._offsets3d = ([p4[0]], [p4[1]], [p4[2]])

        self.canvas.draw_idle()
        self.root.after(16, self._draw_frame)

    def start(self, interval_ms=16):
        self.root.after(16, self._draw_frame)
        if not self.is_toplevel:
            self.root.mainloop()

    def on_closing(self):
        self.root.destroy()
        if not self.is_toplevel:
            self.root.quit()

if __name__ == "__main__":
    print(">> FK_app.py is a module and should be imported into your main control script.")