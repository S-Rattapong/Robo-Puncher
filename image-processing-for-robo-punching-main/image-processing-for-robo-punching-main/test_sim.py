import threading
import time
import tkinter as tk
from tkinter import ttk, scrolledtext, filedialog
import re
import keyword
import numpy as np

import matplotlib
matplotlib.use("TkAgg")
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d import Axes3D

# ==========================================
# Forward Kinematics Math (รวมมาจาก FK.py)
# ==========================================
L1 = 0; L2 = 0.0; L3 = 91.2; L4 = 25.0; R_ARM = L3 / 2.0  

def calculate_fk(theta1, theta2):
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

# ==========================================
# Default IDE Script
# ==========================================
DEFAULT_SCRIPT = """print(">> [Test] Starting auto sequence.")

def hit_target(target_deg):
    pos_pulse, ok = servo.plc.read_holding_32bit(5540)
    cur_deg = (pos_pulse / 36000) * 360.0 if ok else 0.0
    cur_deg %= 360.0 
    
    diff_direct = (target_deg - cur_deg) % 360.0
    if diff_direct > 180.0: diff_direct -= 360.0
    
    opp_deg = (target_deg + 180.0) % 360.0
    diff_opp = (opp_deg - cur_deg) % 360.0
    if diff_opp > 180.0: diff_opp -= 360.0
    
    if abs(diff_direct) <= abs(diff_opp):
        turn_diff = diff_direct
        punch_deg = 30       # Front Punch
        path_name = "Direct"
    else:
        turn_diff = diff_opp
        punch_deg = -30      # Back Punch
        path_name = "Opposite"
        
    print(f"\\n>> Target: {target_deg}° | Mode: {path_name}")
    print(f">> Turn Base: {turn_diff:.2f}° | Punch: {punch_deg}°")
    
    if abs(turn_diff) > 0.1:
        servo.ddrvi(ENO=True, MODE="deg", TARGET=turn_diff, SPEED=360, PPR=36000, AXIS=2, REPORT=False)
        time.sleep(0.3)
        
    servo.ddrva(ENO=True, MODE="deg", TARGET=punch_deg, SPEED=3600, PPR=3600, AXIS=1, REPORT=False)
    time.sleep(0.5)
    
    servo.ddrva(ENO=True, MODE="deg", TARGET=0, SPEED=360, PPR=3600, AXIS=1, REPORT=False)
    time.sleep(0.5)

targets = [0, 60, 120, 180, 240, 300]
for t in targets:
    hit_target(t)
    
print(">> [Test] Sequence done.")
"""

class ControlPanel:
    def __init__(self, master, servo_controller):
        # ถ้ารับ master มาจาก main_app จะใช้ Toplevel (ไม่เปิดซ้อน), ถ้าเปิดตรงๆ จะใช้ Tk
        self.is_toplevel = (master is not None)
        self.root = tk.Toplevel(master) if self.is_toplevel else tk.Tk()
        self.root.title("3D Simulation & Sequence IDE")
        self.root.geometry("1400x800") 
        self.root.attributes("-topmost", True)
        
        self.servo = servo_controller
        self.is_running = False
        self.last_t1 = -999
        self.last_t2 = -999

        self.setup_ui()
        self.update_sim_loop()

    def setup_ui(self):
        paned = ttk.PanedWindow(self.root, orient="horizontal")
        paned.pack(fill="both", expand=True, padx=5, pady=5)
        
        # --- LEFT: 3D Simulation ---
        sim_frame = ttk.LabelFrame(paned, text="3D Forward Kinematics (Live)")
        paned.add(sim_frame, weight=1)
        
        self.fig = plt.Figure(figsize=(6, 5), facecolor='#303030')
        self.ax_3d = self.fig.add_subplot(111, projection='3d', facecolor='#303030')
        self.canvas = FigureCanvasTkAgg(self.fig, master=sim_frame)
        self.canvas.get_tk_widget().pack(fill="both", expand=True)
        
        # --- RIGHT: Controls & IDE ---
        right_frame = ttk.Frame(paned)
        paned.add(right_frame, weight=1)

        jog_frame = ttk.LabelFrame(right_frame, text="Manual Jog (Mode: DEG)")
        jog_frame.pack(padx=5, pady=5, fill="x")

        self.axes_vars = {}
        self.create_jog_row(jog_frame, axis=1, def_ppr=3600, def_speed=360, def_step=10)
        self.create_jog_row(jog_frame, axis=2, def_ppr=36000, def_speed=360, def_step=10)

        target_frame = ttk.LabelFrame(right_frame, text="🎯 Smart Punch Targets (Ultimate Shortest Path)")
        target_frame.pack(padx=5, pady=5, fill="x")
        
        btn_frame = ttk.Frame(target_frame)
        btn_frame.pack(padx=5, pady=5)
        
        self.targets = [0, 60, 120, 180, 240, 300]
        for i, angle in enumerate(self.targets):
            ttk.Button(btn_frame, text=f"T{i+1}\n({angle}°)", width=8,
                       command=lambda a=angle: self.start_punch_target(a)).pack(side="left", padx=3)

        ide_frame = ttk.LabelFrame(right_frame, text="💻 Sequence IDE (Python Script)")
        ide_frame.pack(padx=5, pady=5, fill="both", expand=True)

        toolbar = ttk.Frame(ide_frame)
        toolbar.pack(fill="x", padx=5, pady=5)

        ttk.Button(toolbar, text="📂 Load", command=self.load_script).pack(side="left", padx=2)
        ttk.Button(toolbar, text="💾 Save", command=self.save_script).pack(side="left", padx=2)
        ttk.Button(toolbar, text="▶ RUN", command=self.start_script_thread).pack(side="left", padx=10)
        ttk.Button(toolbar, text="⏹ STOP", command=self.stop_script).pack(side="left", padx=2)

        self.editor = scrolledtext.ScrolledText(ide_frame, font=("Consolas", 12), bg="#1e1e1e", fg="#d4d4d4", insertbackground="white")
        self.editor.pack(fill="both", expand=True, padx=5, pady=5)
        self.editor.insert(tk.END, DEFAULT_SCRIPT)
        
        self.editor.tag_configure("keyword", foreground="#569cd6")
        self.editor.tag_configure("string", foreground="#ce9178")  
        self.editor.tag_configure("comment", foreground="#6a9955") 
        self.editor.tag_configure("builtin", foreground="#4ec9b0") 
        
        self.editor.bind("<KeyRelease>", self.highlight_syntax)
        self.highlight_syntax()

    # ==========================================
    # 3D Simulation Loop
    # ==========================================
    def draw_3d(self, pan_deg, roll_deg):
        # ช่วยลดการกิน CPU ถ้าระยะไม่เปลี่ยนเยอะไม่ต้องวาดใหม่
        if abs(self.last_t1 - pan_deg) < 0.5 and abs(self.last_t2 - roll_deg) < 0.5:
            return
            
        self.last_t1, self.last_t2 = pan_deg, roll_deg
        self.ax_3d.clear()
        
        p0, p1, p2, e3, e4, p3, p4 = calculate_fk(pan_deg, roll_deg)
        
        xx, yy = np.meshgrid(np.linspace(-60, 60, 10), np.linspace(-60, 60, 10))
        self.ax_3d.plot_wireframe(xx, yy, np.zeros_like(xx), color='gray', alpha=0.2)
        
        self.ax_3d.plot([p0[0], p1[0]], [p0[1], p1[1]], [p0[2], p1[2]], color='#00aaff', lw=8)
        self.ax_3d.plot([p1[0], p2[0]], [p1[1], p2[1]], [p1[2], p2[2]], color='#00ffaa', lw=6)
        self.ax_3d.plot([e3[0], e4[0]], [e3[1], e4[1]], [e3[2], e4[2]], color='#ff4444', lw=6)
        self.ax_3d.plot([e3[0], p3[0]], [e3[1], p3[1]], [e3[2], p3[2]], color='white', lw=3)
        self.ax_3d.plot([e4[0], p4[0]], [e4[1], p4[1]], [e4[2], p4[2]], color='white', lw=3)
        self.ax_3d.scatter(*p3, color='orange', s=200)
        self.ax_3d.scatter(*p4, color='yellow', s=200)
        
        self.ax_3d.set_xlim(-60, 60); self.ax_3d.set_ylim(-60, 60); self.ax_3d.set_zlim(0, 80)
        self.ax_3d.set_axis_off()
        self.canvas.draw_idle()

    def update_sim_loop(self):
        if not self.root.winfo_exists(): return
        
        if self.servo and self.servo.plc and self.servo.plc.client and self.servo.plc.client.is_socket_open():
            # Axis 2 = Base (Pan)
            pos2, ok2 = self.servo.plc.read_holding_32bit(5540)
            # Axis 1 = Arm (Roll)
            pos1, ok1 = self.servo.plc.read_holding_32bit(5500)
            
            if ok1 and ok2:
                pan_deg = (pos2 / 36000.0) * 360.0
                roll_deg = (pos1 / 3600.0) * 360.0
                self.draw_3d(pan_deg, roll_deg)
                
        self.root.after(100, self.update_sim_loop)

    # ==========================================
    # IDE & Logic Functions 
    # ==========================================
    def highlight_syntax(self, event=None):
        for tag in ["keyword", "string", "comment", "builtin"]:
            self.editor.tag_remove(tag, "1.0", tk.END)
        code = self.editor.get("1.0", tk.END)
        for match in re.finditer(r'(".*?"|\'.*?\')', code):
            self.editor.tag_add("string", f"1.0 + {match.start()} chars", f"1.0 + {match.end()} chars")
        for match in re.finditer(r'(#.*)', code):
            self.editor.tag_add("comment", f"1.0 + {match.start()} chars", f"1.0 + {match.end()} chars")
        for kw in keyword.kwlist:
            for match in re.finditer(rf'\b{kw}\b', code):
                self.editor.tag_add("keyword", f"1.0 + {match.start()} chars", f"1.0 + {match.end()} chars")
        for bi in ["print", "servo", "time"]:
            for match in re.finditer(rf'\b{bi}\b', code):
                self.editor.tag_add("builtin", f"1.0 + {match.start()} chars", f"1.0 + {match.end()} chars")

    def load_script(self):
        filepath = filedialog.askopenfilename(title="Load Script", filetypes=[("Python Files", "*.py")])
        if filepath:
            with open(filepath, 'r', encoding='utf-8') as f:
                self.editor.delete("1.0", tk.END)
                self.editor.insert(tk.END, f.read())
            self.highlight_syntax()

    def save_script(self):
        filepath = filedialog.asksaveasfilename(title="Save Script", defaultextension=".py")
        if filepath:
            with open(filepath, 'w', encoding='utf-8') as f:
                f.write(self.editor.get("1.0", tk.END))

    def start_script_thread(self):
        if self.is_running: return
        try:
            code = self.editor.get(tk.SEL_FIRST, tk.SEL_LAST)
        except tk.TclError:
            code = self.editor.get("1.0", tk.END)
        threading.Thread(target=self.execute_script, args=(code,), daemon=True).start()

    def execute_script(self, code):
        self.is_running = True
        safe_env = {"servo": self.servo, "time": time, "print": print}
        try:
            exec(compile(code, "<editor>", "exec"), safe_env)
        except Exception as e:
            print(f">> [IDE] Error: {e}")
        finally:
            self.is_running = False

    def stop_script(self):
        self.is_running = False
        if hasattr(self.servo, 'trigger_estop'): self.servo.trigger_estop()

    def create_jog_row(self, parent, axis, def_ppr, def_speed, def_step):
        frame = ttk.Frame(parent)
        frame.pack(padx=5, pady=5, fill="x")
        ttk.Label(frame, text=f"Axis {axis}", font=("Arial", 10, "bold")).pack(side="left", padx=5)
        
        ttk.Label(frame, text="PPR:").pack(side="left")
        var_ppr = tk.IntVar(value=def_ppr)
        ttk.Entry(frame, textvariable=var_ppr, width=7).pack(side="left", padx=2)
        
        ttk.Label(frame, text="Speed:").pack(side="left")
        var_speed = tk.DoubleVar(value=def_speed)
        ttk.Entry(frame, textvariable=var_speed, width=6).pack(side="left", padx=2)
        
        ttk.Label(frame, text="Step(°):").pack(side="left")
        var_step = tk.DoubleVar(value=def_step)
        ttk.Entry(frame, textvariable=var_step, width=5).pack(side="left", padx=2)
        
        self.axes_vars[axis] = {'ppr': var_ppr, 'speed': var_speed, 'step': var_step}
        ttk.Button(frame, text="◀ JOG -", width=8, command=lambda a=axis: self.jog(a, -1)).pack(side="left", padx=5)
        ttk.Button(frame, text="JOG + ▶", width=8, command=lambda a=axis: self.jog(a, 1)).pack(side="left", padx=5)

    def jog(self, axis, direction):
        ppr = self.axes_vars[axis]['ppr'].get()
        speed = self.axes_vars[axis]['speed'].get()
        step = self.axes_vars[axis]['step'].get() * direction
        threading.Thread(target=self.servo.ddrvi, kwargs={
            "ENO": True, "MODE": "deg", "TARGET": step, "SPEED": speed, "PPR": ppr, "AXIS": axis, "REPORT": False
        }, daemon=True).start()

    def start_punch_target(self, target_deg):
        threading.Thread(target=self._execute_smart_punch, args=(target_deg,), daemon=True).start()

    def _execute_smart_punch(self, target_deg):
        pos_pulse, ok = self.servo.plc.read_holding_32bit(5540)
        if not ok: return
        cur_deg = (pos_pulse / 36000.0) * 360.0
        cur_deg %= 360.0 
        
        diff_direct = (target_deg - cur_deg) % 360.0
        if diff_direct > 180.0: diff_direct -= 360.0
        
        opp_deg = (target_deg + 180.0) % 360.0
        diff_opp = (opp_deg - cur_deg) % 360.0
        if diff_opp > 180.0: diff_opp -= 360.0
            
        if abs(diff_direct) <= abs(diff_opp):
            turn_diff = diff_direct
            punch_deg = 30
        else:
            turn_diff = diff_opp
            punch_deg = -30
            
        if abs(turn_diff) > 0.1: 
            self.servo.ddrvi(ENO=True, MODE="deg", TARGET=turn_diff, SPEED=360, PPR=36000, AXIS=2, REPORT=False)
            time.sleep(0.3) 
        
        self.servo.ddrva(ENO=True, MODE="deg", TARGET=punch_deg, SPEED=3600, PPR=3600, AXIS=1, REPORT=False)
        time.sleep(0.5)
        self.servo.ddrva(ENO=True, MODE="deg", TARGET=0, SPEED=360, PPR=3600, AXIS=1, REPORT=False)

    def run(self):
        self.root.mainloop()

# สำหรับเทสรันไฟล์นี้ตรงๆ (Standalone)
if __name__ == "__main__":
    from plc_modbus.servo import mj4r_servo
    srv = mj4r_servo.ServoController("192.168.3.250", port=502)
    srv.start()
    app = ControlPanel(None, srv)
    app.run()