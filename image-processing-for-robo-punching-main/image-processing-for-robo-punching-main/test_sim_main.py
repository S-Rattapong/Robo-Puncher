import threading
import time
import tkinter as tk
from tkinter import ttk, scrolledtext, filedialog

# Adjust imports based on your folder structure
from plc_modbus.servo import mj4r_servo
from FK import FKMonitor

# ==========================================
# Default IDE Script
# ==========================================
DEFAULT_SCRIPT = """print(">> [Test] Starting sequence.")

def punch(side="right"):
    target_deg = 30 if side == "right" else -30
    servo.ddrva(ENO=True, MODE="deg", TARGET=target_deg, SPEED=3600, PPR=3600, AXIS=1, REPORT=False)
    time.sleep(0.5)
    servo.ddrva(ENO=True, MODE="deg", TARGET=0, SPEED=360, PPR=3600, AXIS=1, REPORT=False)
    time.sleep(0.5)

# Sequence steps
servo.ddrva(ENO=True, MODE="deg", TARGET=0, SPEED=360, PPR=36000, AXIS=2, REPORT=False)
time.sleep(0.5)
punch(side="right")

servo.ddrva(ENO=True, MODE="deg", TARGET=60, SPEED=360, PPR=36000, AXIS=2, REPORT=False)
time.sleep(0.5)
punch(side="right")

servo.ddrva(ENO=True, MODE="deg", TARGET=120, SPEED=360, PPR=36000, AXIS=2, REPORT=False)
time.sleep(0.5)
punch(side="right")

servo.ddrva(ENO=True, MODE="deg", TARGET=120, SPEED=360, PPR=36000, AXIS=2, REPORT=False)
time.sleep(0.5)
punch(side="left")

servo.ddrva(ENO=True, MODE="deg", TARGET=60, SPEED=360, PPR=36000, AXIS=2, REPORT=False)
time.sleep(0.5)
punch(side="left")

servo.ddrva(ENO=True, MODE="deg", TARGET=0, SPEED=360, PPR=36000, AXIS=2, REPORT=False)
time.sleep(0.5)
punch(side="left")

print(">> [Test] Sequence done.")
"""

class ControlPanel:
    def __init__(self, servo_controller):
        self.servo = servo_controller
        self.root = tk.Tk()
        self.root.title("Servo Control Panel & IDE")
        self.root.geometry("750x750") # Expanded for IDE
        self.root.attributes("-topmost", True)
        
        self.is_running = False

        # --- Manual Jog ---
        jog_frame = ttk.LabelFrame(self.root, text="Manual Jog (Mode: DEG)")
        jog_frame.pack(padx=10, pady=5, fill="x")

        self.axes_vars = {}
        self.create_jog_row(jog_frame, axis=1, def_ppr=3600, def_speed=360, def_step=10)
        self.create_jog_row(jog_frame, axis=2, def_ppr=36000, def_speed=360, def_step=10)

        # --- Smart Punch Targets ---
        target_frame = ttk.LabelFrame(self.root, text="🎯 Smart Punch Targets (Shortest Path)")
        target_frame.pack(padx=10, pady=5, fill="x")
        
        btn_frame = ttk.Frame(target_frame)
        btn_frame.pack(padx=5, pady=5)
        
        self.targets = [0, 60, 120, 180, 240, 300]
        
        for i, angle in enumerate(self.targets):
            btn = ttk.Button(btn_frame, text=f"T{i+1}\n({angle}°)", width=8,
                             command=lambda a=angle: self.start_punch_target(a))
            btn.pack(side="left", padx=3)

        # --- Sequence IDE (Text Editor) ---
        ide_frame = ttk.LabelFrame(self.root, text="💻 Sequence IDE (Python Script)")
        ide_frame.pack(padx=10, pady=5, fill="both", expand=True)

        toolbar = ttk.Frame(ide_frame)
        toolbar.pack(fill="x", padx=5, pady=5)

        ttk.Button(toolbar, text="📂 Load", command=self.load_script).pack(side="left", padx=2)
        ttk.Button(toolbar, text="💾 Save", command=self.save_script).pack(side="left", padx=2)
        ttk.Button(toolbar, text="▶ RUN SCRIPT", command=self.start_script_thread).pack(side="left", padx=10)
        ttk.Button(toolbar, text="⏹ STOP / E-STOP", command=self.stop_script).pack(side="left", padx=2)

        self.editor = scrolledtext.ScrolledText(ide_frame, font=("Consolas", 11), bg="#1e1e1e", fg="#d4d4d4", insertbackground="white")
        self.editor.pack(fill="both", expand=True, padx=5, pady=5)
        self.editor.insert(tk.END, DEFAULT_SCRIPT)
        self.editor.tag_configure("keyword", foreground="#569cd6", font=("Consolas", 11, "bold")) # Blue: if, def
        self.editor.tag_configure("control", foreground="#c586c0") # Pink: import, return, for
        self.editor.tag_configure("function", foreground="#dcdcaa") # Yellow: punch_target()
        self.editor.tag_configure("servo_cmd", foreground="#4ec9b0") # Teal: servo.ddrva
        self.editor.tag_configure("comment", foreground="#6a9955") # Green: # comment
        self.editor.tag_configure("string", foreground="#ce9178") # Orange: "text"
        self.editor.tag_configure("number", foreground="#b5cea8") # Light Green: 120, 0.5
        self.editor.tag_configure("operator", foreground="#d4d4d4") # White/Gray: =, +, -, *
        self.editor.tag_configure("bracket", foreground="#ffd700") # Gold: (), [], {}

        self.editor.bind("<KeyRelease>", self.apply_highlighting)
        self.apply_highlighting()

    def apply_highlighting(self, event=None):
        """ ระบบตรวจจับและระบายสี Code แบบละเอียด """
        content = self.editor.get("1.0", tk.END)
        
        # ล้าง Tag ทั้งหมดก่อนเริ่มใหม่
        for tag in ["keyword", "control", "function", "servo_cmd", "comment", "string", "number", "operator", "bracket"]:
            self.editor.tag_remove(tag, "1.0", tk.END)

        # 1. Keywords & Control Flow
        self._highlight_pattern(r"\b(def|class|if|else|elif|while|print)\b", "keyword")
        self._highlight_pattern(r"\b(import|from|return|for|as|in|try|except|finally|global|with|lambda|yield)\b", "control")

        # 2. Servo Methods (ตรวจจับคำว่า servo. แล้วตามด้วยชื่อฟังก์ชัน)
        self._highlight_pattern(r"servo\.[a-zA-Z0-9_]+", "servo_cmd")

        # 3. Custom Functions
        self._highlight_pattern(r"\b(punch_target|punch|sleep)\b", "function")

        # 4. Brackets 
        self._highlight_pattern(r"[\(\)\[\]\{\}]", "bracket")

        # 5. Operators
        self._highlight_pattern(r"[\+\-\*\/\=\!\>\<\%]", "operator")

        # 6. Strings
        self._highlight_pattern(r"(\".*?\"|'.*?')", "string")

        # 7. Numbers
        self._highlight_pattern(r"\b\d+\.?\d*\b", "number")

        self._highlight_pattern(r"#.*", "comment")

    def _highlight_pattern(self, pattern, tag):
        import re
        start = "1.0"
        while True:
            start = self.editor.search(pattern, start, stopindex=tk.END, regexp=True)
            if not start: break
            
            line_content = self.editor.get(start, f"{start} lineend")
            match = re.search(pattern, line_content)
            if match:
                end = self.editor.index(f"{start} + {len(match.group())} chars")
                self.editor.tag_add(tag, start, end)
                start = end
            else:
                start = self.editor.index(f"{start} + 1 char")

    def load_script(self):
        filepath = filedialog.askopenfilename(
            title="Load Script",
            filetypes=[("Python Files", "*.py"), ("Text Files", "*.txt"), ("All Files", "*.*")]
        )
        if filepath:
            try:
                with open(filepath, 'r', encoding='utf-8') as f:
                    code = f.read()
                self.editor.delete("1.0", tk.END)
                self.editor.insert(tk.END, code)
                print(f">> [IDE] Loaded: {filepath}")
            except Exception as e:
                print(f">> [IDE] Load Error: {e}")

    def save_script(self):
        filepath = filedialog.asksaveasfilename(
            title="Save Script",
            defaultextension=".py",
            filetypes=[("Python Files", "*.py"), ("Text Files", "*.txt"), ("All Files", "*.*")]
        )
        if filepath:
            try:
                with open(filepath, 'w', encoding='utf-8') as f:
                    f.write(self.editor.get("1.0", tk.END))
                print(f">> [IDE] Saved: {filepath}")
            except Exception as e:
                print(f">> [IDE] Save Error: {e}")

    def start_script_thread(self):
        if self.is_running:
            print(">> [IDE] Script is already running!")
            return
        code = self.editor.get("1.0", tk.END)
        threading.Thread(target=self.execute_script, args=(code,), daemon=True).start()

    def execute_script(self, code):
        self.is_running = True
        print("\n>> [IDE] Executing script...")
        
        # Define allowed variables in the script environment
        safe_env = {
            "servo": self.servo,
            "time": time,
            "print": print
        }
        
        try:
            compiled_code = compile(code, "<editor>", "exec")
            exec(compiled_code, safe_env)
            print(">> [IDE] Script completed successfully.\n")
        except Exception as e:
            print(f">> [IDE] Runtime Error: {e}\n")
        finally:
            self.is_running = False

    def stop_script(self):
        self.is_running = False
        if hasattr(self.servo, 'trigger_estop'):
            self.servo.trigger_estop()
        print(">> [IDE] STOP triggered!")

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
            "ENO": True, "MODE": "deg", "TARGET": step, "SPEED": speed,
            "PPR": ppr, "AXIS": axis, "REPORT": False
        }, daemon=True).start()

    def start_punch_target(self, target_deg):
        threading.Thread(target=self._execute_smart_punch, args=(target_deg,), daemon=True).start()

    def _execute_smart_punch(self, target_deg):
        
        def punch(side="right"):
            target_punch_deg = 30 if side == "right" else -30
            self.servo.ddrva(ENO=True, MODE="deg", TARGET=target_punch_deg, SPEED=3600, PPR=3600, AXIS=1, REPORT=False)
            time.sleep(0.2)
            self.servo.ddrva(ENO=True, MODE="deg", TARGET=0, SPEED=3600, PPR=3600, AXIS=1, REPORT=False)

        
        axis2_ppr = 36000
        speed = 360
        
        pos_pulse, ok = self.servo.plc.read_holding_32bit(5540)
        if not ok:
            print(">> [Error] Failed to read current position from PLC.")
            return
            
        current_deg = (pos_pulse / axis2_ppr) * 360.0
        
        try:
            target_index = self.targets.index(target_deg) + 1
        except ValueError:
            target_index = None


        diff_front = (target_deg - current_deg) % 360.0
        if diff_front > 180.0: diff_front -= 360.0
        
        target_for_back_arm = (target_deg + 180.0) % 360.0
        diff_back = (target_for_back_arm - current_deg) % 360.0
        if diff_back > 180.0: diff_back -= 360.0

        if target_index == 3:
            final_diff = diff_front
            arm_side = "FRONT (Right)"
        elif target_index == 6:
            final_diff = diff_back
            arm_side = "BACK (Left)"
        else:
            if abs(diff_front) <= abs(diff_back):
                final_diff = diff_front
                arm_side = "FRONT (Right)"
            else:
                final_diff = diff_back
                arm_side = "BACK (Left)"

        print(f">> [Target {target_index}] หมุนไป {target_deg}° | ใช้ด้าน: {arm_side} | ระยะหมุน: {final_diff:.2f}°")
        
        if abs(final_diff) > 0.05:
            self.servo.ddrvi(
                ENO=True, 
                MODE="deg", 
                TARGET=final_diff, 
                SPEED=speed, 
                PPR=axis2_ppr, 
                AXIS=2, 
                REPORT=False
            )
            print(">> [Status] Arm is moving...")
            time.sleep(0.2)  # Wait a bit for the arm to start moving
        else:
            print(">> [Status] Current position is already at target")

        if target_index in [1,2,6]:
            punch(side = "left")
        else:
            punch(side = "right")

    def run(self):
        self.root.mainloop()
    
    def punch_target(self, target_index):

        if not (1 <= target_index <= 6):
            print(f">> [Error] Target {target_index} is out of range. Must be 1-6. GIVEN: {target_index}")
            return
            
        target_deg = self.targets[target_index - 1]

        threading.Thread(target=self._execute_smart_punch, args=(target_deg,), daemon=True).start()

    def execute_script(self, code):
        self.is_running = True
        print("\n>> [IDE] Executing script...")
        
        safe_env = {
            "servo": self.servo,
            "time": time,
            "print": print,
            "punch_target": self.punch_target 
        }
        
        try:
            compiled_code = compile(code, "<editor>", "exec")
            exec(compiled_code, safe_env)
            print(">> [IDE] Script completed successfully.\n")
        except Exception as e:
            print(f">> [IDE] Runtime Error: {e}\n")
        finally:
            self.is_running = False

def launch_gui(servo_controller):
    app = ControlPanel(servo_controller)
    app.run()

if __name__ == "__main__":
    PPR_VALUE = 3600
    
    # Init PLC Controller
    servo = mj4r_servo.ServoController("192.168.3.250", port=502)
    monitor = FKMonitor()

    servo.start()

    # Start update thread
    updater_thread = threading.Thread(
        target=monitor.update_from_servo, 
        args=(servo, PPR_VALUE), 
        daemon=True
    )
    updater_thread.start()

    # Start control panel GUI
    gui_thread = threading.Thread(
        target=launch_gui,
        args=(servo,),
        daemon=True
    )
    gui_thread.start()

    print(">> [Main] Starting 3D Monitor...")
    monitor.start(interval_ms=50)
    
    print(">> [Main] Exited.")