import sys
import os
sys.path.append(os.path.join(os.path.dirname(__file__), "image-processing-for-robo-punching-main", "image-processing-for-robo-punching-main"))

import tkinter as tk
from tkinter import ttk, simpledialog
from PIL import Image, ImageTk
import cv2
import numpy as np
import math
import threading
import queue
import time
from collections import deque

# Import existing local modules
from camera_handler import CameraHandler
from vision_processor import process_frame

class StandaloneROIVisionApp:
    def __init__(self, root):
        self.root = root
        self.root.title("Optimized ROI Vision Tester")
        
        # 1. Vision State
        self.cam = CameraHandler()
        self.is_camera_running = False
        
        # Default HSV for detection (Adjust as needed)
        self.hsv_lower = np.array([90, 67, 151])
        self.hsv_upper = np.array([140, 235, 255])
        
        # ROI / Crop State
        self.crop_rect = None
        self.crop_mode = False
        self.start_x = 0
        self.start_y = 0

        # Performance Metrics
        self.detection_times = deque() # Store timestamps of detections (no maxlen to allow higher DPM)
        self.last_dpm = 0.0

        # Threading support
        self.frame_queue = queue.Queue(maxsize=1)
        self.stop_event = threading.Event()

        self.setup_ui()

    def setup_ui(self):
        # --- Toolbar ---
        toolbar = ttk.Frame(self.root, padding=5)
        toolbar.pack(side=tk.TOP, fill=tk.X)

        ttk.Button(toolbar, text="Open Camera", command=self.open_camera_dialog).pack(side=tk.LEFT, padx=5)
        
        self.btn_crop = ttk.Button(toolbar, text="Set ROI (Crop Area)", command=self.toggle_crop)
        self.btn_crop.pack(side=tk.LEFT, padx=5)
        
        ttk.Button(toolbar, text="Reset ROI", command=self.reset_crop).pack(side=tk.LEFT, padx=5)

        # --- Sidebar (Tuning) ---
        sidebar = ttk.Frame(self.root, padding=10, width=250)
        sidebar.pack(side=tk.RIGHT, fill=tk.Y)

        ttk.Label(sidebar, text="Vision Parameters", font=("Arial", 12, "bold")).pack(pady=10)

        self.var_inner_r = tk.IntVar(value=140)
        self.var_outer_r = tk.IntVar(value=225)
        
        self.create_slider(sidebar, "Inner Radius:", self.var_inner_r, 0, 400)
        self.create_slider(sidebar, "Outer Radius:", self.var_outer_r, 0, 500)

        # Performance Display
        ttk.Separator(sidebar, orient=tk.HORIZONTAL).pack(fill=tk.X, pady=10)
        ttk.Label(sidebar, text="Performance Metrics", font=("Arial", 10, "bold")).pack(anchor=tk.W)
        self.lbl_dpm = ttk.Label(sidebar, text="Detections/Min: 0.0", font=("Arial", 11), foreground="blue")
        self.lbl_dpm.pack(anchor=tk.W, pady=5)

        ttk.Separator(sidebar, orient=tk.HORIZONTAL).pack(fill=tk.X, pady=10)
        ttk.Label(sidebar, text="Instructions:", font=("Arial", 10, "bold")).pack(anchor=tk.W)
        instructions = (
            "1. Click 'Open Camera'\n"
            "2. Click 'Set ROI'\n"
            "3. Drag mouse on image to select\n"
            "4. The system will process ONLY\n"
            "   the selected region."
        )
        ttk.Label(sidebar, text=instructions, justify=tk.LEFT).pack(anchor=tk.W, pady=5)

        # --- Main Display ---
        self.canvas = tk.Canvas(self.root, bg="black", cursor="cross", highlightthickness=0)
        self.canvas.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)
        
        # Bind Mouse Events for ROI Selection
        self.canvas.bind("<Button-1>", self.on_mouse_down)
        self.canvas.bind("<B1-Motion>", self.on_mouse_drag)
        self.canvas.bind("<ButtonRelease-1>", self.on_mouse_up)

    def create_slider(self, parent, label, var, vmin, vmax):
        ttk.Label(parent, text=label).pack(anchor=tk.W)
        ttk.Scale(parent, from_=vmin, to=vmax, variable=var, orient=tk.HORIZONTAL).pack(fill=tk.X, pady=(0, 10))

    def open_camera_dialog(self):
        idx = simpledialog.askinteger("Camera", "Camera Index:", initialvalue=0)
        if idx is not None:
            if self.cam.open_camera(idx):
                # Get initial frame to set UI size
                ret, frame = self.cam.read_frame()
                if ret:
                    h, w = frame.shape[:2]
                    self.canvas.config(width=w, height=h)
                    # Adjust window size to fit camera + sidebar
                    self.root.geometry(f"{w + 250}x{h + 50}")
                
                self.is_camera_running = True
                self.stop_event.clear()
                # Start processing thread
                threading.Thread(target=self.video_worker, daemon=True).start()
                # Start GUI update loop
                self.update_gui_loop()
            else:
                print(f"Failed to open camera {idx}")

    def toggle_crop(self):
        self.crop_mode = True
        self.crop_rect = None
        self.btn_crop.config(text="Selecting ROI...")

    def reset_crop(self):
        self.crop_rect = None
        self.crop_mode = False
        self.btn_crop.config(text="Set ROI (Crop Area)")

    def on_mouse_down(self, event):
        if self.crop_mode:
            self.start_x, self.start_y = event.x, event.y

    def on_mouse_drag(self, event):
        if self.crop_mode:
            self.canvas.delete("crop_rect")
            self.canvas.create_rectangle(self.start_x, self.start_y, event.x, event.y, outline="red", width=2, tag="crop_rect")

    def on_mouse_up(self, event):
        if self.crop_mode:
            x1, y1 = min(self.start_x, event.x), min(self.start_y, event.y)
            x2, y2 = max(self.start_x, event.x), max(self.start_y, event.y)
            
            if x2 - x1 > 20 and y2 - y1 > 20:
                self.crop_rect = (x1, y1, x2, y2)
                # Resize canvas to match ROI for a "clean" look
                self.canvas.config(width=(x2-x1), height=(y2-y1))
                print(f"ROI Set: {self.crop_rect}")
            
            self.crop_mode = False
            self.btn_crop.config(text="Set ROI (Crop Area)")

    def video_worker(self):
        """ Background thread for camera reading and vision processing """
        while not self.stop_event.is_set():
            ret, frame = self.cam.read_frame()
            if not ret:
                time.sleep(0.01)
                continue
            
            # Apply ROI (Crop) if set
            if self.crop_rect:
                x1, y1, x2, y2 = self.crop_rect
                h, w = frame.shape[:2]
                x1, y1 = max(0, x1), max(0, y1)
                x2, y2 = min(w, x2), min(h, y2)
                if x2 > x1 and y2 > y1:
                    frame = frame[y1:y2, x1:x2]

            # Process with vision logic
            proc_frame, angle, dx, dy = process_frame(
                frame, 
                inner_r=self.var_inner_r.get(), 
                outer_r=self.var_outer_r.get(),
                hsv_lower=self.hsv_lower, 
                hsv_upper=self.hsv_upper
            )

            # Track detection for DPM
            if angle is not None:
                self.detection_times.append(time.time())

            # Calculate DPM (Detections Per Minute)
            now = time.time()
            # Filter detections in the last 60 seconds
            while self.detection_times and now - self.detection_times[0] > 60:
                self.detection_times.popleft()
            
            self.last_dpm = len(self.detection_times)

            # Convert for GUI
            img_rgb = cv2.cvtColor(proc_frame, cv2.COLOR_BGR2RGB)
            img_pil = Image.fromarray(img_rgb)
            
            # Put into queue (replace existing if full to keep low latency)
            if self.frame_queue.full():
                try:
                    self.frame_queue.get_nowait()
                except queue.Empty:
                    pass
            self.frame_queue.put((img_pil, self.last_dpm))

    def update_gui_loop(self):
        """ Main thread loop to update the Canvas """
        if not self.is_camera_running: return
        
        try:
            img_pil, dpm = self.frame_queue.get_nowait()
            img_tk = ImageTk.PhotoImage(image=img_pil)
            self.canvas.create_image(0, 0, image=img_tk, anchor=tk.NW)
            self.canvas.image = img_tk
            self.lbl_dpm.config(text=f"Detections/Min: {dpm}")
        except queue.Empty:
            pass
            
        self.root.after(10, self.update_gui_loop)

    def on_closing(self):
        self.stop_event.set()
        self.is_camera_running = False
        self.cam.release()
        self.root.destroy()

if __name__ == "__main__":
    root = tk.Tk()
    app = StandaloneROIVisionApp(root)
    root.protocol("WM_DELETE_WINDOW", app.on_closing)
    root.mainloop()


