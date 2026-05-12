import json
import os

class ConfigManager:
    def __init__(self, filename="settings.json"):
        self.filename = filename
        self.default_config = {
            "ip": ["192", "168", "3", "250"],
            "port": 502,
            "preprocess": {
                "brightness": 0,
                "contrast": 1.0,
                "hue_shift": 0,
                "sat_scale": 1.0
            },
            "detection": {
                "inner_r": 140,
                "outer_r": 225,
                "cx_offset": 0,
                "cy_offset": 0,
                "confirm_frames": 5
            },
            "hsv": {
                "lower": [100, 150, 0],
                "upper": [140, 255, 255]
            },
            "motor": {
                "ppr": 36000,
                "auto_spd": 36000,
                "jog_spd": 18000,
                "jog_step": 10.0,
                "inverse_dir": False
            }
        }

    def load_config(self):
        if not os.path.exists(self.filename):
            return self.default_config
        try:
            with open(self.filename, 'r') as f:
                config = json.load(f)
                return config
        except Exception as e:
            print(f"Error loading config: {e}. Using defaults.")
            return self.default_config

    def save_config(self, config_data):
        try:
            with open(self.filename, 'w') as f:
                json.dump(config_data, f, indent=4)
            print(">> Settings saved to JSON successfully.")
        except Exception as e:
            print(f"Error saving config: {e}")