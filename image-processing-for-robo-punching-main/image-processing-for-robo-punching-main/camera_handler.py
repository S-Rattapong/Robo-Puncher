import cv2

class CameraHandler:
    def __init__(self):
        self.cap = None
        self.scale_percent = 100

    def open_camera(self, index=1, scale_percent=100):
        self.release()
        self.scale_percent = scale_percent
        self.cap = cv2.VideoCapture(index, cv2.CAP_DSHOW)
        
        # ล็อก Resolution พื้นฐานเพื่อความรวดเร็ว
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
        return self.cap.isOpened()

    def read_frame(self):
        if self.cap and self.cap.isOpened():
            ret, frame = self.cap.read()
            if ret:
                # ปรับสเกลภาพตามเปอร์เซ็นต์
                if self.scale_percent != 100:
                    w = int(frame.shape[1] * self.scale_percent / 100)
                    h = int(frame.shape[0] * self.scale_percent / 100)
                    frame = cv2.resize(frame, (w, h), interpolation=cv2.INTER_AREA)
                return True, frame
        return False, None

    def release(self):
        if self.cap:
            self.cap.release()
            self.cap = None