import cv2
import numpy as np
import math

_cached_donut_mask = None
_cached_params = None

def get_zone(angle_deg):
    normalized_angle = angle_deg % 360
    zone = int(((normalized_angle + 30) % 360) // 60) + 1
    return zone

def process_frame(frame, inner_r=140, outer_r=225, cx_offset=0, cy_offset=0, 
                  hsv_lower=None, hsv_upper=None,
                  brightness=0, contrast=1.0, hue_shift=0, sat_scale=1.0):
    global _cached_donut_mask, _cached_params
    if frame is None: return None, None, None, None
    
    # 1. --- Image Preprocessing ---
    # ปรับ Brightness (beta) และ Contrast (alpha)
    if brightness != 0 or contrast != 1.0:
        frame = cv2.convertScaleAbs(frame, alpha=contrast, beta=brightness)
        
    # ปรับ Hue และ Saturation
    if hue_shift != 0 or sat_scale != 1.0:
        hsv_temp = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV).astype(np.int16)
        hsv_temp[:, :, 0] = (hsv_temp[:, :, 0] + hue_shift) % 180 # Hue วนลูปที่ 180
        hsv_temp[:, :, 1] = np.clip(hsv_temp[:, :, 1] * sat_scale, 0, 255)
        frame = cv2.cvtColor(hsv_temp.astype(np.uint8), cv2.COLOR_HSV2BGR)

    height, width = frame.shape[:2]
    cx = (width // 2) + cx_offset
    cy = (height // 2) + cy_offset
    
    # 2. --- Color Thresholding ---
    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
    lower = hsv_lower if hsv_lower is not None else np.array([100, 150, 0])
    upper = hsv_upper if hsv_upper is not None else np.array([140, 255, 255])
    blue_mask = cv2.inRange(hsv, lower, upper)

    # 3. --- Mask Caching ---
    current_params = (width, height, cx, cy, inner_r, outer_r)
    if _cached_params != current_params:
        _cached_donut_mask = np.zeros((height, width), dtype=np.uint8)
        cv2.circle(_cached_donut_mask, (cx, cy), outer_r, 255, -1)
        cv2.circle(_cached_donut_mask, (cx, cy), inner_r, 0, -1)
        _cached_params = current_params

    final_mask = cv2.bitwise_and(blue_mask, _cached_donut_mask)
    contours, _ = cv2.findContours(final_mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    
    # 4. --- Drawing UI ---
    angle_deg, dx, dy = None, None, None
    processed_frame = frame.copy()
    
    cv2.circle(processed_frame, (cx, cy), outer_r, (180, 30, 255), 1)
    cv2.circle(processed_frame, (cx, cy), inner_r, (180, 30, 255), 1)
    cv2.line(processed_frame, (cx, 0), (cx, height), (255, 50, 50), 1) 
    cv2.line(processed_frame, (0, cy), (width, cy), (255, 50, 50), 1)  
    cv2.circle(processed_frame, (cx, cy), 5, (0, 0, 255), -1)          

    radius_pizza = outer_r + 40  
    for i in range(6):
        angle = i * 60 - 30
        end_x = int(cx + radius_pizza * math.cos(math.radians(angle)))
        end_y = int(cy - radius_pizza * math.sin(math.radians(angle)))
        cv2.line(processed_frame, (cx, cy), (end_x, end_y), (0, 255, 0), 2)
        
    for i in range(6):
        angle = i * 60
        label_radius = outer_r + 20
        zone_x_label = int(cx + label_radius * math.cos(math.radians(angle)))
        zone_y_label = int(cy - label_radius * math.sin(math.radians(angle)))
        cv2.circle(processed_frame, (zone_x_label, zone_y_label), 15, (20, 20, 20), -1)
        cv2.putText(processed_frame, f"Z{i+1}", (zone_x_label - 10, zone_y_label + 5), 
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 0, 150), 2)

    # 5. --- Object Tracking ---
    if contours:
        largest_contour = max(contours, key=cv2.contourArea)
        if cv2.contourArea(largest_contour) > 10: 
            x, y, w, h = cv2.boundingRect(largest_contour)
            centroid_x, centroid_y = x + w // 2, y + h // 2
            dx, dy = centroid_x - cx, centroid_y - cy

            angle_rad = math.atan2(-dy, dx)
            angle_deg = math.degrees(angle_rad)
            if angle_deg < 0: angle_deg += 360
                
            cv2.circle(processed_frame, (centroid_x, centroid_y), 8, (0, 255, 0), -1)
            cv2.arrowedLine(processed_frame, (cx, cy), (centroid_x, centroid_y), (0, 0, 240), 2)
            
            zone = get_zone(angle_deg)
            cv2.putText(processed_frame, f"Angle: {angle_deg:.1f} deg | Detected Zone: {zone}", (10, 30), 
                        cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)

    return processed_frame, angle_deg, dx, dy