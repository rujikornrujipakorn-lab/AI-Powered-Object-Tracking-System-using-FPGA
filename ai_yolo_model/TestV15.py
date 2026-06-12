# ==========================================
# Auto-Installer System
# ==========================================
import sys
import subprocess

def auto_install(package, import_name):
    try:
        __import__(import_name)
    except ImportError:
        print(f"Installing missing package: '{package}'...")
        subprocess.check_call([sys.executable, "-m", "pip", "install", package])

auto_install("opencv-python", "cv2")
auto_install("ultralytics", "ultralytics")
auto_install("numpy", "numpy")
auto_install("pyserial", "serial")
auto_install("torch", "torch")

# ==========================================
# Automated Object Tracking System (49-Byte)
# ==========================================
import cv2
from ultralytics import YOLOWorld
import numpy as np
import time
import serial
import struct  
import torch
import threading  
import csv  
import queue 

# ==========================================
# GPU Configuration
# ==========================================
if not torch.cuda.is_available():
    print("\n[WARNING]: CUDA not detected! Running on CPU (~8 FPS).")
    device = 'cpu'
    half_mode = False
else:
    print(f"\n[INFO]: CUDA detected: {torch.cuda.get_device_name(0)}")
    print("[INFO]: Enabling FP16 mode for maximum AI performance.")
    device = 0
    half_mode = True 
print("==========================================\n")

# ==========================================
# System Configuration
# ==========================================
VIDEO_PATH = 0  
MODEL_NAME = 'yolov8s-world.pt' 
CONFIDENCE_THRESHOLD = 0.25
IMAGE_SIZE = 480

TARGET_WIDTH = 1280
TARGET_HEIGHT = 720
TARGET_FPS = 30.0    
RECORD_FPS = 30.0  

COM_PORT = 'COM9'    
BAUD_RATE = 115200    

REAL_BALL_WIDTH_M = 0.22   
DEFAULT_FOCAL_LENGTH = 905.0           
FOCAL_LENGTH = DEFAULT_FOCAL_LENGTH     
DIST_BUFFER_SIZE = 8      

DEADBAND_SIZE = 40  
WARNING_MARGIN = 60      

AUTO_TUNE = True         
MIN_CONF = 0.25          
MAX_CONF = 0.60          

WEAPON_RANGE_M = 5.0     
CALIBRATION_DIST_M = 5.0 

# CSV Header for 49-Byte Diagnostics
LOG_HEADER = [
    'Time_s', 'AI_Status', 'AI_Conf', 
    'AI_X', 'AI_Y', 'AI_W', 'AI_H', 'AI_Dist_M', 
    'Target_Pan_Deg', 'Target_Tilt_Deg', 
    'FPGA_Valid', 'FPGA_Time_ms', 'FPGA_X', 'FPGA_Y', 'FPGA_W', 'FPGA_H',
    'Actual_Pan_Deg', 'Actual_Tilt_Deg', 'FPGA_Vel_Pan', 'FPGA_Vel_Tilt',
    'FPGA_Pulse_Pan', 'FPGA_Pulse_Tilt', 'FPGA_FPS',
    'PID_Target_Pan', 'PID_Target_Tilt', 'PID_Err_X', 'PID_Err_Y',
    'PID_Integral_X', 'PID_Integral_Y'
]

# ==========================================
# Retro UI Theme
# ==========================================
RETRO_BG = (10, 25, 10)         
RETRO_BORDER = (0, 200, 0)      
RETRO_GREEN = (50, 255, 50)     
RETRO_DIM = (30, 120, 30)       
RETRO_ALERT = (0, 0, 255)       
RETRO_GRAY = (120, 120, 120)    

# ==========================================
# UART TX to FPGA (11-Byte Protocol)
# ==========================================
def send_to_fpga(uart, cx, cy, w, h):
    if uart is None or not uart.is_open:
        return
    cx, cy, w, h = int(max(0, cx)), int(max(0, cy)), int(max(0, w)), int(max(0, h))
    payload_bytes = struct.pack('>HHHH', cx, cy, w, h)
    checksum = sum(payload_bytes) & 0xFF
    packet = struct.pack('>BB 8s B', 0xFF, 0xAA, payload_bytes, checksum)
    uart.write(packet)

# ==========================================
# Multi-Threading Camera Stream
# ==========================================
class CameraStream:
    def __init__(self, src=0, width=1280, height=720, fps=30.0):
        self.stream = cv2.VideoCapture(src)
        self.stream.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
        self.stream.set(cv2.CAP_PROP_FRAME_WIDTH, width)
        self.stream.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
        self.stream.set(cv2.CAP_PROP_FPS, fps)
        (self.success, self.frame) = self.stream.read()
        self.stopped = False

    def start(self):
        threading.Thread(target=self.update, args=(), daemon=True).start()
        return self

    def update(self):
        while True:
            if self.stopped: return
            self.success, self.frame = self.stream.read()

    def read(self): return self.success, self.frame
    def stop(self):
        self.stopped = True
        self.stream.release()

# ==========================================
# Background Video Recorder
# ==========================================
class VideoRecorder(threading.Thread):
    def __init__(self, filename, fourcc, fps, width, height):
        super().__init__()
        self.out = cv2.VideoWriter(filename, fourcc, fps, (width, height))
        self.frame_queue = queue.Queue(maxsize=120) 
        self.is_running = True
        self.daemon = True

    def run(self):
        while self.is_running or not self.frame_queue.empty():
            try:
                frame = self.frame_queue.get(timeout=0.1)
                self.out.write(frame)
                self.frame_queue.task_done()
            except queue.Empty:
                continue
        self.out.release()

    def add_frame(self, frame):
        if not self.frame_queue.full():
            self.frame_queue.put(frame)

    def stop(self):
        self.is_running = False

# ==========================================
# FPGA Telemetry Receiver (49-Byte Diagnostics)
# ==========================================
class FPGATelemetryReceiver:
    def __init__(self, uart_connection):
        self.uart = uart_connection
        self.is_running = False
        self.thread = None
        self.last_recv_time = 0 
        self.latest_data = {
            "valid": 0, "timestamp_ms": 0, "x": 0, "y": 0, "w": 0, "h": 0,
            "pan_deg": 90, "tilt_deg": 90, "v_pan": 0, "v_tilt": 0,
            "pan_pulse": 0, "tilt_pulse": 0, "fps": 0,
            "pid_tgt_pan": 90, "pid_tgt_tilt": 90,
            "pid_err_x": 0, "pid_err_y": 0,
            "pid_int_x": 0, "pid_int_y": 0,
            "online": False
        }

    def start(self):
        if self.uart is None or not self.uart.is_open: return self
        self.is_running = True
        self.thread = threading.Thread(target=self._receive_loop, daemon=True)
        self.thread.start()
        return self

    def stop(self):
        self.is_running = False
        if self.thread is not None: self.thread.join()

    def _receive_loop(self):
        while self.is_running:
            try:
                if self.uart is None or not self.uart.is_open:
                    time.sleep(0.5); continue
                
                if self.uart.in_waiting > 200: self.uart.reset_input_buffer()
                
                # Check for 49 bytes
                if self.uart.in_waiting >= 49:
                    if self.uart.read(1) == b'\xBB' and self.uart.read(1) == b'\xCC':
                        payload_and_chk = self.uart.read(47)
                        if len(payload_and_chk) == 47:
                            payload = payload_and_chk[:46]
                            if payload_and_chk[46] == (sum(payload) & 0xFF):
                                unpacked = struct.unpack('>B I H H H H h h h h I I B h h h h i i', payload)
                                self.latest_data.update({
                                    "valid": unpacked[0], "timestamp_ms": unpacked[1],
                                    "x": unpacked[2], "y": unpacked[3], "w": unpacked[4], "h": unpacked[5],
                                    "pan_deg": unpacked[6], "tilt_deg": unpacked[7], 
                                    "v_pan": unpacked[8], "v_tilt": unpacked[9],
                                    "pan_pulse": unpacked[10], "tilt_pulse": unpacked[11], 
                                    "fps": unpacked[12],
                                    "pid_tgt_pan": unpacked[13], "pid_tgt_tilt": unpacked[14],
                                    "pid_err_x": unpacked[15], "pid_err_y": unpacked[16],
                                    "pid_int_x": unpacked[17], "pid_int_y": unpacked[18],
                                    "online": True
                                })
                                self.last_recv_time = time.time() 
            except Exception: pass 
            time.sleep(0.001)

    def get_data(self): 
        if time.time() - self.last_recv_time > 1.0:
            self.latest_data["online"] = False
        return self.latest_data

# ==========================================
# Initialize Connections
# ==========================================
try:
    print(f"[INFO] Connecting to Serial port {COM_PORT}...")
    arduino_serial = serial.Serial(COM_PORT, BAUD_RATE, timeout=0)
    print("[INFO] Serial connection successful!")
except Exception as e:
    print(f"[WARNING] Failed to open {COM_PORT}. Running in simulation mode.")
    arduino_serial = None

telemetry_sys = FPGATelemetryReceiver(arduino_serial).start()

print("[INFO] Loading YOLO-World model...")
model = YOLOWorld(MODEL_NAME)
model.set_classes(["soccer ball"])
model.to(device)
print("[INFO] Model loaded successfully!")

cam_stream = CameraStream(src=VIDEO_PATH, width=TARGET_WIDTH, height=TARGET_HEIGHT, fps=TARGET_FPS).start()
time.sleep(0.01)

if not cam_stream.success:
    print("[ERROR] Cannot connect to camera.")
    exit()

fourcc = cv2.VideoWriter_fourcc(*'MJPG')
recorder_thread = None  
is_recording = False  

is_csv_logging = False
csv_file = None
csv_writer = None

dist_history = []
prev_dist = None  
prev_dist_time = time.time()  
current_video_time = 0.0
start_program_time = time.time()
screen_cx, screen_cy = TARGET_WIDTH // 2, TARGET_HEIGHT // 2
prev_frame_time = time.time()

# ==========================================
# Main Processing Loop
# ==========================================
while True:
    success, frame = cam_stream.read()
    if not success or frame is None:
        break

    current_video_time = time.time()
    
    results = model.track(frame, imgsz=IMAGE_SIZE, conf=CONFIDENCE_THRESHOLD, persist=True, device=device, half=half_mode, verbose=False)
    annotated_frame = frame.copy() 

    fpga_data = telemetry_sys.get_data()
    all_boxes = results[0].boxes
    target_box = None
    
    if len(all_boxes) > 0:
        box_data = all_boxes.xyxy.cpu().numpy()
        widths = box_data[:, 2] - box_data[:, 0]
        closest_idx = np.argsort(widths)[::-1][0]
        target_box = all_boxes[int(closest_idx)]

        for i, box in enumerate(all_boxes):
            if i != int(closest_idx):
                bx1, by1, bx2, by2 = box.xyxy[0].cpu().numpy()
                cv2.rectangle(annotated_frame, (int(bx1), int(by1)), (int(bx2), int(by2)), RETRO_DIM, 1)

    status_text = "SCANNING"
    target_centered = False

    if AUTO_TUNE:
        if target_box is not None:
            bx1, by1, bx2, by2 = target_box.xyxy[0].cpu().numpy()
            approx_dist = (REAL_BALL_WIDTH_M * FOCAL_LENGTH) / max(bx2 - bx1, 1.0)
            if approx_dist >= WEAPON_RANGE_M: CONFIDENCE_THRESHOLD = float(MIN_CONF)
            elif approx_dist <= 0.5: CONFIDENCE_THRESHOLD = float(MAX_CONF)
            else:
                ratio = (approx_dist - 0.5) / (WEAPON_RANGE_M - 0.5)
                CONFIDENCE_THRESHOLD = float(np.clip(MAX_CONF - (ratio * (MAX_CONF - MIN_CONF)), MIN_CONF, MAX_CONF))
        else:
            CONFIDENCE_THRESHOLD = float(MIN_CONF)
    
    cx, cy, w, h = 0, 0, 0, 0
    curr_dist = 0.0
    pan_angle, tilt_angle = 90.0, 90.0
    log_status = "LOST"

    # ==========================================
    # Targeting System
    # ==========================================
    if target_box is not None:
        status_text = "LOCKED"
        x1, y1, x2, y2 = target_box.xyxy[0].cpu().numpy()
        cx, cy = (x1 + x2) / 2, (y1 + y2) / 2
        w, h = max(x2 - x1, 1.0), max(y2 - y1, 1.0)
        
        cv2.rectangle(annotated_frame, (int(x1), int(y1)), (int(x2), int(y2)), RETRO_GREEN, 2)
        cv2.drawMarker(annotated_frame, (int(cx), int(cy)), RETRO_GREEN, cv2.MARKER_CROSS, 20, 2)
        
        raw_dist = (REAL_BALL_WIDTH_M * FOCAL_LENGTH) / w
        dist_history.append(raw_dist)
        if len(dist_history) > DIST_BUFFER_SIZE: dist_history.pop(0)
        curr_dist = sum(dist_history) / len(dist_history)

        dx_aim, dy_aim = int(cx - screen_cx), int(cy - screen_cy)
        relative_pan = np.degrees(np.arctan2(dx_aim, FOCAL_LENGTH))
        relative_tilt = np.degrees(np.arctan2(dy_aim, FOCAL_LENGTH))
        pan_angle = np.clip(90 + relative_pan, 0, 180)
        tilt_angle = np.clip(90 - relative_tilt, 0, 180)

        send_to_fpga(arduino_serial, cx, cy, w, h)
        
        if (abs(dx_aim) <= DEADBAND_SIZE and abs(dy_aim) <= DEADBAND_SIZE):
            target_centered = True
            
        log_status = "CENTERED" if target_centered else "TRACKING"

        laser_color = RETRO_ALERT if target_centered else RETRO_DIM
        cv2.line(annotated_frame, (screen_cx, screen_cy), (int(cx), int(cy)), laser_color, 2 if target_centered else 1)

    else:
        dist_history, prev_dist = [], None

    # ==========================================
    # HUD & Radar UI
    # ==========================================
    cross_color = RETRO_ALERT if target_centered else RETRO_GREEN
    cross_thickness = 2
    cv2.circle(annotated_frame, (screen_cx, screen_cy), DEADBAND_SIZE, cross_color, 1, cv2.LINE_AA)
    cv2.line(annotated_frame, (screen_cx - DEADBAND_SIZE - 20, screen_cy), (screen_cx - 10, screen_cy), cross_color, cross_thickness)
    cv2.line(annotated_frame, (screen_cx + 10, screen_cy), (screen_cx + DEADBAND_SIZE + 20, screen_cy), cross_color, cross_thickness)
    cv2.line(annotated_frame, (screen_cx, screen_cy - DEADBAND_SIZE - 20), (screen_cx, screen_cy - 10), cross_color, cross_thickness)
    cv2.line(annotated_frame, (screen_cx, screen_cy + 10), (screen_cx, screen_cy + DEADBAND_SIZE + 20), cross_color, cross_thickness)

    radar_size = 200
    radar_x = TARGET_WIDTH - radar_size - 20
    radar_y = 20
    radar_img = np.zeros((radar_size, radar_size, 3), dtype=np.uint8)
    cam_radar_x, cam_radar_y = radar_size // 2, radar_size - 20
    scale_px_per_m = 40  
    kill_radius = int(WEAPON_RANGE_M * scale_px_per_m)
    
    cv2.ellipse(radar_img, (cam_radar_x, cam_radar_y), (kill_radius, kill_radius), 0, 180, 360, (0, 50, 0), -1)
    cv2.circle(radar_img, (cam_radar_x, cam_radar_y), 6, RETRO_GREEN, -1)
    
    if target_box is not None:
        real_x = ((cx - screen_cx) * curr_dist) / FOCAL_LENGTH
        radar_ball_x = np.clip(int(cam_radar_x + (real_x * scale_px_per_m)), 0, radar_size - 1)
        radar_ball_y = np.clip(int(cam_radar_y - (curr_dist * scale_px_per_m)), 0, radar_size - 1)
        r_color = RETRO_ALERT if target_centered else RETRO_GREEN
        cv2.circle(radar_img, (radar_ball_x, radar_ball_y), 5, r_color, -1)
        cv2.line(radar_img, (cam_radar_x, cam_radar_y), (radar_ball_x, radar_ball_y), r_color, 1)

    annotated_frame[radar_y:radar_y+radar_size, radar_x:radar_x+radar_size] = radar_img
    cv2.rectangle(annotated_frame, (radar_x, radar_y), (radar_x+radar_size, radar_y+radar_size), RETRO_BORDER, 2)
    cv2.putText(annotated_frame, "RADAR SYS", (radar_x + 5, radar_y + 20), cv2.FONT_HERSHEY_SIMPLEX, 0.5, RETRO_GREEN, 1)

    curr_frame_time = time.time()
    real_fps = 1.0 / max(curr_frame_time - prev_frame_time, 0.001)
    prev_frame_time = curr_frame_time

    info_w = 260 
    info_h = 420  
    info_x = radar_x
    info_y = radar_y + radar_size + 15
    
    cv2.rectangle(annotated_frame, (info_x, info_y), (info_x + info_w, info_y + info_h), RETRO_BG, -1)
    cv2.rectangle(annotated_frame, (info_x, info_y), (info_x + info_w, info_y + info_h), RETRO_BORDER, 2)
    split_y = info_y + 190
    cv2.line(annotated_frame, (info_x, split_y), (info_x + info_w, split_y), RETRO_BORDER, 1)

    yp = info_y + 25
    has_tgt = target_box is not None
    tgt_c = RETRO_GREEN if has_tgt else RETRO_DIM 
    
    cv2.putText(annotated_frame, "[ AI VISION CORE ]", (info_x + 10, yp), cv2.FONT_HERSHEY_SIMPLEX, 0.55, RETRO_GREEN, 2); yp += 25
    cv2.putText(annotated_frame, f"STATUS: {status_text}", (info_x + 10, yp), cv2.FONT_HERSHEY_SIMPLEX, 0.5, RETRO_GREEN if status_text=="LOCKED" else RETRO_ALERT, 1); yp += 22
    cv2.putText(annotated_frame, f"FPS   : {real_fps:.1f}", (info_x + 10, yp), cv2.FONT_HERSHEY_SIMPLEX, 0.5, RETRO_GREEN, 1); yp += 22
    cv2.putText(annotated_frame, f"CONF  : {CONFIDENCE_THRESHOLD:.2f}", (info_x + 10, yp), cv2.FONT_HERSHEY_SIMPLEX, 0.5, RETRO_GREEN, 1); yp += 22
    
    dist_str = f"{curr_dist:.2f} M" if has_tgt else "- M"
    cv2.putText(annotated_frame, f"DIST  : {dist_str}", (info_x + 10, yp), cv2.FONT_HERSHEY_SIMPLEX, 0.5, tgt_c, 1); yp += 22
    
    val_cx, val_cy = (int(cx), int(cy)) if has_tgt else ("-", "-")
    cv2.putText(annotated_frame, f"TGT X : {val_cx} | Y : {val_cy}", (info_x + 10, yp), cv2.FONT_HERSHEY_SIMPLEX, 0.5, tgt_c, 1); yp += 22
    
    val_w, val_h = (int(w), int(h)) if has_tgt else ("-", "-")
    cv2.putText(annotated_frame, f"TGT W : {val_w} | H : {val_h}", (info_x + 10, yp), cv2.FONT_HERSHEY_SIMPLEX, 0.5, tgt_c, 1); yp += 22

    yp = split_y + 25
    is_online = fpga_data['online']
    fpga_c = RETRO_GREEN if is_online else RETRO_DIM 

    cv2.putText(annotated_frame, "[ FPGA TELEMETRY ]", (info_x + 10, yp), cv2.FONT_HERSHEY_SIMPLEX, 0.55, RETRO_GREEN, 2); yp += 25
    link_txt = "ONLINE" if is_online else "OFFLINE"
    cv2.putText(annotated_frame, f"LINK  : {link_txt}", (info_x + 10, yp), cv2.FONT_HERSHEY_SIMPLEX, 0.5, RETRO_GREEN if is_online else RETRO_ALERT, 1); yp += 22
    
    fps_str = str(fpga_data['fps']) if is_online else "-"
    cv2.putText(annotated_frame, f"FPS   : {fps_str}", (info_x + 10, yp), cv2.FONT_HERSHEY_SIMPLEX, 0.5, fpga_c, 1); yp += 22
    
    deg_p, deg_t = (fpga_data['pan_deg'], fpga_data['tilt_deg']) if is_online else ("-", "-")
    cv2.putText(annotated_frame, f"DEG P : {deg_p} | T : {deg_t}", (info_x + 10, yp), cv2.FONT_HERSHEY_SIMPLEX, 0.5, fpga_c, 1); yp += 22
    
    vel_p, vel_t = (fpga_data['v_pan'], fpga_data['v_tilt']) if is_online else ("-", "-")
    cv2.putText(annotated_frame, f"VEL P : {vel_p} | T : {vel_t}", (info_x + 10, yp), cv2.FONT_HERSHEY_SIMPLEX, 0.5, fpga_c, 1); yp += 22
    
    pwm_p = fpga_data['pan_pulse'] if is_online else "-"
    cv2.putText(annotated_frame, f"PWM P : {pwm_p}", (info_x + 10, yp), cv2.FONT_HERSHEY_SIMPLEX, 0.5, fpga_c, 1); yp += 22
    
    pwm_t = fpga_data['tilt_pulse'] if is_online else "-"
    cv2.putText(annotated_frame, f"PWM T : {pwm_t}", (info_x + 10, yp), cv2.FONT_HERSHEY_SIMPLEX, 0.5, fpga_c, 1); yp += 22
    
    time_str = f"{fpga_data['timestamp_ms']} ms" if is_online else "- ms"
    cv2.putText(annotated_frame, f"TIME  : {time_str}", (info_x + 10, yp), cv2.FONT_HERSHEY_SIMPLEX, 0.5, fpga_c, 1); yp += 22

    sys_y = TARGET_HEIGHT - 30
    
    cv2.putText(annotated_frame, "REC [R]:", (20, sys_y), cv2.FONT_HERSHEY_SIMPLEX, 0.5, RETRO_GRAY, 1)
    cv2.putText(annotated_frame, "ON" if is_recording else "OFF", (95, sys_y), cv2.FONT_HERSHEY_SIMPLEX, 0.5, RETRO_ALERT if is_recording else RETRO_GRAY, 1)
    
    cv2.putText(annotated_frame, "| CSV [L]:", (140, sys_y), cv2.FONT_HERSHEY_SIMPLEX, 0.5, RETRO_GRAY, 1)
    cv2.putText(annotated_frame, "ON" if is_csv_logging else "OFF", (225, sys_y), cv2.FONT_HERSHEY_SIMPLEX, 0.5, RETRO_GREEN if is_csv_logging else RETRO_GRAY, 1)
    
    cv2.putText(annotated_frame, f"| Focus Length [C, [ / ]]: {FOCAL_LENGTH:.1f}", (275, sys_y), cv2.FONT_HERSHEY_SIMPLEX, 0.5, RETRO_GRAY, 1)

    # ==========================================
    # Data Logging & Real-time Flush
    # ==========================================
    elapsed = round(time.time() - start_program_time, 3)
    current_row_data = {
        'Time_s': elapsed, 'AI_Status': log_status, 'AI_Conf': round(CONFIDENCE_THRESHOLD, 2),
        'AI_X': int(cx), 'AI_Y': int(cy), 'AI_W': int(w), 'AI_H': int(h), 'AI_Dist_M': round(curr_dist, 2), 
        'Target_Pan_Deg': round(pan_angle, 2), 'Target_Tilt_Deg': round(tilt_angle, 2),
        'FPGA_Valid': fpga_data["valid"], 'FPGA_Time_ms': fpga_data["timestamp_ms"], 
        'FPGA_X': fpga_data["x"], 'FPGA_Y': fpga_data["y"], 'FPGA_W': fpga_data["w"], 'FPGA_H': fpga_data["h"],
        'Actual_Pan_Deg': fpga_data["pan_deg"], 'Actual_Tilt_Deg': fpga_data["tilt_deg"], 
        'FPGA_Vel_Pan': fpga_data["v_pan"], 'FPGA_Vel_Tilt': fpga_data["v_tilt"],
        'FPGA_Pulse_Pan': fpga_data["pan_pulse"], 'FPGA_Pulse_Tilt': fpga_data["tilt_pulse"], 'FPGA_FPS': fpga_data["fps"],
        'PID_Target_Pan': fpga_data["pid_tgt_pan"], 'PID_Target_Tilt': fpga_data["pid_tgt_tilt"],
        'PID_Err_X': fpga_data["pid_err_x"], 'PID_Err_Y': fpga_data["pid_err_y"],
        'PID_Integral_X': fpga_data["pid_int_x"], 'PID_Integral_Y': fpga_data["pid_int_y"]
    }
    
    if is_csv_logging and csv_writer is not None:
        csv_writer.writerow(list(current_row_data.values()))
        csv_file.flush() # Force write to disk for the live dashboard

    if is_recording and recorder_thread is not None:
        recorder_thread.add_frame(annotated_frame)

    cv2.imshow("Automated Object Tracking System", annotated_frame)
    
    # ==========================================
    # Key Bindings
    # ==========================================
    key = cv2.waitKeyEx(1)
    char_key = key & 0xFF
    
    if char_key == ord('q') or char_key == 27:
        break
    
    elif char_key == ord('l') or char_key == ord('L'):
        is_csv_logging = not is_csv_logging
        if is_csv_logging:
            csv_filename = f"step_response_{time.strftime('%Y%m%d_%H%M%S')}.csv"
            csv_file = open(csv_filename, mode='w', newline='')
            csv_writer = csv.writer(csv_file)
            csv_writer.writerow(LOG_HEADER)
            print(f"[INFO] Started logging CSV: {csv_filename}")
        else:
            if csv_file is not None: csv_file.close(); csv_file = None
            print("[INFO] Stopped logging CSV.")
            
    elif char_key == ord('r') or char_key == ord('R'):
        is_recording = not is_recording  
        if is_recording:
            filename = f"record_{time.strftime('%Y%m%d-%H%M%S')}.avi"
            recorder_thread = VideoRecorder(filename, fourcc, RECORD_FPS, TARGET_WIDTH, TARGET_HEIGHT)
            recorder_thread.start()
            print(f"[INFO] Started recording video: {filename}")
        else:
            if recorder_thread is not None:
                recorder_thread.stop()
                recorder_thread.join()
                recorder_thread = None
            print("[INFO] Stopped recording video.")
            
    elif char_key == ord('a') or char_key == ord('A'): 
        AUTO_TUNE = not AUTO_TUNE
        
    elif char_key == ord('c') or char_key == ord('C'):
        if target_box is not None:
            FOCAL_LENGTH = (CALIBRATION_DIST_M * w) / REAL_BALL_WIDTH_M
            print(f"[INFO] Calibration Success. Focal Length set to: {FOCAL_LENGTH:.2f}")

    elif char_key == ord(']'): 
        FOCAL_LENGTH += 10.0
        print(f"[INFO] Focal Length increased to: {FOCAL_LENGTH:.1f}")
        
    elif char_key == ord('['): 
        FOCAL_LENGTH = max(10.0, FOCAL_LENGTH - 10.0) 
        print(f"[INFO] Focal Length decreased to: {FOCAL_LENGTH:.1f}")

telemetry_sys.stop()
cam_stream.stop()

if csv_file is not None: csv_file.close()
if recorder_thread is not None:
    recorder_thread.stop()
    recorder_thread.join()
    
cv2.destroyAllWindows()
if arduino_serial is not None: arduino_serial.close()
print("[INFO] System terminated gracefully.")