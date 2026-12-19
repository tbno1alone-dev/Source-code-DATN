import cv2
from ultralytics import YOLO
import supervision as sv
import serial
import time
import customtkinter as ctk
import threading

# ================== CẤU HÌNH ==================
MODEL_PATH = r"D:/Doantotnghiep/Đo-an-tot-nghiep/Đo-an-tot-nghiep/PythonProject/runs/detect/electrocom61_training3/weights/best.pt"
SERIAL_PORT = 'COM10'
BAUD_RATE = 9600

MAPPING = {
    "Relay-Module": b'1',
    "IR-Sensor": b'2',
    "7-Segment-Display": b'3'
}

# ================== BIẾN TOÀN CỤC ==================
count = [0, 0, 0, 0]          # 1,2,3,4
status_text = "Ready"
motor_text = "ON"
running = True

# ================== GUI ==================
class App(ctk.CTk):
    def __init__(self):
        super().__init__()
        self.title("Giám sát phân loại linh kiện")
        self.geometry("480x420")
        self.protocol("WM_DELETE_WINDOW", self.on_close)

        ctk.CTkLabel(self, text="HỆ THỐNG PHÂN LOẠI", 
                     font=ctk.CTkFont(size=20, weight="bold")).pack(pady=12)

        frame = ctk.CTkFrame(self)
        frame.pack(padx=20, pady=5, fill="x")

        names = ["Relay (1)", "IR Sensor (2)", "7-Segment (3)", "Reject (4)"]
        self.lbls = []
        for name in names:
            row = ctk.CTkFrame(frame, fg_color="transparent")
            row.pack(fill="x", pady=3, padx=8)
            ctk.CTkLabel(row, text=name, width=130, anchor="w").pack(side="left")
            lbl = ctk.CTkLabel(row, text="0", font=ctk.CTkFont(size=18, weight="bold"))
            lbl.pack(side="right")
            self.lbls.append(lbl)

        self.total_lbl = ctk.CTkLabel(self, text="Tổng: 0", font=ctk.CTkFont(size=15))
        self.total_lbl.pack(pady=4)
        self.rate_lbl = ctk.CTkLabel(self, text="Tỉ lệ lỗi: 0%", font=ctk.CTkFont(size=15))
        self.rate_lbl.pack()

        self.motor_lbl = ctk.CTkLabel(self, text="Motor: ON", font=ctk.CTkFont(size=15))
        self.motor_lbl.pack(pady=8)
        self.status_lbl = ctk.CTkLabel(self, text="Trạng thái: Ready", font=ctk.CTkFont(size=15))
        self.status_lbl.pack()

        ctk.CTkButton(self, text="Reset bộ đếm", command=self.reset).pack(pady=12)

        self.update_gui()

    def update_gui(self):
        global count, status_text, motor_text
        for i in range(4):
            self.lbls[i].configure(text=str(count[i]))
        total = sum(count)
        reject = count[3]
        rate = (reject / total * 100) if total > 0 else 0
        self.total_lbl.configure(text=f"Tổng: {total}")
        self.rate_lbl.configure(text=f"Tỉ lệ lỗi: {rate:.1f}%")
        self.motor_lbl.configure(text=f"Motor: {motor_text.replace('Motor: ', '').strip()}")
        self.status_lbl.configure(text=f"Trạng thái: {status_text}")
        self.after(300, self.update_gui)

    def reset(self):
        global count
        count = [0, 0, 0, 0]
        if arduino and arduino.is_open:
            arduino.write(b'R')
            arduino.flush()

    def on_close(self):
        global running
        running = False
        self.destroy()

# ================== LUỒNG AI ==================
def ai_loop(arduino):
    global count, status_text, motor_text, running

    model = YOLO(MODEL_PATH)
    tracker = sv.ByteTrack()
    cap = cv2.VideoCapture(0)

    waiting_for_command = False
    detect_start_time = 0
    DETECT_TIMEOUT = 2.0

    while running:
        ret, frame = cap.read()
        if not ret:
            break

        # Đọc Serial
        if arduino.in_waiting > 0:
            msg = arduino.readline().decode('utf-8', errors='ignore').strip()
            if msg == "OBJECT_DETECTED":
                print("🚀 Vật ở IR1")
                waiting_for_command = True
                detect_start_time = time.time()
                status_text = "Waiting AI"
            elif msg.startswith("STATS:"):
                try:
                    data = msg.replace("STATS:", "").split(",")
                    count[0] = int(data[0])
                    count[1] = int(data[1])
                    count[2] = int(data[2])
                    count[3] = int(data[3])
                    status_text = data[4]
                    motor_text = data[5] if len(data) > 5 else motor_text
                except:
                    pass

        results = model(frame, conf=0.45)[0]
        detections = sv.Detections.from_ultralytics(results)
        detections = tracker.update_with_detections(detections)

        if waiting_for_command:
            found = False
            for detection in detections:
                class_id = int(detection[3])
                class_name = model.names[class_id]
                if class_name in MAPPING:
                    cmd = MAPPING[class_name]
                    arduino.write(cmd)
                    arduino.flush()
                    print(f"🔥 Nạp: {class_name}")
                    waiting_for_command = False
                    found = True
                    break

            if not found and (time.time() - detect_start_time > DETECT_TIMEOUT):
                arduino.write(b'4')
                arduino.flush()
                print("⚠️ Gửi 4")
                waiting_for_command = False

        # Hiển thị camera
        labels = [
            f"{model.names[int(cid)]} {conf:.2f}"
            for cid, conf in zip(detections.class_id, detections.confidence)
        ]
        annotated = sv.BoxAnnotator().annotate(scene=frame, detections=detections)
        annotated = sv.LabelAnnotator().annotate(scene=annotated, detections=detections, labels=labels)
        cv2.imshow("Camera AI", annotated)

        if cv2.waitKey(1) & 0xFF == ord('q'):
            running = False
            break

    cap.release()
    cv2.destroyAllWindows()
    arduino.close()

# ================== MAIN ==================
if __name__ == "__main__":
    try:
        arduino = serial.Serial(SERIAL_PORT, BAUD_RATE, timeout=0.1)
        arduino.dsrdtr = False
        time.sleep(2)
        print("✅ Kết nối Arduino thành công")
    except Exception as e:
        print("❌ Lỗi Serial:", e)
        exit()

    # Chạy AI ở thread riêng
    t = threading.Thread(target=ai_loop, args=(arduino,), daemon=True)
    t.start()

    # Chạy GUI
    app = App()
    app.mainloop()
    running = False
