import tkinter as tk
from tkinter import ttk, messagebox
import serial
import serial.tools.list_ports
import threading
import queue
import csv
import time
from datetime import datetime

FINGERS = [
    ('G', 'Ngón G (Cái)',    0.12),
    ('Y', 'Ngón Y (Trỏ)',    0.22),
    ('R', 'Ngón R (Giữa)',   0.22),
    ('B', 'Ngón B (Áp út)',  0.22),
    ('O', 'Ngón O (Út)',     0.22),
]

class RobotHandGUI:
    def __init__(self, root):
        self.root = root
        self.root.title("Bảng Điều Khiển & Khảo Sát Lực Bàn Tay Robot 5 Ngón")
        self.root.geometry("1220x720")
        self.root.minsize(1120, 680)

        self.ser = None
        self.running = False
        self.data_queue = queue.Queue()
        self.csv_file = None
        self.csv_writer = None
        self.record_start_t = 0
        self.last_mg90_sent = {k: 90 for k, _, _ in FINGERS}

        self._build_ui()
        self._refresh_ports()
        self.root.after(40, self._process_queue)
        self.root.protocol("WM_DELETE_WINDOW", self._on_close)

    def _build_ui(self):
        # 1. Thanh kết nối Serial & Ghi CSV
        top = ttk.LabelFrame(self.root, text="Kết nối ESP32 & Ghi dữ liệu khảo sát", padding=8)
        top.pack(fill="x", padx=10, pady=(8, 4))

        ttk.Label(top, text="Cổng COM:").pack(side="left")
        self.port_var = tk.StringVar()
        self.port_combo = ttk.Combobox(top, textvariable=self.port_var, width=18, state="readonly")
        self.port_combo.pack(side="left", padx=5)

        ttk.Button(top, text="Làm mới", command=self._refresh_ports).pack(side="left", padx=3)
        self.btn_connect = ttk.Button(top, text="Kết nối", command=self._toggle_connect)
        self.btn_connect.pack(side="left", padx=5)

        self.lbl_conn = ttk.Label(top, text="● Chưa kết nối", foreground="red", font=("Segoe UI", 9, "bold"))
        self.lbl_conn.pack(side="left", padx=10)

        self.btn_csv = ttk.Button(top, text="● Bắt đầu ghi CSV", command=self._toggle_csv)
        self.btn_csv.pack(side="right", padx=5)

        # 2. Panel điều khiển tổng & Cảm biến lòng bàn tay
        ctrl = ttk.LabelFrame(self.root, text="Điều khiển chung & Cảm biến Lòng bàn tay (GPIO 39)", padding=8)
        ctrl.pack(fill="x", padx=10, pady=4)

        row1 = ttk.Frame(ctrl)
        row1.pack(fill="x", pady=(0, 6))

        ttk.Label(row1, text="Lực Lòng bàn tay:", font=("Segoe UI", 9, "bold")).pack(side="left")
        self.pb_palm = ttk.Progressbar(row1, maximum=4095, length=160)
        self.pb_palm.pack(side="left", padx=8)
        self.lbl_palm = ttk.Label(row1, text="0  (Mốc: 0)", width=15, font=("Consolas", 10, "bold"))
        self.lbl_palm.pack(side="left")

        self.lbl_total = ttk.Label(row1, text="Tổng 5 ngón: 0 / 0", font=("Consolas", 10, "bold"), foreground="#0055aa")
        self.lbl_total.pack(side="left", padx=12)

        tk.Button(row1, text="DỪNG KHẨN CẤP (ALLS)", bg="#d93025", fg="white", font=("Segoe UI", 9, "bold"),
                  command=self._emergency_stop).pack(side="right", padx=4)
        ttk.Button(row1, text="Mở tất cả (ALLO)", command=lambda: self.send_cmd("ALLO")).pack(side="right", padx=4)
        ttk.Button(row1, text="Nắm tất cả (ALLC)", command=lambda: self.send_cmd("ALLC")).pack(side="right", padx=4)

        row2 = ttk.Frame(ctrl)
        row2.pack(fill="x")

        self.var_auto = tk.BooleanVar(value=False)
        ttk.Checkbutton(row2, text="Tự nắm khi đặt vật (Palm)", variable=self.var_auto,
                        command=lambda: self.send_cmd(f"AUTO {1 if self.var_auto.get() else 0}")).pack(side="left", padx=(0, 12))

        self.var_fsr_stop = tk.BooleanVar(value=True)
        ttk.Checkbutton(row2, text="Dừng khi đạt lực FSR", variable=self.var_fsr_stop,
                        command=lambda: self.send_cmd(f"FSRSTOP {1 if self.var_fsr_stop.get() else 0}")).pack(side="left", padx=(0, 12))

        ttk.Label(row2, text="Hệ số K:").pack(side="left")
        self.entry_k = ttk.Entry(row2, width=6)
        self.entry_k.insert(0, "1.0")
        self.entry_k.pack(side="left", padx=3)
        ttk.Button(row2, text="Đặt K", width=6, command=self._apply_k).pack(side="left", padx=(0, 10))

        ttk.Label(row2, text="Ngưỡng thủ công:").pack(side="left")
        self.entry_thr = ttk.Entry(row2, width=6)
        self.entry_thr.insert(0, "1500")
        self.entry_thr.pack(side="left", padx=3)
        ttk.Button(row2, text="Đặt", width=5, command=self._apply_thr).pack(side="left", padx=(0, 12))

        ttk.Label(row2, text="MG90 chung:").pack(side="left")
        self.all_mg90_var = tk.IntVar(value=90)
        self.scale_all_mg90 = ttk.Scale(row2, from_=70, to=110, orient="horizontal", length=110,
                                        variable=self.all_mg90_var, command=self._on_all_mg90)
        self.scale_all_mg90.pack(side="left", padx=4)
        self.lbl_all_mg90 = ttk.Label(row2, text="90°", width=4)
        self.lbl_all_mg90.pack(side="left")

        # 3. Bảng 5 ngón tay (Cái -> Trỏ -> Giữa -> Áp út -> Út)
        grid_frame = ttk.LabelFrame(self.root, text="Điều khiển từng ngón & Phản hồi cảm biến FSR / Công tắc hành trình", padding=8)
        grid_frame.pack(fill="both", expand=True, padx=10, pady=4)

        headers = ["Ngón tay", "Trạng thái", "Servo Gốc (MG996R)", "Đầu ngón MG90 (G: 0°-180°)", "Cảm biến lực FSR (0-4095)", "Limit", "Trọng số W"]
        for col, text in enumerate(headers):
            ttk.Label(grid_frame, text=text, font=("Segoe UI", 9, "bold")).grid(row=0, column=col, padx=6, pady=4, sticky="w")

        self.widgets = {}
        for idx, (key, name, default_w) in enumerate(FINGERS, start=1):
            ttk.Label(grid_frame, text=name, font=("Segoe UI", 9, "bold")).grid(row=idx, column=0, padx=6, pady=8, sticky="w")

            lbl_state = ttk.Label(grid_frame, text="IDLE", width=10, font=("Consolas", 9, "bold"))
            lbl_state.grid(row=idx, column=1, padx=4, sticky="w")

            f_btn = ttk.Frame(grid_frame)
            f_btn.grid(row=idx, column=2, padx=4)
            ttk.Button(f_btn, text="Gập", width=5, command=lambda k=key: self.send_cmd(f"{k}C")).pack(side="left", padx=2)
            ttk.Button(f_btn, text="Dừng", width=5, command=lambda k=key: self.send_cmd(f"{k}S")).pack(side="left", padx=2)
            ttk.Button(f_btn, text="Mở", width=5, command=lambda k=key: self.send_cmd(f"{k}O")).pack(side="left", padx=2)

            f_mg = ttk.Frame(grid_frame)
            f_mg.grid(row=idx, column=3, padx=4)
            mg_var = tk.IntVar(value=90)
            lbl_ang = ttk.Label(f_mg, text="90°", width=5, font=("Consolas", 9))
            min_ang, max_ang = (0, 180) if key == 'G' else (70, 110)
            sc = ttk.Scale(f_mg, from_=min_ang, to=max_ang, orient="horizontal", length=140, variable=mg_var,
                           command=lambda val, k=key, lbl=lbl_ang: self._on_mg90_change(k, val, lbl))
            sc.pack(side="left")
            lbl_ang.pack(side="left", padx=4)

            f_fsr = ttk.Frame(grid_frame)
            f_fsr.grid(row=idx, column=4, padx=6)
            pb = ttk.Progressbar(f_fsr, maximum=4095, length=180)
            pb.pack(side="left")
            lbl_fsr = ttk.Label(f_fsr, text="   0 / 1500", width=12, font=("Consolas", 9, "bold"))
            lbl_fsr.pack(side="left", padx=5)

            lbl_lim = tk.Label(grid_frame, text="KHÔNG", width=7, bg="#e0e0e0", fg="#333", font=("Segoe UI", 8, "bold"), relief="groove")
            lbl_lim.grid(row=idx, column=5, padx=6)

            ent_w = ttk.Entry(grid_frame, width=6, justify="center")
            ent_w.insert(0, str(default_w))
            ent_w.grid(row=idx, column=6, padx=6)

            self.widgets[key] = {
                'state': lbl_state, 'mg_var': mg_var, 'mg_lbl': lbl_ang,
                'pb': pb, 'fsr': lbl_fsr, 'lim': lbl_lim, 'w': ent_w
            }

        ttk.Button(grid_frame, text="Cập nhật 5 trọng số W", command=self._apply_weights).grid(row=6, column=6, pady=6)

        # 4. Nhật ký phản hồi ESP32
        log_frame = ttk.LabelFrame(self.root, text="Nhật ký phản hồi ESP32", padding=6)
        log_frame.pack(fill="both", expand=False, padx=10, pady=(4, 10))
        self.txt_log = tk.Text(log_frame, height=6, font=("Consolas", 9), state="disabled", bg="#1e1e1e", fg="#d4d4d4")
        self.txt_log.pack(fill="both", expand=True)

    # --- Quản lý Serial ---
    def _refresh_ports(self):
        ports = [p.device for p in serial.tools.list_ports.comports()]
        self.port_combo['values'] = ports
        if ports:
            self.port_combo.current(0)

    def _toggle_connect(self):
        if self.ser and self.ser.is_open:
            self._disconnect()
        else:
            port = self.port_var.get()
            if not port:
                messagebox.showwarning("Lỗi", "Chưa chọn cổng COM.")
                return
            try:
                self.ser = serial.Serial()
                self.ser.port = port
                self.ser.baudrate = 115200
                self.ser.timeout = 0.1
                self.ser.dtr = False
                self.ser.rts = False
                self.ser.open()
                self.running = True
                threading.Thread(target=self._read_loop, daemon=True).start()
                self.btn_connect.config(text="Ngắt kết nối")
                self.lbl_conn.config(text=f"● Đã kết nối ({port})", foreground="green")
                self._append_log(f"Đã mở cổng {port} @ 115200 baud.")
            except Exception as e:
                messagebox.showerror("Không thể kết nối", f"Hãy đóng Arduino Serial Monitor / Thonny trước khi kết nối!\nChi tiết: {e}")

    def _disconnect(self):
        self.running = False
        if self.ser and self.ser.is_open:
            try:
                self.ser.close()
            except Exception:
                pass
        self.btn_connect.config(text="Kết nối")
        self.lbl_conn.config(text="● Chưa kết nối", foreground="red")
        self._append_log("Đã ngắt kết nối.")

    def send_cmd(self, cmd):
        if self.ser and self.ser.is_open:
            try:
                self.ser.write((cmd + "\n").encode("utf-8"))
            except Exception as e:
                self._append_log(f"Lỗi gửi lệnh: {e}")

    def _read_loop(self):
        while self.running and self.ser and self.ser.is_open:
            try:
                line = self.ser.readline().decode("utf-8", errors="ignore").strip()
                if line:
                    self.data_queue.put(line)
            except Exception:
                break

    # --- Cập nhật giao diện & Ghi CSV ---
    def _process_queue(self):
        while not self.data_queue.empty():
            line = self.data_queue.get_nowait()
            if line.startswith("DATA,"):
                self._handle_data(line)
            elif line.startswith("MSG:"):
                self._append_log(line[4:])
        self.root.after(40, self._process_queue)

    def _handle_data(self, line):
        parts = line.split(",")
        if len(parts) != 24:
            return
        try:
            palm = int(parts[1])
            moc = int(parts[2])
            tot_target = int(parts[3])
            forces = [int(x) for x in parts[4:9]]
            targets = [int(x) for x in parts[9:14]]
            lims = [int(x) for x in parts[14:19]]
            states = parts[19:24]
        except ValueError:
            return

        self.pb_palm['value'] = palm
        self.lbl_palm.config(text=f"{palm:4d} (Mốc: {moc:4d})")
        tot_force = sum(forces)
        self.lbl_total.config(text=f"Tổng 5 ngón: {tot_force:5d} / {tot_target:5d}")

        for i, (key, _, _) in enumerate(FINGERS):
            w = self.widgets[key]
            w['pb']['value'] = forces[i]
            w['fsr'].config(text=f"{forces[i]:4d} / {targets[i]:4d}",
                            foreground=("green" if forces[i] >= targets[i] else "black"))
            w['state'].config(text=states[i],
                              foreground=("blue" if states[i] == "GRASPING" else ("green" if states[i] == "GRASPED" else "black")))
            if lims[i] == 1:
                w['lim'].config(text="CHẠM", bg="#34a853", fg="white")
            else:
                w['lim'].config(text="KHÔNG", bg="#e0e0e0", fg="#333")

        if self.csv_writer:
            t_sec = round(time.time() - self.record_start_t, 3)
            self.csv_writer.writerow([t_sec, palm, moc, tot_force, tot_target] + forces + targets + lims)

    # --- Sự kiện điều khiển ---
    def _emergency_stop(self):
        self.send_cmd("ALLS")
        self.var_auto.set(False)
        self.send_cmd("AUTO 0")

    def _on_mg90_change(self, key, val, lbl):
        angle = int(round(float(val)))
        lbl.config(text=f"{angle}°")
        if angle != self.last_mg90_sent[key]:
            self.last_mg90_sent[key] = angle
            self.send_cmd(f"{key}A{angle}")

    def _on_all_mg90(self, val):
        angle = int(round(float(val)))
        self.lbl_all_mg90.config(text=f"{angle}°")
        self.send_cmd(f"ALLA{angle}")
        for key, _, _ in FINGERS:
            self.last_mg90_sent[key] = angle
            self.widgets[key]['mg_var'].set(angle)
            self.widgets[key]['mg_lbl'].config(text=f"{angle}°")

    def _apply_k(self):
        self.send_cmd(f"K {self.entry_k.get().strip()}")

    def _apply_thr(self):
        self.send_cmd(f"THR {self.entry_thr.get().strip()}")

    def _apply_weights(self):
        ws = [self.widgets[k]['w'].get().strip() for k, _, _ in FINGERS]
        self.send_cmd("W " + " ".join(ws))

    def _toggle_csv(self):
        if self.csv_file is None:
            fname = f"khao_sat_luc_{datetime.now().strftime('%Y%m%d_%H%M%S')}.csv"
            self.csv_file = open(fname, "w", newline="", encoding="utf-8-sig")
            self.csv_writer = csv.writer(self.csv_file)
            self.csv_writer.writerow(["Time_s", "Palm", "Moc", "Total_FSR", "Total_Target",
                                      "FSR_G_Cai", "FSR_Y_Tro", "FSR_R_Giua", "FSR_B_ApUt", "FSR_O_Ut",
                                      "Tgt_G", "Tgt_Y", "Tgt_R", "Tgt_B", "Tgt_O",
                                      "Lim_G", "Lim_Y", "Lim_R", "Lim_B", "Lim_O"])
            self.record_start_t = time.time()
            self.btn_csv.config(text="■ Dừng ghi CSV")
            self._append_log(f"Đang ghi dữ liệu vào file: {fname}")
        else:
            self.csv_file.close()
            self.csv_file = None
            self.csv_writer = None
            self.btn_csv.config(text="● Bắt đầu ghi CSV")
            self._append_log("Đã lưu và đóng file CSV.")

    def _append_log(self, text):
        self.txt_log.config(state="normal")
        self.txt_log.insert("end", f"[{datetime.now().strftime('%H:%M:%S')}] {text}\n")
        self.txt_log.see("end")
        self.txt_log.config(state="disabled")

    def _on_close(self):
        if self.csv_file:
            self.csv_file.close()
        self._disconnect()
        self.root.destroy()

if __name__ == "__main__":
    root = tk.Tk()
    app = RobotHandGUI(root)
    root.mainloop()