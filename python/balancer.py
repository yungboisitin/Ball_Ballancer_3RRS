import sys
import numpy as np
from PyQt6.QtWidgets import (QApplication, QMainWindow, QWidget, QVBoxLayout, 
                             QHBoxLayout, QSlider, QLabel, QFormLayout, QFrame, QPushButton)
from PyQt6.QtCore import Qt, QTimer
from matplotlib.backends.backend_qtagg import FigureCanvasQTAgg as FigureCanvas
from matplotlib.figure import Figure

class StewartPlatformSim(QMainWindow):
    def __init__(self):
        super().__init__()
        self.setWindowTitle("3-RRS Ball Balancer - Tối ưu hóa Vật lý & Hiệu năng")
        self.setGeometry(100, 100, 1200, 700)

        # --- THÔNG SỐ CƠ KHÍ ---
        self.l1 = 30.0   # Tay đòn servo (mm)
        self.phi = np.array([0, 120, 240]) * np.pi / 180.0 

        # --- THÔNG SỐ VẬT LÝ QUẢ BÓNG ---
        self.ball_r = 20.0  # Bán kính bóng 20mm (Đường kính 4cm)
        self.reset_ball()

        # Cờ đánh dấu khung vẽ 3D đã khởi tạo
        self.plot_initialized = False

        self.init_ui()

        # --- BỘ TIMER CHẠY MÔ PHỎNG VẬT LÝ (30 FPS) ---
        self.timer = QTimer(self)
        self.timer.timeout.connect(self.update_physics_and_render)
        self.timer.start(30) # Cập nhật mỗi 30ms

    def reset_ball(self):
        self.ball_pos_local = np.array([0.0, 0.0]) # [x, y] trên mặt bàn
        self.ball_vel = np.array([0.0, 0.0])       # Vận tốc [vx, vy]

    def init_ui(self):
        main_widget = QWidget()
        self.setCentralWidget(main_widget)
        layout = QHBoxLayout(main_widget)

        # --- BẢNG ĐIỀU KHIỂN ---
        control_panel = QFrame()
        control_panel.setFixedWidth(340)
        control_layout = QFormLayout(control_panel)

        self.slider_roll = self.create_slider(-20, 20, 0)
        self.slider_pitch = self.create_slider(-20, 20, 0)
        self.slider_z = self.create_slider(50, 120, 70)     
        self.slider_a = self.create_slider(60, 150, 105)    # a = 10.5 cm
        self.slider_l2 = self.create_slider(50, 100, 70)    # l2 = 7 cm

        self.lbl_roll = QLabel("0°")
        self.lbl_pitch = QLabel("0°")
        self.lbl_z = QLabel("70 mm")
        self.lbl_a = QLabel("105 mm (10.5 cm)")
        self.lbl_l2 = QLabel("70 mm (7 cm)")

        control_layout.addRow(QLabel("**ĐIỀU KHIỂN GÓC NGHIÊNG**"))
        control_layout.addRow("Góc Roll (α):", self.slider_roll)
        control_layout.addRow("", self.lbl_roll)
        control_layout.addRow("Góc Pitch (β):", self.slider_pitch)
        control_layout.addRow("", self.lbl_pitch)
        control_layout.addRow("Chiều cao tâm (Z):", self.slider_z)
        control_layout.addRow("", self.lbl_z)

        control_layout.addRow(QLabel("**THÔNG SỐ CƠ KHÍ**"))
        control_layout.addRow("Bán kính bàn (a):", self.slider_a)
        control_layout.addRow("", self.lbl_a)
        control_layout.addRow("Chiều dài Link 2 (l2):", self.slider_l2)
        control_layout.addRow("", self.lbl_l2)

        self.btn_reset = QPushButton("Thả lại bóng từ tâm")
        self.btn_reset.clicked.connect(self.reset_ball)
        control_layout.addRow(self.btn_reset)

        control_layout.addRow(QLabel("**KẾT QUẢ GÓC SERVO & PHÁP TUYẾN**"))
        self.lbl_theta = [QLabel("0.0°"), QLabel("0.0°"), QLabel("0.0°")]
        for i in range(3):
            control_layout.addRow(f"Theta {i+1}:", self.lbl_theta[i])
        
        # Thêm QLabel hiển thị Vecto n lên giao diện
        self.lbl_n = QLabel("[0.000, 0.000, 1.000]")
        control_layout.addRow("Vecto n [x, y, z]:", self.lbl_n)

        self.lbl_status = QLabel("Trạng thái: Hợp lệ")
        self.lbl_status.setStyleSheet("color: green; font-weight: bold;")
        control_layout.addRow(self.lbl_status)

        # --- KHUNG VẼ 3D ---
        self.fig = Figure()
        self.canvas = FigureCanvas(self.fig)
        self.ax = self.fig.add_subplot(111, projection='3d')
        
        # Tắt viền và tối ưu lưới trục 3D
        self.ax.set_xlim([-160, 160])
        self.ax.set_ylim([-160, 160])
        self.ax.set_zlim([0, 180])
        self.ax.set_xlabel('Trục X')
        self.ax.set_ylabel('Trục Y')
        self.ax.set_zlabel('Trục Z')

        layout.addWidget(control_panel)
        layout.addWidget(self.canvas)

    def create_slider(self, min_val, max_val, default_val):
        slider = QSlider(Qt.Orientation.Horizontal)
        slider.setMinimum(min_val)
        slider.setMaximum(max_val)
        slider.setValue(default_val)
        return slider

    def calculate_ik(self, roll_deg, pitch_deg, h, a, l2):
        R = a - self.l1
        if R <= 0:
            return False, None, None, None, None, None

        roll = np.radians(roll_deg)
        pitch = np.radians(pitch_deg)
        
        Rx = np.array([[1, 0, 0], [0, np.cos(roll), -np.sin(roll)], [0, np.sin(roll), np.cos(roll)]])
        Ry = np.array([[np.cos(pitch), 0, np.sin(pitch)], [0, 1, 0], [-np.sin(pitch), 0, np.cos(pitch)]])
        R_mat = Ry @ Rx 

        J1 = np.zeros((3, 3))
        for i in range(3):
            J1[i] = [R * np.cos(self.phi[i]), R * np.sin(self.phi[i]), 0]

        J3 = np.zeros((3, 3))
        for i in range(3):
            P_base = np.array([a * np.cos(self.phi[i]), a * np.sin(self.phi[i]), 0])
            J3[i] = np.array([0, 0, h]) + R_mat @ P_base

        J2 = np.zeros((3, 3))
        thetas = np.zeros(3)
        valid = True

        for i in range(3):
            X, Y, Z = J3[i]
            x3 = X * np.cos(self.phi[i]) + Y * np.sin(self.phi[i])
            y3 = -X * np.sin(self.phi[i]) + Y * np.cos(self.phi[i])
            z3 = Z
            x1 = R  

            denom = 2 * (x3 - x1)
            if abs(denom) < 1e-6:
                valid = False; break
            
            M = z3 / (x1 - x3)
            N = (self.l1**2 - l2**2 - x1**2 + x3**2 + y3**2 + z3**2) / denom
            K = N - x1
            A = M**2 + 1
            B = 2 * M * K
            C = K**2 - self.l1**2
            delta = B**2 - 4 * A * C

            if delta < 0:
                valid = False; break

            z2_1 = (-B + np.sqrt(delta)) / (2 * A)
            z2_2 = (-B - np.sqrt(delta)) / (2 * A)
            x2_1 = M * z2_1 + N
            x2_2 = M * z2_2 + N

            valid_cands = [(z, x) for z, x in [(z2_1, x2_1), (z2_2, x2_2)] if x > x1]
            if not valid_cands:
                valid = False; break
            
            z2, x2 = valid_cands[0]
            thetas[i] = np.degrees(np.arctan2(z2, x2 - x1))
            J2[i] = [x2 * np.cos(self.phi[i]), x2 * np.sin(self.phi[i]), z2]

        return valid, J1, J2, J3, thetas, R_mat

    def update_physics_and_render(self):
        roll = self.slider_roll.value()
        pitch = self.slider_pitch.value()
        h = self.slider_z.value()
        a = self.slider_a.value()
        l2 = self.slider_l2.value()

        # Update text labels
        self.lbl_roll.setText(f"{roll}°")
        self.lbl_pitch.setText(f"{pitch}°")
        self.lbl_z.setText(f"{h} mm")
        self.lbl_a.setText(f"{a} mm ({a/10:.1f} cm)")
        self.lbl_l2.setText(f"{l2} mm ({l2/10:.1f} cm)")

        valid, J1, J2, J3, thetas, R_mat = self.calculate_ik(roll, pitch, h, a, l2)

        if not valid:
            self.lbl_status.setText("CẢNH BÁO: Lỗi động học!")
            self.lbl_status.setStyleSheet("color: red;")
            return

        # Tính và hiển thị trực tiếp vecto n lên giao diện app
        n = R_mat @ np.array([0.0, 0.0, 1.0])
        self.lbl_n.setText(f"[{n[0]:.3f}, {n[1]:.3f}, {n[2]:.3f}]")

        self.lbl_status.setText("Trạng thái: OK")
        self.lbl_status.setStyleSheet("color: green;")
        for i in range(3):
            self.lbl_theta[i].setText(f"{thetas[i]:.2f}°")

        # --- MÔ PHỎNG VẬT LÝ ---
        g = 981.0  # mm/s^2
        ax_grav = g * np.sin(np.radians(pitch)) * (5.0/7.0)
        ay_grav = -g * np.sin(np.radians(roll)) * (5.0/7.0)

        dt = 0.03 # 30ms
        self.ball_vel[0] += ax_grav * dt
        self.ball_vel[1] += ay_grav * dt
        self.ball_vel *= 0.98 # Ma sát

        self.ball_pos_local += self.ball_vel * dt

        # Va chạm với viền (Bán kính bàn trừ đi bán kính bóng)
        r_limit = a - self.ball_r
        dist = np.linalg.norm(self.ball_pos_local)
        if dist > r_limit:
            self.ball_pos_local = self.ball_pos_local / dist * r_limit
            self.ball_vel = -self.ball_vel * 0.4 # Nảy lại

        # --- TÍNH TỌA ĐỘ BÓNG TRONG 3D ---
        p_local = np.array([self.ball_pos_local[0], self.ball_pos_local[1], self.ball_r])
        ball_center_3d = np.array([0, 0, h]) + R_mat @ p_local

        # --- VẼ ĐỒ HỌA 3D ---
        self.draw_3d(J1, J2, J3, ball_center_3d)

    def draw_3d(self, J1, J2, J3, ball_pos):
        if not self.plot_initialized:
            base = np.vstack((J1, J1[0]))
            plat = np.vstack((J3, J3[0]))
            self.line_base, = self.ax.plot(base[:,0], base[:,1], base[:,2], 'k-', linewidth=2)
            self.line_plat, = self.ax.plot(plat[:,0], plat[:,1], plat[:,2], 'b-', linewidth=2)
            
            self.lines_leg = []
            self.lines_link = []
            self.scatters_j = []
            colors = ['r', 'g', 'm']
            
            for i in range(3):
                l1, = self.ax.plot([J1[i,0], J2[i,0]], [J1[i,1], J2[i,1]], [J1[i,2], J2[i,2]], color=colors[i], linewidth=3)
                l2, = self.ax.plot([J2[i,0], J3[i,0]], [J2[i,1], J3[i,1]], [J2[i,2], J3[i,2]], color=colors[i], linewidth=2, linestyle='--')
                scat, = self.ax.plot([J2[i,0], J3[i,0]], [J2[i,1], J3[i,1]], [J2[i,2], J3[i,2]], marker='o', color='k', linestyle='')
                
                self.lines_leg.append(l1)
                self.lines_link.append(l2)
                self.scatters_j.append(scat)

            self.ball_plot, = self.ax.plot([ball_pos[0]], [ball_pos[1]], [ball_pos[2]], 
                                           marker='o', color='darkorange', markersize=20, linestyle='')
            self.plot_initialized = True

        else:
            base = np.vstack((J1, J1[0]))
            plat = np.vstack((J3, J3[0]))
            self.line_base.set_data_3d(base[:,0], base[:,1], base[:,2])
            self.line_plat.set_data_3d(plat[:,0], plat[:,1], plat[:,2])
            
            for i in range(3):
                self.lines_leg[i].set_data_3d([J1[i,0], J2[i,0]], [J1[i,1], J2[i,1]], [J1[i,2], J2[i,2]])
                self.lines_link[i].set_data_3d([J2[i,0], J3[i,0]], [J2[i,1], J3[i,1]], [J2[i,2], J3[i,2]])
                self.scatters_j[i].set_data_3d([J2[i,0], J3[i,0]], [J2[i,1], J3[i,1]], [J2[i,2], J3[i,2]])
            
            self.ball_plot.set_data_3d([ball_pos[0]], [ball_pos[1]], [ball_pos[2]])

        self.canvas.draw_idle()

if __name__ == '__main__':
    app = QApplication(sys.argv)
    window = StewartPlatformSim()
    window.show()
    sys.exit(app.exec())