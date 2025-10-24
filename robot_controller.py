import sys
import serial
import serial.tools.list_ports
from PyQt6.QtWidgets import (QApplication, QMainWindow, QWidget, QVBoxLayout, 
                             QHBoxLayout, QGridLayout, QLabel, QPushButton, 
                             QComboBox, QSlider, QSpinBox, QGroupBox, QTabWidget,
                             QTextEdit, QCheckBox, QMessageBox, QFrame)
from PyQt6.QtCore import Qt, QTimer, pyqtSignal, QThread
from PyQt6.QtGui import QFont, QPalette, QColor
import time

class SerialWorker(QThread):
    """Seri port iletişimi için worker thread"""
    data_received = pyqtSignal(str)
    connection_status = pyqtSignal(bool, str)
    
    def __init__(self, port, baudrate=115200):
        super().__init__()
        self.port = port
        self.baudrate = baudrate
        self.serial_conn = None
        self.running = False
        
    def run(self):
        try:
            self.serial_conn = serial.Serial(self.port, self.baudrate, timeout=1)
            self.running = True
            self.connection_status.emit(True, f"Bağlandı: {self.port}")
            
            while self.running:
                if self.serial_conn and self.serial_conn.in_waiting:
                    data = self.serial_conn.readline().decode('utf-8').strip()
                    if data:
                        self.data_received.emit(data)
                self.msleep(10)
                
        except Exception as e:
            self.connection_status.emit(False, f"Hata: {str(e)}")
            
    def send_command(self, command):
        if self.serial_conn and self.serial_conn.is_open:
            try:
                self.serial_conn.write(f"{command}\n".encode('utf-8'))
                return True
            except:
                return False
        return False
        
    def stop(self):
        self.running = False
        if self.serial_conn:
            self.serial_conn.close()
        self.wait()

class RobotController(QMainWindow):
    def __init__(self):
        super().__init__()
        self.robot1_worker = None
        self.robot2_worker = None
        self.init_ui()
        
    def init_ui(self):
        self.setWindowTitle("Robot Kontrol Arayüzü - Çift Arduino")
        self.setGeometry(100, 100, 1200, 800)
        
        # Ana widget
        central_widget = QWidget()
        self.setCentralWidget(central_widget)
        
        # Ana layout
        main_layout = QHBoxLayout(central_widget)
        
        # Sol panel - Bağlantı ve genel kontroller
        left_panel = self.create_connection_panel()
        main_layout.addWidget(left_panel, 1)
        
        # Sağ panel - Robot kontrolleri
        right_panel = self.create_robot_control_panel()
        main_layout.addWidget(right_panel, 2)
        
        # Status bar
        self.statusBar().showMessage("Hazır")
        
        # Portları yenile
        self.refresh_ports()
        
    def create_connection_panel(self):
        """Bağlantı paneli oluştur"""
        panel = QGroupBox("Bağlantı Ayarları")
        layout = QVBoxLayout(panel)
        
        # Robot 1 bağlantısı
        robot1_group = QGroupBox("Robot 1")
        robot1_layout = QVBoxLayout(robot1_group)
        
        # Port seçimi
        robot1_layout.addWidget(QLabel("Port:"))
        self.robot1_port_combo = QComboBox()
        robot1_layout.addWidget(self.robot1_port_combo)
        
        # Bağlantı butonu
        self.robot1_connect_btn = QPushButton("Bağlan")
        self.robot1_connect_btn.clicked.connect(lambda: self.toggle_connection(1))
        robot1_layout.addWidget(self.robot1_connect_btn)
        
        # Durum göstergesi
        self.robot1_status = QLabel("Bağlantı yok")
        self.robot1_status.setStyleSheet("color: red; font-weight: bold;")
        robot1_layout.addWidget(self.robot1_status)
        
        layout.addWidget(robot1_group)
        
        # Robot 2 bağlantısı
        robot2_group = QGroupBox("Robot 2")
        robot2_layout = QVBoxLayout(robot2_group)
        
        robot2_layout.addWidget(QLabel("Port:"))
        self.robot2_port_combo = QComboBox()
        robot2_layout.addWidget(self.robot2_port_combo)
        
        self.robot2_connect_btn = QPushButton("Bağlan")
        self.robot2_connect_btn.clicked.connect(lambda: self.toggle_connection(2))
        robot2_layout.addWidget(self.robot2_connect_btn)
        
        self.robot2_status = QLabel("Bağlantı yok")
        self.robot2_status.setStyleSheet("color: red; font-weight: bold;")
        robot2_layout.addWidget(self.robot2_status)
        
        layout.addWidget(robot2_group)
        
        # Yenile butonu
        refresh_btn = QPushButton("Portları Yenile")
        refresh_btn.clicked.connect(self.refresh_ports)
        layout.addWidget(refresh_btn)
        
        # Genel kontroller
        general_group = QGroupBox("Genel Kontroller")
        general_layout = QVBoxLayout(general_group)
        
        # Tüm robotları durdur
        stop_all_btn = QPushButton("Tüm Robotları Durdur")
        stop_all_btn.setStyleSheet("background-color: #ff4444; color: white; font-weight: bold;")
        stop_all_btn.clicked.connect(self.stop_all_robots)
        general_layout.addWidget(stop_all_btn)
        
        # Acil durdurma
        emergency_btn = QPushButton("ACİL DURDUR")
        emergency_btn.setStyleSheet("background-color: #ff0000; color: white; font-weight: bold; font-size: 14px;")
        emergency_btn.clicked.connect(self.emergency_stop)
        general_layout.addWidget(emergency_btn)
        
        layout.addWidget(general_group)
        
        layout.addStretch()
        return panel
        
    def create_robot_control_panel(self):
        """Robot kontrol paneli oluştur"""
        panel = QWidget()
        layout = QVBoxLayout(panel)
        
        # Tab widget
        tab_widget = QTabWidget()
        
        # Bireysel kontrol sekmesi
        individual_tab = self.create_individual_control_tab()
        tab_widget.addTab(individual_tab, "Bireysel Kontrol")
        
        # Senkron kontrol sekmesi
        sync_tab = self.create_sync_control_tab()
        tab_widget.addTab(sync_tab, "Senkron Kontrol")
        
        # Manuel komut sekmesi
        manual_tab = self.create_manual_command_tab()
        tab_widget.addTab(manual_tab, "Manuel Komut")
        
        # Açı kontrol sekmesi
        angle_tab = self.create_angle_control_tab()
        tab_widget.addTab(angle_tab, "Açı Kontrolü")
        
        # MKS Servo kontrol sekmesi
        servo_tab = self.create_servo_control_tab()
        tab_widget.addTab(servo_tab, "MKS Servo")
        
        layout.addWidget(tab_widget)
        
        # Log alanı
        log_group = QGroupBox("Sistem Logları")
        log_layout = QVBoxLayout(log_group)
        
        self.log_text = QTextEdit()
        self.log_text.setMaximumHeight(150)
        self.log_text.setReadOnly(True)
        log_layout.addWidget(self.log_text)
        
        layout.addWidget(log_group)
        
        return panel
        
    def create_individual_control_tab(self):
        """Bireysel kontrol sekmesi"""
        widget = QWidget()
        layout = QGridLayout(widget)
        
        # Robot 1 kontrolleri
        robot1_group = QGroupBox("Robot 1 Kontrolleri")
        robot1_layout = QGridLayout(robot1_group)
        
        # X ekseni
        robot1_layout.addWidget(QLabel("X Ekseni:"), 0, 0)
        self.robot1_x_slider = QSlider(Qt.Orientation.Horizontal)
        self.robot1_x_slider.setRange(-100, 100)
        self.robot1_x_slider.setValue(0)
        self.robot1_x_slider.valueChanged.connect(lambda v: self.send_axis_command(1, 'x', v))
        robot1_layout.addWidget(self.robot1_x_slider, 0, 1)
        
        self.robot1_x_value = QLabel("0")
        robot1_layout.addWidget(self.robot1_x_value, 0, 2)
        
        # Y ekseni
        robot1_layout.addWidget(QLabel("Y Ekseni:"), 1, 0)
        self.robot1_y_slider = QSlider(Qt.Orientation.Horizontal)
        self.robot1_y_slider.setRange(-100, 100)
        self.robot1_y_slider.setValue(0)
        self.robot1_y_slider.valueChanged.connect(lambda v: self.send_axis_command(1, 'y', v))
        robot1_layout.addWidget(self.robot1_y_slider, 1, 1)
        
        self.robot1_y_value = QLabel("0")
        robot1_layout.addWidget(self.robot1_y_value, 1, 2)
        
        # Z ekseni
        robot1_layout.addWidget(QLabel("Z Ekseni:"), 2, 0)
        self.robot1_z_slider = QSlider(Qt.Orientation.Horizontal)
        self.robot1_z_slider.setRange(-100, 100)
        self.robot1_z_slider.setValue(0)
        self.robot1_z_slider.valueChanged.connect(lambda v: self.send_axis_command(1, 'z', v))
        robot1_layout.addWidget(self.robot1_z_slider, 2, 1)
        
        self.robot1_z_value = QLabel("0")
        robot1_layout.addWidget(self.robot1_z_value, 2, 2)
        
        layout.addWidget(robot1_group, 0, 0)
        
        # Robot 2 kontrolleri
        robot2_group = QGroupBox("Robot 2 Kontrolleri")
        robot2_layout = QGridLayout(robot2_group)
        
        # X ekseni
        robot2_layout.addWidget(QLabel("X Ekseni:"), 0, 0)
        self.robot2_x_slider = QSlider(Qt.Orientation.Horizontal)
        self.robot2_x_slider.setRange(-100, 100)
        self.robot2_x_slider.setValue(0)
        self.robot2_x_slider.valueChanged.connect(lambda v: self.send_axis_command(2, 'x', v))
        robot2_layout.addWidget(self.robot2_x_slider, 0, 1)
        
        self.robot2_x_value = QLabel("0")
        robot2_layout.addWidget(self.robot2_x_value, 0, 2)
        
        # Y ekseni
        robot2_layout.addWidget(QLabel("Y Ekseni:"), 1, 0)
        self.robot2_y_slider = QSlider(Qt.Orientation.Horizontal)
        self.robot2_y_slider.setRange(-100, 100)
        self.robot2_y_slider.setValue(0)
        self.robot2_y_slider.valueChanged.connect(lambda v: self.send_axis_command(2, 'y', v))
        robot2_layout.addWidget(self.robot2_y_slider, 1, 1)
        
        self.robot2_y_value = QLabel("0")
        robot2_layout.addWidget(self.robot2_y_value, 1, 2)
        
        # Z ekseni
        robot2_layout.addWidget(QLabel("Z Ekseni:"), 2, 0)
        self.robot2_z_slider = QSlider(Qt.Orientation.Horizontal)
        self.robot2_z_slider.setRange(-100, 100)
        self.robot2_z_slider.setValue(0)
        self.robot2_z_slider.valueChanged.connect(lambda v: self.send_axis_command(2, 'z', v))
        robot2_layout.addWidget(self.robot2_z_slider, 2, 1)
        
        self.robot2_z_value = QLabel("0")
        robot2_layout.addWidget(self.robot2_z_value, 2, 2)
        
        layout.addWidget(robot2_group, 0, 1)
        
        return widget
        
    def create_sync_control_tab(self):
        """Senkron kontrol sekmesi"""
        widget = QWidget()
        layout = QVBoxLayout(widget)
        
        # Senkron kontrol grubu
        sync_group = QGroupBox("Senkron Kontrol")
        sync_layout = QGridLayout(sync_group)
        
        # X ekseni senkron
        sync_layout.addWidget(QLabel("X Ekseni (Her iki robot):"), 0, 0)
        self.sync_x_slider = QSlider(Qt.Orientation.Horizontal)
        self.sync_x_slider.setRange(-100, 100)
        self.sync_x_slider.setValue(0)
        self.sync_x_slider.valueChanged.connect(lambda v: self.send_sync_command('x', v))
        sync_layout.addWidget(self.sync_x_slider, 0, 1)
        
        self.sync_x_value = QLabel("0")
        sync_layout.addWidget(self.sync_x_value, 0, 2)
        
        # Y ekseni senkron
        sync_layout.addWidget(QLabel("Y Ekseni (Her iki robot):"), 1, 0)
        self.sync_y_slider = QSlider(Qt.Orientation.Horizontal)
        self.sync_y_slider.setRange(-100, 100)
        self.sync_y_slider.setValue(0)
        self.sync_y_slider.valueChanged.connect(lambda v: self.send_sync_command('y', v))
        sync_layout.addWidget(self.sync_y_slider, 1, 1)
        
        self.sync_y_value = QLabel("0")
        sync_layout.addWidget(self.sync_y_value, 1, 2)
        
        # Z ekseni senkron
        sync_layout.addWidget(QLabel("Z Ekseni (Her iki robot):"), 2, 0)
        self.sync_z_slider = QSlider(Qt.Orientation.Horizontal)
        self.sync_z_slider.setRange(-100, 100)
        self.sync_z_slider.setValue(0)
        self.sync_z_slider.valueChanged.connect(lambda v: self.send_sync_command('z', v))
        sync_layout.addWidget(self.sync_z_slider, 2, 1)
        
        self.sync_z_value = QLabel("0")
        sync_layout.addWidget(self.sync_z_value, 2, 2)
        
        layout.addWidget(sync_group)
        
        # Hız ayarları
        speed_group = QGroupBox("Hız Ayarları")
        speed_layout = QGridLayout(speed_group)
        
        speed_layout.addWidget(QLabel("Hız Seviyesi:"), 0, 0)
        self.speed_spinbox = QSpinBox()
        self.speed_spinbox.setRange(1, 9)
        self.speed_spinbox.setValue(5)
        speed_layout.addWidget(self.speed_spinbox, 0, 1)
        
        layout.addWidget(speed_group)
        
        layout.addStretch()
        return widget
        
    def create_manual_command_tab(self):
        """Manuel komut sekmesi"""
        widget = QWidget()
        layout = QVBoxLayout(widget)
        
        # Komut girişi
        command_group = QGroupBox("Manuel Komut Gönder")
        command_layout = QVBoxLayout(command_group)
        
        # Robot seçimi
        robot_select_layout = QHBoxLayout()
        robot_select_layout.addWidget(QLabel("Robot:"))
        self.command_robot_combo = QComboBox()
        self.command_robot_combo.addItems(["Robot 1", "Robot 2", "Her İkisi"])
        robot_select_layout.addWidget(self.command_robot_combo)
        command_layout.addLayout(robot_select_layout)
        
        # Komut girişi
        command_layout.addWidget(QLabel("Komut:"))
        self.command_input = QTextEdit()
        self.command_input.setMaximumHeight(100)
        self.command_input.setPlaceholderText("Örnekler:\nvx=5000\nvy=-3000\nS=8000\nMX\nA\nD\nW\nax=90\nay=180\naz=270\nrx=45\nry=-90\np (açı durumu)\nsx (X servo senkronize)\nsy (Y servo senkronize)\nsz (Z servo senkronize)\nsa (tümü senkronize)\nq (servo durumu)")
        command_layout.addWidget(self.command_input)
        
        # Gönder butonu
        send_btn = QPushButton("Komut Gönder")
        send_btn.clicked.connect(self.send_manual_command)
        command_layout.addWidget(send_btn)
        
        layout.addWidget(command_group)
        
        # Hızlı komutlar
        quick_group = QGroupBox("Hızlı Komutlar")
        quick_layout = QGridLayout(quick_group)
        
        # Robot 1 hızlı komutları
        quick_layout.addWidget(QLabel("Robot 1:"), 0, 0)
        quick_layout.addWidget(QPushButton("MX"), 0, 1)
        quick_layout.addWidget(QPushButton("MY"), 0, 2)
        quick_layout.addWidget(QPushButton("MZ"), 0, 3)
        quick_layout.addWidget(QPushButton("MA"), 0, 4)
        
        # Robot 2 hızlı komutları
        quick_layout.addWidget(QLabel("Robot 2:"), 1, 0)
        quick_layout.addWidget(QPushButton("MX"), 1, 1)
        quick_layout.addWidget(QPushButton("MY"), 1, 2)
        quick_layout.addWidget(QPushButton("MZ"), 1, 3)
        quick_layout.addWidget(QPushButton("MA"), 1, 4)
        
        layout.addWidget(quick_group)
        
        layout.addStretch()
        return widget
        
    def refresh_ports(self):
        """Mevcut portları yenile"""
        ports = serial.tools.list_ports.comports()
        port_names = [port.device for port in ports]
        
        self.robot1_port_combo.clear()
        self.robot2_port_combo.clear()
        
        self.robot1_port_combo.addItems(port_names)
        self.robot2_port_combo.addItems(port_names)
        
    def toggle_connection(self, robot_num):
        """Robot bağlantısını aç/kapat"""
        if robot_num == 1:
            worker = self.robot1_worker
            btn = self.robot1_connect_btn
            status = self.robot1_status
            port = self.robot1_port_combo.currentText()
        else:
            worker = self.robot2_worker
            btn = self.robot2_connect_btn
            status = self.robot2_status
            port = self.robot2_port_combo.currentText()
            
        if worker is None:
            # Bağlan
            if not port:
                QMessageBox.warning(self, "Uyarı", "Lütfen bir port seçin!")
                return
                
            worker = SerialWorker(port)
            worker.data_received.connect(lambda data: self.log_message(f"Robot {robot_num}: {data}"))
            worker.connection_status.connect(lambda connected, msg: self.update_connection_status(robot_num, connected, msg))
            worker.start()
            
            if robot_num == 1:
                self.robot1_worker = worker
            else:
                self.robot2_worker = worker
                
            btn.setText("Bağlantıyı Kes")
            self.log_message(f"Robot {robot_num} bağlantısı başlatılıyor...")
        else:
            # Bağlantıyı kes
            worker.stop()
            if robot_num == 1:
                self.robot1_worker = None
            else:
                self.robot2_worker = None
                
            btn.setText("Bağlan")
            status.setText("Bağlantı yok")
            status.setStyleSheet("color: red; font-weight: bold;")
            self.log_message(f"Robot {robot_num} bağlantısı kesildi.")
            
    def update_connection_status(self, robot_num, connected, message):
        """Bağlantı durumunu güncelle"""
        if robot_num == 1:
            status = self.robot1_status
            btn = self.robot1_connect_btn
        else:
            status = self.robot2_status
            btn = self.robot2_connect_btn
            
        if connected:
            status.setText(message)
            status.setStyleSheet("color: green; font-weight: bold;")
            btn.setText("Bağlantıyı Kes")
        else:
            status.setText(message)
            status.setStyleSheet("color: red; font-weight: bold;")
            btn.setText("Bağlan")
            
    def send_axis_command(self, robot_num, axis, value):
        """Eksen komutu gönder"""
        # Değeri -100 ile +100 arasından Arduino hızına çevir
        speed = int((value / 100.0) * 50000)  # Max 50000 steps/s
        
        command = f"v{axis}={speed}"
        
        if robot_num == 1 and self.robot1_worker:
            self.robot1_worker.send_command(command)
        elif robot_num == 2 and self.robot2_worker:
            self.robot2_worker.send_command(command)
            
        # Değer etiketini güncelle
        if robot_num == 1:
            if axis == 'x':
                self.robot1_x_value.setText(str(value))
            elif axis == 'y':
                self.robot1_y_value.setText(str(value))
            elif axis == 'z':
                self.robot1_z_value.setText(str(value))
        else:
            if axis == 'x':
                self.robot2_x_value.setText(str(value))
            elif axis == 'y':
                self.robot2_y_value.setText(str(value))
            elif axis == 'z':
                self.robot2_z_value.setText(str(value))
                
    def send_sync_command(self, axis, value):
        """Senkron komut gönder"""
        speed = int((value / 100.0) * 50000)
        command = f"v{axis}={speed}"
        
        if self.robot1_worker:
            self.robot1_worker.send_command(command)
        if self.robot2_worker:
            self.robot2_worker.send_command(command)
            
        # Değer etiketini güncelle
        if axis == 'x':
            self.sync_x_value.setText(str(value))
        elif axis == 'y':
            self.sync_y_value.setText(str(value))
        elif axis == 'z':
            self.sync_z_value.setText(str(value))
            
    def send_manual_command(self):
        """Manuel komut gönder"""
        command = self.command_input.toPlainText().strip()
        robot_choice = self.command_robot_combo.currentText()
        
        if not command:
            QMessageBox.warning(self, "Uyarı", "Lütfen bir komut girin!")
            return
            
        if robot_choice == "Robot 1" and self.robot1_worker:
            self.robot1_worker.send_command(command)
        elif robot_choice == "Robot 2" and self.robot2_worker:
            self.robot2_worker.send_command(command)
        elif robot_choice == "Her İkisi":
            if self.robot1_worker:
                self.robot1_worker.send_command(command)
            if self.robot2_worker:
                self.robot2_worker.send_command(command)
        else:
            QMessageBox.warning(self, "Uyarı", "Seçilen robot bağlı değil!")
            
    def stop_all_robots(self):
        """Tüm robotları durdur"""
        stop_command = "W"
        if self.robot1_worker:
            self.robot1_worker.send_command(stop_command)
        if self.robot2_worker:
            self.robot2_worker.send_command(stop_command)
            
        # Slider'ları sıfırla
        self.robot1_x_slider.setValue(0)
        self.robot1_y_slider.setValue(0)
        self.robot1_z_slider.setValue(0)
        self.robot2_x_slider.setValue(0)
        self.robot2_y_slider.setValue(0)
        self.robot2_z_slider.setValue(0)
        self.sync_x_slider.setValue(0)
        self.sync_y_slider.setValue(0)
        self.sync_z_slider.setValue(0)
        
    def emergency_stop(self):
        """Acil durdurma"""
        self.stop_all_robots()
        QMessageBox.information(self, "Acil Durdurma", "Tüm robotlar durduruldu!")
        
    def create_angle_control_tab(self):
        """Açı kontrol sekmesi"""
        widget = QWidget()
        layout = QVBoxLayout(widget)
        
        # Robot 1 açı kontrolleri
        robot1_angle_group = QGroupBox("Robot 1 - Açı Kontrolü")
        robot1_angle_layout = QGridLayout(robot1_angle_group)
        
        # X ekseni açı kontrolü
        robot1_angle_layout.addWidget(QLabel("X Ekseni (derece):"), 0, 0)
        self.robot1_x_angle_spinbox = QSpinBox()
        self.robot1_x_angle_spinbox.setRange(-360, 360)
        self.robot1_x_angle_spinbox.setValue(0)
        self.robot1_x_angle_spinbox.setSuffix("°")
        robot1_angle_layout.addWidget(self.robot1_x_angle_spinbox, 0, 1)
        
        robot1_x_angle_btn = QPushButton("X'e Git")
        robot1_x_angle_btn.clicked.connect(lambda: self.send_angle_command(1, 'x', self.robot1_x_angle_spinbox.value()))
        robot1_angle_layout.addWidget(robot1_x_angle_btn, 0, 2)
        
        # Y ekseni açı kontrolü
        robot1_angle_layout.addWidget(QLabel("Y Ekseni (derece):"), 1, 0)
        self.robot1_y_angle_spinbox = QSpinBox()
        self.robot1_y_angle_spinbox.setRange(-360, 360)
        self.robot1_y_angle_spinbox.setValue(0)
        self.robot1_y_angle_spinbox.setSuffix("°")
        robot1_angle_layout.addWidget(self.robot1_y_angle_spinbox, 1, 1)
        
        robot1_y_angle_btn = QPushButton("Y'e Git")
        robot1_y_angle_btn.clicked.connect(lambda: self.send_angle_command(1, 'y', self.robot1_y_angle_spinbox.value()))
        robot1_angle_layout.addWidget(robot1_y_angle_btn, 1, 2)
        
        # Z ekseni açı kontrolü
        robot1_angle_layout.addWidget(QLabel("Z Ekseni (derece):"), 2, 0)
        self.robot1_z_angle_spinbox = QSpinBox()
        self.robot1_z_angle_spinbox.setRange(-360, 360)
        self.robot1_z_angle_spinbox.setValue(0)
        self.robot1_z_angle_spinbox.setSuffix("°")
        robot1_angle_layout.addWidget(self.robot1_z_angle_spinbox, 2, 1)
        
        robot1_z_angle_btn = QPushButton("Z'e Git")
        robot1_z_angle_btn.clicked.connect(lambda: self.send_angle_command(1, 'z', self.robot1_z_angle_spinbox.value()))
        robot1_angle_layout.addWidget(robot1_z_angle_btn, 2, 2)
        
        layout.addWidget(robot1_angle_group)
        
        # Robot 2 açı kontrolleri
        robot2_angle_group = QGroupBox("Robot 2 - Açı Kontrolü")
        robot2_angle_layout = QGridLayout(robot2_angle_group)
        
        # X ekseni açı kontrolü
        robot2_angle_layout.addWidget(QLabel("X Ekseni (derece):"), 0, 0)
        self.robot2_x_angle_spinbox = QSpinBox()
        self.robot2_x_angle_spinbox.setRange(-360, 360)
        self.robot2_x_angle_spinbox.setValue(0)
        self.robot2_x_angle_spinbox.setSuffix("°")
        robot2_angle_layout.addWidget(self.robot2_x_angle_spinbox, 0, 1)
        
        robot2_x_angle_btn = QPushButton("X'e Git")
        robot2_x_angle_btn.clicked.connect(lambda: self.send_angle_command(2, 'x', self.robot2_x_angle_spinbox.value()))
        robot2_angle_layout.addWidget(robot2_x_angle_btn, 0, 2)
        
        # Y ekseni açı kontrolü
        robot2_angle_layout.addWidget(QLabel("Y Ekseni (derece):"), 1, 0)
        self.robot2_y_angle_spinbox = QSpinBox()
        self.robot2_y_angle_spinbox.setRange(-360, 360)
        self.robot2_y_angle_spinbox.setValue(0)
        self.robot2_y_angle_spinbox.setSuffix("°")
        robot2_angle_layout.addWidget(self.robot2_y_angle_spinbox, 1, 1)
        
        robot2_y_angle_btn = QPushButton("Y'e Git")
        robot2_y_angle_btn.clicked.connect(lambda: self.send_angle_command(2, 'y', self.robot2_y_angle_spinbox.value()))
        robot2_angle_layout.addWidget(robot2_y_angle_btn, 1, 2)
        
        # Z ekseni açı kontrolü
        robot2_angle_layout.addWidget(QLabel("Z Ekseni (derece):"), 2, 0)
        self.robot2_z_angle_spinbox = QSpinBox()
        self.robot2_z_angle_spinbox.setRange(-360, 360)
        self.robot2_z_angle_spinbox.setValue(0)
        self.robot2_z_angle_spinbox.setSuffix("°")
        robot2_angle_layout.addWidget(self.robot2_z_angle_spinbox, 2, 1)
        
        robot2_z_angle_btn = QPushButton("Z'e Git")
        robot2_z_angle_btn.clicked.connect(lambda: self.send_angle_command(2, 'z', self.robot2_z_angle_spinbox.value()))
        robot2_angle_layout.addWidget(robot2_z_angle_btn, 2, 2)
        
        layout.addWidget(robot2_angle_group)
        
        # Senkron açı kontrolü
        sync_angle_group = QGroupBox("Senkron Açı Kontrolü")
        sync_angle_layout = QGridLayout(sync_angle_group)
        
        # X ekseni senkron açı
        sync_angle_layout.addWidget(QLabel("X Ekseni (her iki robot):"), 0, 0)
        self.sync_x_angle_spinbox = QSpinBox()
        self.sync_x_angle_spinbox.setRange(-360, 360)
        self.sync_x_angle_spinbox.setValue(0)
        self.sync_x_angle_spinbox.setSuffix("°")
        sync_angle_layout.addWidget(self.sync_x_angle_spinbox, 0, 1)
        
        sync_x_angle_btn = QPushButton("X'e Git (Senkron)")
        sync_x_angle_btn.clicked.connect(lambda: self.send_sync_angle_command('x', self.sync_x_angle_spinbox.value()))
        sync_angle_layout.addWidget(sync_x_angle_btn, 0, 2)
        
        # Y ekseni senkron açı
        sync_angle_layout.addWidget(QLabel("Y Ekseni (her iki robot):"), 1, 0)
        self.sync_y_angle_spinbox = QSpinBox()
        self.sync_y_angle_spinbox.setRange(-360, 360)
        self.sync_y_angle_spinbox.setValue(0)
        self.sync_y_angle_spinbox.setSuffix("°")
        sync_angle_layout.addWidget(self.sync_y_angle_spinbox, 1, 1)
        
        sync_y_angle_btn = QPushButton("Y'e Git (Senkron)")
        sync_y_angle_btn.clicked.connect(lambda: self.send_sync_angle_command('y', self.sync_y_angle_spinbox.value()))
        sync_angle_layout.addWidget(sync_y_angle_btn, 1, 2)
        
        # Z ekseni senkron açı
        sync_angle_layout.addWidget(QLabel("Z Ekseni (her iki robot):"), 2, 0)
        self.sync_z_angle_spinbox = QSpinBox()
        self.sync_z_angle_spinbox.setRange(-360, 360)
        self.sync_z_angle_spinbox.setValue(0)
        self.sync_z_angle_spinbox.setSuffix("°")
        sync_angle_layout.addWidget(self.sync_z_angle_spinbox, 2, 1)
        
        sync_z_angle_btn = QPushButton("Z'e Git (Senkron)")
        sync_z_angle_btn.clicked.connect(lambda: self.send_sync_angle_command('z', self.sync_z_angle_spinbox.value()))
        sync_angle_layout.addWidget(sync_z_angle_btn, 2, 2)
        
        layout.addWidget(sync_angle_group)
        
        # Hızlı açı komutları
        quick_angle_group = QGroupBox("Hızlı Açı Komutları")
        quick_angle_layout = QGridLayout(quick_angle_group)
        
        # Robot 1 hızlı açı komutları
        quick_angle_layout.addWidget(QLabel("Robot 1:"), 0, 0)
        quick_angle_layout.addWidget(QPushButton("0°"), 0, 1)
        quick_angle_layout.addWidget(QPushButton("90°"), 0, 2)
        quick_angle_layout.addWidget(QPushButton("180°"), 0, 3)
        quick_angle_layout.addWidget(QPushButton("270°"), 0, 4)
        
        # Robot 2 hızlı açı komutları
        quick_angle_layout.addWidget(QLabel("Robot 2:"), 1, 0)
        quick_angle_layout.addWidget(QPushButton("0°"), 1, 1)
        quick_angle_layout.addWidget(QPushButton("90°"), 1, 2)
        quick_angle_layout.addWidget(QPushButton("180°"), 1, 3)
        quick_angle_layout.addWidget(QPushButton("270°"), 1, 4)
        
        layout.addWidget(quick_angle_group)
        
        layout.addStretch()
        return widget
        
    def create_servo_control_tab(self):
        """MKS Servo kontrol sekmesi"""
        widget = QWidget()
        layout = QVBoxLayout(widget)
        
        # Servo durumu gösterimi
        status_group = QGroupBox("MKS Servo Durumu")
        status_layout = QGridLayout(status_group)
        
        # Robot 1 servo durumu
        status_layout.addWidget(QLabel("Robot 1 Servo Açıları:"), 0, 0)
        self.robot1_servo_x_label = QLabel("X: --°")
        self.robot1_servo_y_label = QLabel("Y: --°")
        self.robot1_servo_z_label = QLabel("Z: --°")
        status_layout.addWidget(self.robot1_servo_x_label, 0, 1)
        status_layout.addWidget(self.robot1_servo_y_label, 0, 2)
        status_layout.addWidget(self.robot1_servo_z_label, 0, 3)
        
        # Robot 2 servo durumu
        status_layout.addWidget(QLabel("Robot 2 Servo Açıları:"), 1, 0)
        self.robot2_servo_x_label = QLabel("X: --°")
        self.robot2_servo_y_label = QLabel("Y: --°")
        self.robot2_servo_z_label = QLabel("Z: --°")
        status_layout.addWidget(self.robot2_servo_x_label, 1, 1)
        status_layout.addWidget(self.robot2_servo_y_label, 1, 2)
        status_layout.addWidget(self.robot2_servo_z_label, 1, 3)
        
        layout.addWidget(status_group)
        
        # Servo senkronizasyon kontrolleri
        sync_group = QGroupBox("Servo Senkronizasyon")
        sync_layout = QGridLayout(sync_group)
        
        # Robot 1 senkronizasyon
        sync_layout.addWidget(QLabel("Robot 1:"), 0, 0)
        robot1_sync_x_btn = QPushButton("X Senkronize")
        robot1_sync_x_btn.clicked.connect(lambda: self.send_servo_sync_command(1, 'x'))
        sync_layout.addWidget(robot1_sync_x_btn, 0, 1)
        
        robot1_sync_y_btn = QPushButton("Y Senkronize")
        robot1_sync_y_btn.clicked.connect(lambda: self.send_servo_sync_command(1, 'y'))
        sync_layout.addWidget(robot1_sync_y_btn, 0, 2)
        
        robot1_sync_z_btn = QPushButton("Z Senkronize")
        robot1_sync_z_btn.clicked.connect(lambda: self.send_servo_sync_command(1, 'z'))
        sync_layout.addWidget(robot1_sync_z_btn, 0, 3)
        
        robot1_sync_all_btn = QPushButton("Tümü Senkronize")
        robot1_sync_all_btn.clicked.connect(lambda: self.send_servo_sync_command(1, 'a'))
        sync_layout.addWidget(robot1_sync_all_btn, 0, 4)
        
        # Robot 2 senkronizasyon
        sync_layout.addWidget(QLabel("Robot 2:"), 1, 0)
        robot2_sync_x_btn = QPushButton("X Senkronize")
        robot2_sync_x_btn.clicked.connect(lambda: self.send_servo_sync_command(2, 'x'))
        sync_layout.addWidget(robot2_sync_x_btn, 1, 1)
        
        robot2_sync_y_btn = QPushButton("Y Senkronize")
        robot2_sync_y_btn.clicked.connect(lambda: self.send_servo_sync_command(2, 'y'))
        sync_layout.addWidget(robot2_sync_y_btn, 1, 2)
        
        robot2_sync_z_btn = QPushButton("Z Senkronize")
        robot2_sync_z_btn.clicked.connect(lambda: self.send_servo_sync_command(2, 'z'))
        sync_layout.addWidget(robot2_sync_z_btn, 1, 3)
        
        robot2_sync_all_btn = QPushButton("Tümü Senkronize")
        robot2_sync_all_btn.clicked.connect(lambda: self.send_servo_sync_command(2, 'a'))
        sync_layout.addWidget(robot2_sync_all_btn, 1, 4)
        
        layout.addWidget(sync_group)
        
        # Servo durumu sorgulama
        query_group = QGroupBox("Servo Durumu Sorgulama")
        query_layout = QHBoxLayout(query_group)
        
        robot1_query_btn = QPushButton("Robot 1 Servo Durumu")
        robot1_query_btn.clicked.connect(lambda: self.send_servo_query_command(1))
        query_layout.addWidget(robot1_query_btn)
        
        robot2_query_btn = QPushButton("Robot 2 Servo Durumu")
        robot2_query_btn.clicked.connect(lambda: self.send_servo_query_command(2))
        query_layout.addWidget(robot2_query_btn)
        
        layout.addWidget(query_group)
        
        # Otomatik senkronizasyon
        auto_group = QGroupBox("Otomatik Senkronizasyon")
        auto_layout = QVBoxLayout(auto_group)
        
        self.auto_sync_checkbox = QCheckBox("Otomatik Servo Senkronizasyonu")
        self.auto_sync_checkbox.stateChanged.connect(self.toggle_auto_sync)
        auto_layout.addWidget(self.auto_sync_checkbox)
        
        auto_layout.addWidget(QLabel("Bu özellik aktifken robotlar servo pozisyonlarını otomatik olarak takip eder."))
        
        layout.addWidget(auto_group)
        
        layout.addStretch()
        return widget
        
    def send_servo_sync_command(self, robot_num, axis):
        """Servo senkronizasyon komutu gönder"""
        command = f"s{axis}"
        
        if robot_num == 1 and self.robot1_worker:
            self.robot1_worker.send_command(command)
        elif robot_num == 2 and self.robot2_worker:
            self.robot2_worker.send_command(command)
            
    def send_servo_query_command(self, robot_num):
        """Servo durumu sorgulama komutu gönder"""
        command = "q"
        
        if robot_num == 1 and self.robot1_worker:
            self.robot1_worker.send_command(command)
        elif robot_num == 2 and self.robot2_worker:
            self.robot2_worker.send_command(command)
            
    def toggle_auto_sync(self, state):
        """Otomatik senkronizasyonu aç/kapat"""
        if state == Qt.CheckState.Checked.value:
            self.log_message("Otomatik servo senkronizasyonu aktif")
        else:
            self.log_message("Otomatik servo senkronizasyonu deaktif")
        
    def send_angle_command(self, robot_num, axis, angle):
        """Açı komutu gönder"""
        command = f"a{axis}={angle}"
        
        if robot_num == 1 and self.robot1_worker:
            self.robot1_worker.send_command(command)
        elif robot_num == 2 and self.robot2_worker:
            self.robot2_worker.send_command(command)
            
    def send_sync_angle_command(self, axis, angle):
        """Senkron açı komutu gönder"""
        command = f"a{axis}={angle}"
        
        if self.robot1_worker:
            self.robot1_worker.send_command(command)
        if self.robot2_worker:
            self.robot2_worker.send_command(command)
        
    def log_message(self, message):
        """Log mesajı ekle"""
        timestamp = time.strftime("%H:%M:%S")
        self.log_text.append(f"[{timestamp}] {message}")
        
    def closeEvent(self, event):
        """Uygulama kapatılırken bağlantıları kes"""
        if self.robot1_worker:
            self.robot1_worker.stop()
        if self.robot2_worker:
            self.robot2_worker.stop()
        event.accept()

def main():
    app = QApplication(sys.argv)
    window = RobotController()
    window.show()
    sys.exit(app.exec())

if __name__ == "__main__":
    main()
