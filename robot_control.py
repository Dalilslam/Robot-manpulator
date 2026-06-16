#!/usr/bin/env python3
"""
DoFBot - Захват с сеткой 3x4
ОПТИМИЗИРОВАННАЯ ПОСЛЕДОВАТЕЛЬНОСТЬ: прямой подход к калиброванной точке -> захват -> подъем -> выгрузка
Полная интеграция с калибратором 3x4.
"""

import cv2
import numpy as np
import time
import sys
import os
import json
from datetime import datetime

# Отключаем графический интерфейс QT, так как работаем offscreen
os.environ['QT_QPA_PLATFORM'] = 'offscreen'

try:
    from Arm_Lib import Arm_Device
except ImportError:
    print("⚠️ Arm_Lib не найдена! Режим симуляции.")
    Arm_Device = None

# ========== НАСТРОЙКИ ==========
HOME_ANGLES = [90, 90, 40, -10, 90]

PLACE_POSITIONS = [
    [160, 65, 40, 20, 60],
    [150, 65, 40, 20, 60],
    [165, 65, 40, 20, 60],
    [120, 65, 40, 20, 60],
]

CLAW_OPEN = 90
CLAW_CLOSE = 137
CLAW_OPEN_WIDE = 60

MOVE_SPEED = 800
GRAB_SPEED = 600
PLACE_SPEED = 1000

CHECK_INTERVAL = 0.5
MOTION_THRESHOLD = 0.015
REQUIRED_STOPS = 5

CAMERA_WIDTH = 640
CAMERA_HEIGHT = 480

# Переключено на формат калибратора
GRID_ROWS = 3
GRID_COLS = 4

MIN_CUBE_AREA = 400
DEBUG_MODE = False  

CALIBRATION_FILE = "grid_calibration.json"
PHOTOS_DIR = "camera_photos"

# ========== МАРКЕРЫ ==========
MARKER_SETTINGS = {
    'blue':    {'low': [100, 100, 50], 'high': [130, 255, 255], 'name': 'Blue'},
    'green':   {'low': [40, 100, 50],  'high': [80, 255, 255],  'name': 'Green'},
    'black':   {'low': [0, 0, 0],      'high': [180, 255, 50],  'name': 'Black'},
    'yellow':  {'low': [20, 100, 100], 'high': [35, 255, 255],  'name': 'Yellow'},
}

MIN_MARKER_AREA = 50

MARKER_DRAW_COLORS = {
    'blue': (255, 0, 0), 'green': (0, 255, 0),
    'black': (128, 128, 128), 'yellow': (0, 255, 255),
}

# ========== ЗАХВАТ ==========
GRAB_OFFSET_Y = 0    
GRAB_OFFSET_Z = 0   
LIFT_OFFSET = 30      # Фиксированный вертикальный подъем плеча после захвата

GRID_MARGIN = 30
GRID_EXPANSION = 20


class StateMachine:
    IDLE = "IDLE"
    WAITING_FOR_STOP = "WAITING"
    DETECTING_GRID = "DETECTING"
    MOVING_TO_CUBE = "MOVING"
    GRABBING = "GRABBING"
    PLACING = "PLACING"
    RETURNING = "RETURNING"
    DONE = "DONE"


class DynamicGridCalibrator:
    def __init__(self, rows=3, cols=4):
        self.rows = rows
        self.cols = cols
        self.grid_top_left = (0, 0)
        self.grid_bottom_right = (CAMERA_WIDTH, CAMERA_HEIGHT)
        self.markers = {}
        self.calibration_points = {}
        self.cell_angles = {}
        self.markers_found = False
        self.load()

    def load(self):
        if os.path.exists(CALIBRATION_FILE):
            try:
                with open(CALIBRATION_FILE, 'r') as f:
                    data = json.load(f)
                    file_rows = data.get('rows', 3)
                    file_cols = data.get('cols', 4)
                    print(f"📂 Загружена калибровка: {file_rows}x{file_cols}")
                    
                    if file_rows != self.rows or file_cols != self.cols:
                        print(f"⚠️ Конфигурация сетки изменилась, старая калибровка сброшена.")
                        self.calibration_points = {}
                        self.cell_angles = {}
                        return False
                    
                    if 'top_left' in data:
                        self.grid_top_left = tuple(data['top_left'])
                    if 'bottom_right' in data:
                        self.grid_bottom_right = tuple(data['bottom_right'])
                    
                    if 'calibration_points' in data:
                        for key, angles in data['calibration_points'].items():
                            row, col = map(int, key.split(','))
                            if 0 <= row < self.rows and 0 <= col < self.cols:
                                self.calibration_points[(row, col)] = angles[:5]
                    
                    if 'cell_angles' in data:
                        for key, angles in data['cell_angles'].items():
                            row, col = map(int, key.split(','))
                            if 0 <= row < self.rows and 0 <= col < self.cols:
                                self.cell_angles[(row, col)] = angles[:5]
                    
                    if self.calibration_points and len(self.calibration_points) < (self.rows * self.cols):
                        self.interpolate_all_cells()
                    
                    print(f"✅ Успешно загружено {len(self.calibration_points)} эталонных ячеек.")
                    return True
            except Exception as e:
                print(f"❌ Ошибка загрузки калибровки: {e}")
        return False

    def save(self):
        data = {
            'rows': self.rows, 'cols': self.cols,
            'top_left': list(self.grid_top_left),
            'bottom_right': list(self.grid_bottom_right),
            'calibration_points': {},
            'cell_angles': {}
        }
        for (row, col), angles in self.calibration_points.items():
            if 0 <= row < self.rows and 0 <= col < self.cols:
                data['calibration_points'][f"{row},{col}"] = [float(a) for a in angles]
        for (row, col), angles in self.cell_angles.items():
            if 0 <= row < self.rows and 0 <= col < self.cols:
                data['cell_angles'][f"{row},{col}"] = [float(a) for a in angles]
        with open(CALIBRATION_FILE, 'w') as f:
            json.dump(data, f, indent=2)

    def detect_markers(self, frame):
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
        markers = {}
        for marker_name, settings in MARKER_SETTINGS.items():
            low = np.array(settings['low'])
            high = np.array(settings['high'])
            mask = cv2.inRange(hsv, low, high)
            kernel = np.ones((3, 3), np.uint8)
            mask = cv2.erode(mask, kernel, iterations=1)
            mask = cv2.dilate(mask, kernel, iterations=1)
            contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            best = None
            max_area = 0
            for cnt in contours:
                area = cv2.contourArea(cnt)
                if area > MIN_MARKER_AREA and area > max_area:
                    max_area = area
                    best = cnt
            if best is not None:
                M = cv2.moments(best)
                if M["m00"] != 0:
                    cx = int(M["m10"] / M["m00"])
                    cy = int(M["m01"] / M["m00"])
                    markers[marker_name] = (cx, cy)
        return markers

    def update_grid_from_markers(self, markers):
        if len(markers) < 2:
            self.markers_found = False
            return False
        self.markers = markers
        all_x = [pos[0] for pos in markers.values()]
        all_y = [pos[1] for pos in markers.values()]
        self.grid_top_left = (
            max(0, min(all_x) - GRID_MARGIN - GRID_EXPANSION),
            max(0, min(all_y) - GRID_MARGIN - GRID_EXPANSION)
        )
        self.grid_bottom_right = (
            min(CAMERA_WIDTH, max(all_x) + GRID_MARGIN + GRID_EXPANSION),
            min(CAMERA_HEIGHT, max(all_y) + GRID_MARGIN + GRID_EXPANSION)
        )
        self.markers_found = True
        return True

    def get_cell_center(self, row, col):
        x1, y1 = self.grid_top_left
        x2, y2 = self.grid_bottom_right
        cell_w = (x2 - x1) / self.cols
        cell_h = (y2 - y1) / self.rows
        cx = int(x1 + (col + 0.5) * cell_w)
        cy = int(y1 + (row + 0.5) * cell_h)
        return (cx, cy)

    def get_cell(self, point):
        x, y = point
        x1, y1 = self.grid_top_left
        x2, y2 = self.grid_bottom_right
        tolerance_x = (x2 - x1) * 0.15
        tolerance_y = (y2 - y1) * 0.15
        if x < x1 - tolerance_x or x > x2 + tolerance_x or y < y1 - tolerance_y or y > y2 + tolerance_y:
            return None
        cell_w = (x2 - x1) / self.cols
        cell_h = (y2 - y1) / self.rows
        col = min(self.cols - 1, max(0, int((x - x1) / cell_w)))
        row = min(self.rows - 1, max(0, int((y - y1) / cell_h)))
        return (row, col)

    def get_angles(self, row, col):
        if (row, col) in self.calibration_points:
            return self.calibration_points[(row, col)]
        if (row, col) in self.cell_angles:
            return self.cell_angles[(row, col)]
        return None

    def set_calibration_point(self, row, col, angles):
        if 0 <= row < self.rows and 0 <= col < self.cols:
            self.calibration_points[(row, col)] = angles[:5]
            self.interpolate_all_cells()
            self.save()

    def interpolate_all_cells(self):
        if len(self.calibration_points) < 2:
            return
        points = []
        for (row, col), angles in self.calibration_points.items():
            cx, cy = self.get_cell_center(row, col)
            points.append({'row': row, 'col': col, 'cx': cx, 'cy': cy, 'angles': np.array(angles)})
        self.cell_angles = {}
        for row in range(self.rows):
            for col in range(self.cols):
                if (row, col) in self.calibration_points:
                    continue
                cx, cy = self.get_cell_center(row, col)
                weights = []
                for p in points:
                    dist = max(np.sqrt((cx - p['cx'])**2 + (cy - p['cy'])**2), 1)
                    weights.append(1.0 / dist)
                total = sum(weights)
                weights = [w / total for w in weights]
                interpolated = np.zeros(5)
                for w, p in zip(weights, points):
                    interpolated += w * p['angles']
                angles = [float(int(round(a))) for a in interpolated]
                for i in range(5):
                    if i == 3:
                        angles[i] = np.clip(angles[i], -90, 90)
                    else:
                        angles[i] = np.clip(angles[i], 0, 180)
                self.cell_angles[(row, col)] = angles

    def get_calibration_status(self):
        return len(self.calibration_points), (self.rows * self.cols)

    def show_info(self):
        print("\n" + "="*50)
        print("📐 ТЕКУЩИЙ СТАТУС СЕТКИ 3х4")
        cal, total = self.get_calibration_status()
        print(f"   Вручную настроено ячеек: {cal}/{total}")
        for row in range(self.rows):
            for col in range(self.cols):
                cell_num = row * self.cols + col + 1
                if (row, col) in self.calibration_points:
                    angles = self.calibration_points[(row, col)]
                    print(f"     [РУЧНАЯ] Ячейка #{cell_num} ({row},{col}): {[int(a) for a in angles]}")
                elif (row, col) in self.cell_angles:
                    angles = self.cell_angles[(row, col)]
                    print(f"     [РАСЧЕТНАЯ] Ячейка #{cell_num} ({row},{col}): {[int(a) for a in angles]}")
                else:
                    print(f"     [НЕТ ДАННЫХ] Ячейка #{cell_num} ({row},{col})")
        print("="*50)


class DoFBotGrabSystem:
    def __init__(self):
        print("\n" + "="*60)
        print("🤖 DoFBot - ИНТЕРФЕЙС УПРАВЛЕНИЯ СЕТКОЙ 3х4")
        print("="*60)
        
        os.makedirs(PHOTOS_DIR, exist_ok=True)
        
        self.arm = None
        if Arm_Device:
            try:
                self.arm = Arm_Device()
                time.sleep(0.1)
                print("✅ Физический робот успешно инициализирован.")
            except Exception as e:
                print(f"❌ Не удалось подключиться к плате Arm_Device: {e}")
        
        self.cap = None
        self.init_camera()
        
        self.grid = DynamicGridCalibrator(GRID_ROWS, GRID_COLS)
        
        self.state = StateMachine.IDLE
        self.prev_frame = None
        self.stopped_counter = 0
        self.last_check_time = time.time()
        self.photo_counter = 0
        self.cycle_count = 0
        self.placement_index = 0
        
        self.grid.show_info()
        self.print_menu()

    def init_camera(self):
        for cam_id in [0, 1, 2]:
            cap = cv2.VideoCapture(cam_id)
            if cap.isOpened():
                cap.set(cv2.CAP_PROP_FRAME_WIDTH, CAMERA_WIDTH)
                cap.set(cv2.CAP_PROP_FRAME_HEIGHT, CAMERA_HEIGHT)
                cap.set(cv2.CAP_PROP_FPS, 30)
                cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
                ret, test = cap.read()
                if ret and test is not None:
                    self.cap = cap
                    print(f"✅ Видеопоток захвачен (Camera ID: {cam_id})")
                    return
                cap.release()
        print("❌ Критическая ошибка: Камера не обнаружена на шине!")
        sys.exit(1)

    def get_fresh_frame(self):
        if self.cap is None:
            return None
        for _ in range(5):
            self.cap.grab()
        for _ in range(3):
            ret, frame = self.cap.read()
            if ret and frame is not None and frame.size > 0:
                return frame
            time.sleep(0.05)
        return None

    def detect_red_cube(self, frame):
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
        mask1 = cv2.inRange(hsv, np.array([0, 120, 100]), np.array([10, 255, 255]))
        mask2 = cv2.inRange(hsv, np.array([170, 120, 100]), np.array([180, 255, 255]))
        mask = cv2.bitwise_or(mask1, mask2)
        kernel = np.ones((5, 5), np.uint8)
        mask = cv2.erode(mask, kernel, iterations=2)
        mask = cv2.dilate(mask, kernel, iterations=2)
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        best = None
        max_area = 0
        for cnt in contours:
            area = cv2.contourArea(cnt)
            if area > MIN_CUBE_AREA and area > max_area:
                max_area = area
                best = cnt
        if best is not None:
            M = cv2.moments(best)
            if M["m00"] != 0:
                cx = int(M["m10"] / M["m00"])
                cy = int(M["m01"] / M["m00"])
                x, y, w, h = cv2.boundingRect(best)
                return (cx, cy), max_area, mask, (x, y, w, h)
        return None, 0, mask, None

    def save_photo(self, frame, suffix=""):
        self.photo_counter += 1
        timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        filename = f"photo{self.photo_counter:03d}_{timestamp}{suffix}.jpg"
        filepath = os.path.join(PHOTOS_DIR, filename)
        cv2.imwrite(filepath, frame)
        return filepath

    def draw_debug_frame(self, frame, cube_pos=None, cube_rect=None):
        result = frame.copy()
        markers = self.grid.detect_markers(frame)
        if len(markers) >= 2:
            self.grid.update_grid_from_markers(markers)
        
        for name, (mx, my) in markers.items():
            color = MARKER_DRAW_COLORS.get(name, (255, 255, 255))
            cv2.circle(result, (mx, my), 14, (255, 255, 255), 2)
            cv2.circle(result, (mx, my), 12, color, 2)
            cv2.putText(result, name, (mx+18, my+5), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 2)
        
        x1, y1 = self.grid.grid_top_left
        x2, y2 = self.grid.grid_bottom_right
        cell_w = (x2 - x1) / self.grid.cols
        cell_h = (y2 - y1) / self.grid.rows
        
        cv2.rectangle(result, (x1, y1), (x2, y2), (0, 255, 0), 2)
        
        # Сетка линий под размер 3х4
        for i in range(1, self.grid.cols):
            x = int(x1 + i * cell_w)
            cv2.line(result, (x, y1), (x, y2), (0, 255, 0), 2)
        for i in range(1, self.grid.rows):
            y = int(y1 + i * cell_h)
            cv2.line(result, (x1, y), (x2, y), (0, 255, 0), 2)
        
        for row in range(self.grid.rows):
            for col in range(self.grid.cols):
                cx, cy = self.grid.get_cell_center(row, col)
                cell_num = row * self.grid.cols + col + 1
                cv2.putText(result, f"#{cell_num}", (cx-15, cy+5),
                           cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2)
        
        if cube_pos is not None:
            cx, cy = cube_pos
            cv2.line(result, (cx-20, cy), (cx+20, cy), (0, 255, 0), 3)
            cv2.line(result, (cx, cy-20), (cx, cy+20), (0, 255, 0), 3)
            cv2.circle(result, (cx, cy), 25, (0, 255, 0), 3)
        
        return result

    def move_arm(self, angles, time_ms=MOVE_SPEED):
        if DEBUG_MODE:
            print(f"   🐛 ДЕМО-РЕЖИМ move -> {[int(a) for a in angles]}")
            time.sleep(0.5)
            return
        if self.arm is None:
            time.sleep(time_ms / 1000.0)
            return
        for i, angle in enumerate(angles[:5]):
            self.arm.Arm_serial_servo_write(i + 1, int(angle), time_ms)
            time.sleep(0.01)
        time.sleep(time_ms / 1000.0)

    def set_gripper(self, angle, time_ms=400):
        if DEBUG_MODE:
            print(f"   🐛 ДЕМО-РЕЖИМ gripper -> {angle}")
            time.sleep(0.3)
            return
        if self.arm is None:
            time.sleep(time_ms / 1000.0)
            return
        self.arm.Arm_serial_servo_write(6, int(angle), time_ms)
        time.sleep(time_ms / 1000.0)

    def go_home(self):
        print("🏠 Инициализация позиции HOME...")
        self.move_arm(HOME_ANGLES)
        self.set_gripper(CLAW_OPEN)

    def check_motion(self):
        frame = self.get_fresh_frame()
        if frame is None:
            return False
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        gray = cv2.GaussianBlur(gray, (21, 21), 0)
        if self.prev_frame is None:
            self.prev_frame = gray
            return False
        current_time = time.time()
        if current_time - self.last_check_time >= CHECK_INTERVAL:
            delta = cv2.absdiff(self.prev_frame, gray)
            thresh = cv2.threshold(delta, 25, 255, cv2.THRESH_BINARY)[1]
            changed = cv2.countNonZero(thresh)
            ratio = changed / (gray.shape[0] * gray.shape[1])
            self.prev_frame = gray
            self.last_check_time = current_time
            if ratio > MOTION_THRESHOLD:
                self.stopped_counter = 0
                return False
            else:
                self.stopped_counter += 1
                if self.stopped_counter >= REQUIRED_STOPS:
                    self.stopped_counter = 0
                    return True
        return False

    def detect_grid_and_cube(self):
        print("\n🔍 ПОИСК КУБИКА...")
        frame = self.get_fresh_frame()
        if frame is None:
            return None, None, None
        
        markers = self.grid.detect_markers(frame)
        if len(markers) < 2:
            print("❌ Недостаточно маркеров для позиционирования сетки")
            return None, None, None
        
        self.grid.update_grid_from_markers(markers)
        
        cube_pos, area, _, cube_rect = self.detect_red_cube(frame)
        if cube_pos is None:
            print("❌ Красный кубик не обнаружен")
            return None, None, None
        
        cell = self.grid.get_cell(cube_pos)
        if cell is None:
            print("❌ Кубик обнаружен, но находится вне сетки")
            return None, None, None
        
        cell_num = cell[0] * self.grid.cols + cell[1] + 1
        print(f"✅ Кубик найден в ячейке #{cell_num} ({cell[0]},{cell[1]})")
        
        angles = self.grid.get_angles(*cell)
        if angles is None:
            print("❌ Ошибка: Отсутствуют углы калибровки для этой ячейки!")
            return None, None, None
        
        marked = self.draw_debug_frame(frame, cube_pos, cube_rect)
        self.save_photo(marked, "_detected")
        
        return cell, angles, cube_pos

    def execute_grab_sequence(self, cell, angles):
        cell_num = cell[0] * self.grid.cols + cell[1] + 1
        print("\n" + "="*50)
        print(f"🎯 СТАРТ ПРЯМОГО ЗАХВАТА ИЗ ЯЧЕЙКИ #{cell_num}")
        print("="*50)
        
        print("1️⃣ Широкое открытие схвата...")
        self.set_gripper(CLAW_OPEN_WIDE, 400)
        time.sleep(0.1)
        
        print("2️⃣ Переход в калиброванную точку...")
        self.state = StateMachine.MOVING_TO_CUBE
        self.move_arm(angles, MOVE_SPEED)
        time.sleep(0.3)
        
        print("3️⃣ Зажатие кубика...")
        self.state = StateMachine.GRABBING
        self.set_gripper(CLAW_CLOSE, 600)
        time.sleep(0.5)
        
        print(f"4️⃣ Безопасный вертикальный подъем на {LIFT_OFFSET}°...")
        lift_angles = list(angles).copy()
        lift_angles[1] += LIFT_OFFSET  
        
        lift_angles = [np.clip(lift_angles[i], -90, 90) if i == 3 else np.clip(lift_angles[i], 0, 180) for i in range(5)]
        
        self.move_arm(lift_angles, GRAB_SPEED)
        time.sleep(0.2)
        
        print("5️⃣ Перенос кубика на платформу выгрузки...")
        self.state = StateMachine.PLACING
        
        place_idx = self.placement_index % len(PLACE_POSITIONS)
        place_angles = list(PLACE_POSITIONS[place_idx]).copy()
        
        if len(place_angles) < 5:
            place_angles += [90] * (5 - len(place_angles))
            
        print(f"   Позиция выгрузки #{place_idx + 1}: {[int(a) for a in place_angles]}")
        self.move_arm(place_angles, PLACE_SPEED)
        time.sleep(0.3)
        
        print("6️⃣ Освобождение кубика...")
        self.set_gripper(CLAW_OPEN_WIDE, 500)
        time.sleep(0.3)
        
        print("7️⃣ Возврат в позицию HOME...")
        self.state = StateMachine.RETURNING
        self.move_arm(HOME_ANGLES, MOVE_SPEED)
        self.set_gripper(CLAW_OPEN, 300)
        
        self.placement_index += 1
        self.state = StateMachine.DONE
        print("\n✅ Цикл прямого переноса успешно завершен!")

    def run_cycle(self):
        self.cycle_count += 1
        print(f"\n{'='*60}")
        print(f"🔄 АВТОМАТИЧЕСКИЙ ЦИКЛ №{self.cycle_count}")
        print(f"{'='*60}")
        
        print("\n⏳ Ожидание фиксации картинки (стоп-кадр)...")
        self.state = StateMachine.WAITING_FOR_STOP
        while True:
            if self.check_motion():
                print("✅ Движение в кадре остановлено!")
                break
            time.sleep(0.1)
        time.sleep(1.0)
        
        self.state = StateMachine.DETECTING_GRID
        for attempt in range(5):
            cell, angles, cube_pos = self.detect_grid_and_cube()
            if cell is not None and angles is not None:
                break
            time.sleep(0.5)
        else:
            print("❌ Не удалось найти кубик за 5 попыток!")
            self.state = StateMachine.IDLE
            return False
        
        self.execute_grab_sequence(cell, angles)
        self.state = StateMachine.IDLE
        self.prev_frame = None
        return True

    def quick_calibrate(self):
        """Интерактивный ручной ввод углов для всех ячеек сетки 3x4 без использования детекции"""
        print(f"\n🚀 РУЧНАЯ НАСТРОЙКА ВСЕХ {self.grid.rows * self.grid.cols} ЯЧЕЕК СЕТКИ")
        
        targets = []
        for r in range(self.grid.rows):
            for c in range(self.grid.cols):
                targets.append((r, c))
        
        num_servos = 6 # Калибратор ожидает 6 углов
        
        for target in targets:
            cell_num = target[0] * self.grid.cols + target[1] + 1
            print(f"\n🎯 Наведите манипулятор на ячейку #{cell_num} ({target[0]},{target[1]})")
            input("   Выставьте робота руками/командами и нажмите Enter...")
            
            success = False
            while not success:
                try:
                    angles_str = input(f"   Введите текущие 6 углов через пробел: ").strip()
                    angles = [float(x) for x in angles_str.split()]
                    
                    if len(angles) == num_servos:
                        validated = []
                        for i, a in enumerate(angles):
                            if i == 3:
                                validated.append(np.clip(a, -90, 90))
                            else:
                                validated.append(np.clip(a, 0, 180))
                        
                        self.grid.set_calibration_point(*target, validated)
                        print(f"   ✅ Данные для ячейки {target} успешно сохранены!")
                        success = True
                    else:
                        print(f"   ❌ Ошибка: Требуется ровно 6 чисел!")
                except ValueError:
                    print("   ❌ Ошибка: Вводите только числа через пробел.")
        
        print("\n🎉 Калибровка успешно завершена!")
        self.grid.show_info()

    def test_grid_detection(self):
        print("\n🧪 РЕЖИМ ТЕСТИРОВАНИЯ СЕТКИ (Для выхода нажмите Ctrl+C)")
        try:
            while True:
                frame = self.get_fresh_frame()
                if frame is None: continue
                cube_pos, _, _, _ = self.detect_red_cube(frame)
                markers = self.grid.detect_markers(frame)
                if len(markers) >= 2:
                    self.grid.update_grid_from_markers(markers)
                
                if cube_pos:
                    cell = self.grid.get_cell(cube_pos)
                    if cell:
                        cell_num = cell[0] * self.grid.cols + cell[1] + 1
                        print(f"\r📍 Статус: Кубик в ячейке #{cell_num} ({cell[0]},{cell[1]})   ", end="")
                    else:
                        print(f"\r📍 Статус: ВНЕ СЕТКИ   ", end="")
                else:
                    print(f"\r🔍 Статус: Поиск красного объекта...   ", end="")
                time.sleep(0.5)
        except KeyboardInterrupt:
            print("\n✅ Тестирование завершено.")

    def take_grid_photo(self):
        print("\n📸 Создание отладочного снимка...")
        frame = self.get_fresh_frame()
        if frame is not None:
            marked = self.draw_debug_frame(frame)
            self.save_photo(frame, "_original")
            self.save_photo(marked, "_grid")
            print("✅ Фотографии сохранены в директорию camera_photos/")

    def print_menu(self):
        print("\n📋 ДОСТУПНЫЕ КОМАНДЫ ИНТЕРФЕЙСА:")
        print("  s - Запустить полный автоматический цикл")
        print("  3 - Выполнить мгновенный захват")
        print("  c - Калибровка: Вручную настроить ВСЕ ячейки по очереди")
        print("  p - Сделать снимок с камеры и наложить сетку")
        print("  t - Непрерывный тест детекции кубика в консоли")
        print("  i - Вывести текущие калибровочные данные")
        print("  q - Выход из программы")

    def run(self):
        self.go_home()
        while True:
            try:
                cmd = input("\n📋 Введите команду: ").strip().lower()
                if cmd == 's': self.run_cycle()
                elif cmd == '3':
                    cell, angles, pos = self.detect_grid_and_cube()
                    if cell and angles: self.execute_grab_sequence(cell, angles)
                elif cmd == 'c': self.quick_calibrate()
                elif cmd == 'p': self.take_grid_photo()
                elif cmd == 't': self.test_grid_detection()
                elif cmd == 'i': self.grid.show_info()
                elif cmd == 'q': break
            except KeyboardInterrupt:
                break
            except Exception as e:
                print(f"❌ Системное исключение: {e}")
        
        if self.cap: self.cap.release()
        print("✅ Программа успешно завершена. Робот отключен.")


if __name__ == "__main__":
    system = DoFBotGrabSystem()
    system.run()