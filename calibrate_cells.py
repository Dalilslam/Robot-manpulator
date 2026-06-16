#!/usr/bin/env python3
"""
ПРОСТОЙ калибратор ячеек DoFBot
Для каждой ячейки вручную настраиваем углы
HOME: [90, 90, 40, -10, 90, 60]
"""

import time
import sys
import os
import json

os.environ['QT_QPA_PLATFORM'] = 'offscreen'

try:
    from Arm_Lib import Arm_Device
except ImportError:
    print("Arm_Lib не найдена!")
    sys.exit(1)

# ========== НАСТРОЙКИ ==========
HOME_ANGLES = [90, 90, 40, -20, 90, 60]

GRID_ROWS = 3
GRID_COLS = 4
CALIBRATION_FILE = "grid_calibration.json"

SERVO_NAMES = [
    "С1 БАЗА (влево-вправо)",
    "С2 ПЛЕЧО (вперед-назад)",
    "С3 ЛОКОТЬ (высота)",
    "С4 ЗАПЯСТЬЕ (наклон кисти)",
    "С5 ПРЕДПЛЕЧЬЕ",
    "С6 КИСТЬ (вращение)",
]

SERVO_LIMITS = [
    (0, 180), (0, 180), (0, 180), (-90, 90), (0, 180), (0, 180)
]

DEFAULT_STEPS = [10, 5, 5, 5, 5, 10]
# ===============================

class SimpleCalibrator:
    def __init__(self):
        self.arm = Arm_Device()
        time.sleep(0.1)
        
        self.angles = HOME_ANGLES.copy()
        self.current_servo = 0
        self.steps = DEFAULT_STEPS.copy()
        self.calibration = {}
        self.load()
    
    def load(self):
        if os.path.exists(CALIBRATION_FILE):
            try:
                with open(CALIBRATION_FILE, 'r') as f:
                    data = json.load(f)
                    for key, angles in data.get('calibration_points', {}).items():
                        row, col = map(int, key.split(','))
                        ang = list(angles)
                        while len(ang) < 6:
                            ang.append(90)
                        self.calibration[(row, col)] = ang[:6]
                print(f"✅ Загружено {len(self.calibration)} ячеек")
            except:
                pass
    
    def save(self):
        data = {
            'rows': GRID_ROWS, 'cols': GRID_COLS,
            'top_left': [0, 0], 'bottom_right': [640, 480],
            'calibration_points': {}
        }
        for (row, col), angles in self.calibration.items():
            data['calibration_points'][f"{row},{col}"] = [float(a) for a in angles]
        
        with open(CALIBRATION_FILE, 'w') as f:
            json.dump(data, f, indent=2)
        print(f"✅ Сохранено!")
    
    def move_servo(self, servo_id, angle):
        """Переместить один сервопривод"""
        try:
            self.arm.Arm_serial_servo_write(servo_id, int(angle), 400)
            time.sleep(0.4)
        except Exception as e:
            print(f"❌ Ошибка С{servo_id}: {e}")
    
    def move_all(self):
        """Переместить все сервоприводы"""
        for i in range(6):
            self.move_servo(i+1, self.angles[i])
            time.sleep(0.05)
        time.sleep(0.3)
    
    def print_status(self):
        print("\n" + "="*55)
        print("🎯 НАСТРОЙКА УГЛОВ")
        print("="*55)
        for i in range(6):
            mark = " ◄══" if i == self.current_servo else ""
            print(f"  С{i+1}: {int(self.angles[i]):>4}°  {SERVO_NAMES[i]}{mark}")
        print(f"\n  Выбран: {SERVO_NAMES[self.current_servo]}")
        print(f"  Шаг: {self.steps[self.current_servo]}°")
        print("-"*55)
        print("  1-6: выбрать | W: + | S: - | +/-: шаг")
        print("  DONE: сохранить | QUIT: выход")
        print("="*55)
    
    def adjust(self, delta):
        idx = self.current_servo
        new_angle = self.angles[idx] + delta
        low, high = SERVO_LIMITS[idx]
        if low <= new_angle <= high:
            self.angles[idx] = new_angle
            self.move_servo(idx+1, self.angles[idx])
            print(f"   С{idx+1}: {int(self.angles[idx])}°")
        else:
            print(f"   Лимит! ({low}..{high})")
    
    def calibrate_cell(self, row, col, desc=""):
        print(f"\n{'='*50}")
        print(f"🔧 ЯЧЕЙКА ({row},{col}) {desc}")
        print(f"{'='*50}")
        print("Положите кубик в ячейку и настройте углы")
        print("Схват должен быть ТОЧНО над кубиком (2-3 см выше)\n")
        
        # Загружаем предыдущие углы если есть
        if (row, col) in self.calibration:
            self.angles = self.calibration[(row, col)].copy()
            self.move_all()
            print(f"📂 Загружены предыдущие углы")
        
        while True:
            self.print_status()
            cmd = input("> ").strip().lower()
            
            if cmd in ['1','2','3','4','5','6']:
                self.current_servo = int(cmd) - 1
            
            elif cmd in ['w', '']:
                self.adjust(self.steps[self.current_servo])
            
            elif cmd == 's':
                self.adjust(-self.steps[self.current_servo])
            
            elif cmd == '+':
                self.steps[self.current_servo] = min(20, self.steps[self.current_servo]+1)
                print(f"Шаг: {self.steps[self.current_servo]}°")
            
            elif cmd == '-':
                self.steps[self.current_servo] = max(1, self.steps[self.current_servo]-1)
                print(f"Шаг: {self.steps[self.current_servo]}°")
            
            elif cmd == 'done':
                self.calibration[(row, col)] = self.angles.copy()
                self.save()
                print(f"\n✅ Ячейка ({row},{col}) сохранена!")
                print(f"   Углы: {[int(a) for a in self.angles]}")
                return
            
            elif cmd == 'quit':
                return
    
    def show_table(self):
        if not self.calibration:
            print("\n❌ Нет данных")
            return
        
        print("\n" + "="*70)
        print("📋 ТАБЛИЦА УГЛОВ")
        print("="*70)
        print(f"  {'Ячейка':<8} {'С1':<6} {'С2':<6} {'С3':<6} {'С4':<6} {'С5':<6} {'С6':<6}")
        print("-"*70)
        for row in range(GRID_ROWS):
            for col in range(GRID_COLS):
                if (row, col) in self.calibration:
                    a = self.calibration[(row, col)]
                    print(f"  ({row},{col})   {int(a[0]):<6} {int(a[1]):<6} {int(a[2]):<6} {int(a[3]):<6} {int(a[4]):<6} {int(a[5]):<6}")
                else:
                    print(f"  ({row},{col})   {'—':<6} {'—':<6} {'—':<6} {'—':<6} {'—':<6} {'—':<6}")
        print("-"*70)
        print(f"  Откалибровано: {len(self.calibration)}/12")
        print("="*70)
    
    def run(self):
        print("\n" + "="*50)
        print("🔧 КАЛИБРАТОР ЯЧЕЕК")
        print(f"🏠 HOME: {HOME_ANGLES}")
        print("="*50)
        print("\n  1 - Калибровать 4 угла (быстро)")
        print("  2 - Калибровать ОДНУ ячейку")
        print("  3 - Калибровать ВСЕ 12 ячеек")
        print("  4 - Таблица")
        print("  q - Выход")
        
        choice = input("\n> ").strip().lower()
        
        if choice == '1':
            corners = [
                (0, 0, "СИНИЙ"),
                (0, 3, "ЗЕЛЕНЫЙ"),
                (2, 0, "ЧЕРНЫЙ"),
                (2, 3, "ЖЕЛТЫЙ"),
            ]
            for row, col, name in corners:
                print(f"\n▶️ Переместите кубик в ({row},{col}) - {name}")
                input("Нажмите Enter...")
                self.calibrate_cell(row, col, name)
            self.show_table()
        
        elif choice == '2':
            try:
                row, col = map(int, input("Ряд Колонка (0-2 0-3): ").split())
                self.calibrate_cell(row, col)
            except:
                print("❌ Ошибка")
        
        elif choice == '3':
            for row in range(GRID_ROWS):
                for col in range(GRID_COLS):
                    print(f"\n▶️ Переместите кубик в ({row},{col})")
                    input("Нажмите Enter...")
                    self.calibrate_cell(row, col)
            self.show_table()
        
        elif choice == '4':
            self.show_table()


if __name__ == "__main__":
    cal = SimpleCalibrator()
    cal.run()
