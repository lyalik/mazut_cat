# safety_system.py
import time

class SafetyManager:
    def __init__(self, home_position=None):
        # Геозоны
        self.safe_zone = None      # Разрешённая зона работы
        self.no_go_zones = []      # Запретные зоны (камни, мель, причалы)
        
        # Таймауты
        self.last_heartbeat = time.time()
        self.COMM_TIMEOUT = 60     # сек - потеря связи
        self.MOTION_TIMEOUT = 300  # сек - макс. время без движения
        
        # Состояния
        self.emergency_active = False
        self.safe_mode = False
        self.home = home_position  # (lat, lon) или None

    def point_in_polygon(self, point, polygon):
        """Проверка точки внутри полигона (ray casting)"""
        if not polygon:
            return True
        x, y = point
        inside = False
        n = len(polygon)
        j = n - 1
        for i in range(n):
            xi, yi = polygon[i]
            xj, yj = polygon[j]
            if ((yi > y) != (yj > y)) and (x < (xj - xi) * (y - yi) / (yj - yi) + xi):
                inside = not inside
            j = i
        return inside
        
    def setup_geofencing(self, safe_polygon, no_go_polygons=[]):
        """
        Настройка геозон
        safe_polygon: [(lat, lon), ...] - разрешённая зона
        no_go_polygons: список запретных зон
        """
        self.safe_zone = safe_polygon
        self.no_go_zones = no_go_polygons
        
    def check_geofence(self, current_pos):
        """
        Проверка нахождения в разрешённой зоне
        """
        if not self.point_in_polygon(current_pos, self.safe_zone):
            return ('OUTSIDE_SAFE_ZONE', current_pos)
        
        for i, no_go in enumerate(self.no_go_zones):
            if self.point_in_polygon(current_pos, no_go):
                return ('INSIDE_NO_GO_ZONE', i)
        
        return ('INSIDE_SAFE_ZONE', None)
    
    def monitor_system_health(self, sensors_data):
        """
        Мониторинг всех систем
        """
        alerts = []
        
        # Батарея
        if sensors_data['battery_voltage'] < 21.0:  # 24V система
            alerts.append(('LOW_BATTERY', sensors_data['battery_voltage']))
            if sensors_data['battery_voltage'] < 20.0:
                alerts.append(('CRITICAL_BATTERY', sensors_data['battery_voltage']))
        
        # Крен
        if abs(sensors_data['roll']) > 15.0:
            alerts.append(('EXCESSIVE_ROLL', sensors_data['roll']))
        
        # Температура моторов
        if sensors_data.get('motor_temp_left', 25) > 70:
            alerts.append(('MOTOR_OVERHEAT_LEFT', sensors_data['motor_temp_left']))
        
        # Утечка воды в отсеки
        if sensors_data.get('water_detected', False):
            alerts.append(('WATER_LEAK', 'Detected in electronics compartment'))
        
        return alerts
    
    def emergency_procedures(self, alert_type, alert_data):
        """
        Аварийные процедуры
        """
        if alert_type in ['EMERGENCY_STOP', 'WATER_LEAK', 'CRITICAL_BATTERY']:
            self.emergency_active = True
            self.execute_emergency_stop()
            self.send_distress_signal()
            
        elif alert_type in ['OUTSIDE_SAFE_ZONE', 'INSIDE_NO_GO_ZONE']:
            self.safe_mode = True
            self.return_to_safe_zone()
            
        elif alert_type == 'COMM_TIMEOUT':
            self.autonomous_return_home()
    
    def execute_emergency_stop(self):
        """
        Полная остановка всех систем
        """
        # Команда Arduino
        send_command("MOTOR_STOP")
        send_command("SKIMMER_OFF")
        send_command("PUMP_OFF")
        
        # Включение аварийных огней
        set_led_pattern('EMERGENCY_FLASH')
        
        # Отправка координат
        current_gps = get_gps_position()
        send_alert(f" АВАРИЙНАЯ ОСТАНОВКА\n📍 {current_gps}")
        
    def autonomous_return_home(self):
        """
        Автоматический возврат на базу при потере связи
        """
        # Генерация прямого маршрута к home
        current_pos = get_gps_position()
        direct_route = create_direct_route(current_pos, self.home)
        
        # Выполнение
        follow_route(direct_route, speed='slow')
        
    def collision_avoidance_priority(self, obstacles):
        """
        Приоритет избегания столкновений
        """
        # Сортировка по близости и опасности
        priority_order = {
            'person': 1,      # Высший приоритет
            'swimmer': 1,
            'boat_moving': 2,
            'boat_stopped': 3,
            'rock': 4,
            'buoy': 5
        }
        
        sorted_obs = sorted(obstacles, 
                           key=lambda x: (priority_order.get(x['type'], 99), 
                                         x['distance']))
        
        if sorted_obs:
            most_dangerous = sorted_obs[0]
            return self.calculate_avoidance_maneuver(most_dangerous)
        
        return None

# Интеграция в главный цикл
home_pos = (44.1000, 39.0050)  # Координаты базы в Туапсе
safety = SafetyManager(home_position=home_pos)

# Настройка геозон
safe_area = [
    (44.105, 39.000),
    (44.105, 39.010),
    (44.095, 39.010),
    (44.095, 39.000)
]

no_go_areas = [
    # Камни у берега
    [(44.098, 39.002), (44.098, 39.004), (44.096, 39.004), (44.096, 39.002)],
    # Мелководье
    [(44.097, 39.005), (44.097, 39.007), (44.095, 39.007), (44.095, 39.005)]
]

safety.setup_geofencing(safe_area, no_go_areas)

def main_loop_with_safety():
    while True:
        current_pos = get_gps_position()
        sensors = read_all_sensors()
        
        # 1. Проверка геозон
        fence_status, fence_data = safety.check_geofence(current_pos)
        if fence_status != 'INSIDE_SAFE_ZONE':
            safety.emergency_procedures(fence_status, fence_data)
            continue
        
        # 2. Мониторинг здоровья систем
        alerts = safety.monitor_system_health(sensors)
        for alert_type, alert_data in alerts:
            safety.emergency_procedures(alert_type, alert_data)
        
        # 3. Проверка связи
        if time.time() - safety.last_heartbeat > safety.COMM_TIMEOUT:
            safety.emergency_procedures('COMM_TIMEOUT', None)
        
        # 4. Продолжение миссии (если нет аварий)
        if not safety.emergency_active:
            continue_mission()
        
        time.sleep(0.1)