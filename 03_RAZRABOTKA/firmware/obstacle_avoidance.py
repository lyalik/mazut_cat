# obstacle_avoidance.py

class ObstacleAvoidance:
    def __init__(self):
        # Пороговые значения
        self.URGENCY_STOP_DIST = 2.0    # м - экстренная остановка
        self.SLOW_DOWN_DIST = 5.0        # м - замедление
        self.AVOIDANCE_DIST = 8.0        # м - начало объезда
        
        # Состояния
        self.obstacle_detected = False
        self.avoidance_direction = None  # 'left' или 'right'
        
    def check_ultrasonic_sensors(self, us_readings):
        """
        us_readings: dict {'front_left': 3.2, 'front_right': 5.1, ...}
        Возвращает: (action, distance, direction)
        """
        min_dist = min(us_readings.values())
        
        if min_dist < self.URGENCY_STOP_DIST:
            return ('EMERGENCY_STOP', min_dist, None)
            
        elif min_dist < self.SLOW_DOWN_DIST:
            # Определяем с какой стороны препятствие
            if us_readings['front_left'] < us_readings['front_right']:
                return ('TURN_RIGHT', min_dist, 'right')
            else:
                return ('TURN_LEFT', min_dist, 'left')
                
        elif min_dist < self.AVOIDANCE_DIST:
            return ('SLOW_DOWN', min_dist, None)
            
        return ('CONTINUE', min_dist, None)
    
    def detect_people_camera(self, camera_frame):
        """
        ИИ-распознавание людей и судов через камеру
        YOLOv8 модель: 'yolov8n.pt' или кастомная 'marine_objects.pt'
        """
        from ultralytics import YOLO
        model = YOLO('marine_objects.pt')  # person, boat, buoy, swimmer
        
        results = model(camera_frame, conf=0.5)
        
        for result in results:
            boxes = result.boxes
            for box in boxes:
                cls = int(box.cls[0])
                confidence = float(box.conf[0])
                
                # Классы: 0=person, 1=boat, 2=buoy, 3=swimmer
                if cls in [0, 1, 3]:  # Люди и суда
                    return ('PEOPLE_DETECTED', confidence, cls)
                    
        return ('CLEAR', 0, None)
    
    def check_depth_sonar(self, depth_meters):
        """
        Проверка глубины для избежания мели
        """
        SAFE_DEPTH = 1.0      # м - безопасная глубина
        MIN_DEPTH = 0.6       # м - минимальная глубина
        
        if depth_meters < MIN_DEPTH:
            return ('SHALLOW_WATER_STOP', depth_meters)
        elif depth_meters < SAFE_DEPTH:
            return ('SHALLOW_WATER_WARNING', depth_meters)
        return ('DEPTH_OK', depth_meters)

# Интеграция в главный цикл
avoidance = ObstacleAvoidance()

def navigation_loop():
    while True:
        # Чтение всех сенсоров
        us_readings = read_ultrasonic_sensors()  # 4 датчика
        depth = read_depth_sonar()
        camera_frame = capture_camera_frame()
        
        # Проверка препятствий
        us_action, us_dist, us_dir = avoidance.check_ultrasonic_sensors(us_readings)
        depth_status, depth_val = avoidance.check_depth_sonar(depth)
        cam_status, cam_conf, cam_cls = avoidance.detect_people_camera(camera_frame)
        
        # Приоритет безопасности
        if us_action == 'EMERGENCY_STOP' or depth_status == 'SHALLOW_WATER_STOP':
            emergency_stop()
            send_alert(f"АВАРИЙНАЯ ОСТАНОВКА: {us_action} или {depth_status}")
            continue
            
        elif cam_status == 'PEOPLE_DETECTED':
            # Люди в воде — остановка и ожидание
            slow_stop()
            send_alert(f"ОБНАРУЖЕНЫ ЛЮДИ: класс {cam_cls}, уверенность {cam_conf:.2f}")
            wait_for_clearance()
            continue
            
        elif us_action == 'TURN_LEFT' or us_action == 'TURN_RIGHT':
            # Объезд препятствия
            avoid_obstacle(direction=us_dir, distance=us_dist)
            continue
            
        elif depth_status == 'SHALLOW_WATER_WARNING':
            # Мелководье — разворот
            turn_away_from_shallow()
            continue
            
        # Если чисто — продолжаем миссию
        continue_mission()
        
        time.sleep(0.1)  # 10 Гц