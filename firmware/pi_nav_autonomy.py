# pi_nav_autonomy.py - PID Course Control
import math

class PIDController:
    def __init__(self, kp=2.0, ki=0.1, kd=0.5):
        self.kp = kp  # Пропорциональный коэффициент
        self.ki = ki  # Интегральный коэффициент
        self.kd = kd  # Дифференциальный коэффициент
        self.prev_error = 0
        self.integral = 0
        
    def calculate(self, target_heading, current_heading):
        """
        target_heading: целевой курс (0-360°)
        current_heading: текущий курс от компаса (0-360°)
        """
        # Вычисление ошибки (с учётом цикличности 360°)
        error = target_heading - current_heading
        if error > 180:
            error -= 360
        elif error < -180:
            error += 360
            
        # PID расчёт
        self.integral += error
        derivative = error - self.prev_error
        
        output = (self.kp * error) + \
                 (self.ki * self.integral) + \
                 (self.kd * derivative)
        
        self.prev_error = error
        
        # Ограничение выхода (-100 до +100)
        return max(-100, min(100, output))

# Использование в главном цикле
pid = PIDController(kp=2.5, ki=0.05, kd=0.8)

def steer_to_target(target_lat, target_lon, current_gps, current_heading):
    """
    Автоматический разворот к целевой точке
    """
    # Вычисление желаемого курса
    dx = target_lon - current_gps.lon
    dy = target_lat - current_gps.lat
    desired_heading = math.degrees(math.atan2(dx, dy))
    if desired_heading < 0:
        desired_heading += 360
    
    # PID регулирование
    steering = pid.calculate(desired_heading, current_heading)
    
    # Преобразование в команды моторам
    base_thrust = 1500  # Нейтральная скорость
    left_motor = int(base_thrust + steering * 5)
    right_motor = int(base_thrust - steering * 5)
    
    # Ограничение диапазона PWM (1000-2000)
    left_motor = max(1000, min(2000, left_motor))
    right_motor = max(1000, min(2000, right_motor))
    
    return left_motor, right_motor