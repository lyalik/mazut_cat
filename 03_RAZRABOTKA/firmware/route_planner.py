# route_planner.py

import numpy as np
from scipy.spatial import ConvexHull

class MissionPlanner:
    def __init__(self, home_lat, home_lon):
        self.home = (home_lat, home_lon)
        self.current_mission = None
        self.waypoints = []
        
    def create_collection_zone(self, polygon_coords, swath_width=0.3, overlap=0.15):
        """
        polygon_coords: [(lat1, lon1), (lat2, lon2), ...] - границы зоны сбора
        swath_width: ширина прохода (м)
        overlap: перекрытие (0.15 = 15%)
        
        Возвращает: список waypoints для паттерна "газон"
        """
        # Преобразование в локальные координаты (м)
        local_coords = self.latlon_to_meters(polygon_coords)
        
        # Нахождение главной оси (самая длинная сторона)
        hull = ConvexHull(local_coords)
        hull_points = local_coords[hull.vertices]
        
        # Вычисление угла поворота
        angle = self.calculate_main_axis_angle(hull_points)
        
        # Поворот полигона для выравнивания
        rotated_coords = self.rotate_polygon(local_coords, -angle)
        
        # Генерация параллельных линий
        min_y = min(p[1] for p in rotated_coords)
        max_y = max(p[1] for p in rotated_coords)
        min_x = min(p[0] for p in rotated_coords)
        max_x = max(p[0] for p in rotated_coords)
        
        effective_swath = swath_width * (1 - overlap)
        
        waypoints_local = []
        y = min_y
        direction = 1  # 1 = слева направо, -1 = справа налево
        
        while y <= max_y:
            if direction == 1:
                waypoints_local.append((min_x, y))
                waypoints_local.append((max_x, y))
            else:
                waypoints_local.append((max_x, y))
                waypoints_local.append((min_x, y))
            
            y += effective_swath
            direction *= -1
        
        # Обратный поворот и преобразование в GPS
        waypoints_global = self.rotate_polygon(waypoints_local, angle)
        waypoints_gps = self.meters_to_latlon(waypoints_global)
        
        return waypoints_gps
    
    def create_route_to_dock(self, current_pos, dock_pos, obstacles=[]):
        """
        Построение маршрута к пирсу с обходом препятствий
        A* алгоритм
        """
        # Создание сетки
        grid = self.create_navigation_grid(current_pos, dock_pos, resolution=5)  # 5м ячейки
        
        # Добавление препятствий (камни, мель, запретные зоны)
        for obs in obstacles:
            self.mark_obstacle_on_grid(grid, obs)
        
        # A* поиск пути
        path = self.a_star_search(grid, current_pos, dock_pos)
        
        # Сглаживание пути (сплайны)
        smooth_path = self.smooth_path(path)
        
        return smooth_path
    
    def a_star_search(self, grid, start, goal):
        """
        Реализация A* алгоритма
        """
        from heapq import heappush, heappop
        
        open_set = []
        heappush(open_set, (0, start))
        
        came_from = {}
        g_score = {start: 0}
        f_score = {start: self.heuristic(start, goal)}
        
        while open_set:
            current = heappop(open_set)[1]
            
            if current == goal:
                return self.reconstruct_path(came_from, current)
            
            for neighbor in self.get_neighbors(grid, current):
                tentative_g = g_score[current] + self.distance(current, neighbor)
                
                if neighbor not in g_score or tentative_g < g_score[neighbor]:
                    came_from[neighbor] = current
                    g_score[neighbor] = tentative_g
                    f_score[neighbor] = tentative_g + self.heuristic(neighbor, goal)
                    heappush(open_set, (f_score[neighbor], neighbor))
        
        return None  # Путь не найден
    
    def avoid_dynamic_obstacles(self, current_path, dynamic_obs):
        """
        Коррекция маршрута при обнаружении движущихся препятствий
        (другие суда, люди)
        """
        for obs in dynamic_obs:
            obs_pos = obs['position']
            obs_velocity = obs['velocity']
            obs_heading = obs['heading']
            
            # Предсказание позиции через 30 сек
            future_pos = self.predict_position(obs_pos, obs_velocity, obs_heading, 30)
            
            # Проверка пересечения с текущим путём
            if self.path_intersects(current_path, future_pos, safety_radius=10):
                # Перепланирование
                new_path = self.replan_avoiding(current_path, future_pos)
                return new_path
        
        return current_path

# Использование
planner = MissionPlanner(home_lat=44.1, home_lon=39.09)

# Зона сбора (полигон)
collection_zone = [
    (44.101, 39.001),
    (44.101, 39.005),
    (44.097, 39.005),
    (44.097, 39.001)
]

# Генерация маршрута
waypoints = planner.create_collection_zone(collection_zone, swath_width=0.3, overlap=0.15)
print(f"Сгенерировано {len(waypoints)} точек маршрута")

# Маршрут к пирсу
dock_pos = (44.095, 39.010)
obstacles = [
    {'type': 'rocks', 'center': (44.099, 39.003), 'radius': 15},
    {'type': 'shallow', 'center': (44.098, 39.004), 'radius': 20}
]

route_to_dock = planner.create_route_to_dock(
    current_pos=(44.100, 39.002),
    dock_pos=dock_pos,
    obstacles=obstacles
)