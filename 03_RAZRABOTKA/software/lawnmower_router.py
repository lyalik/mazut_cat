"""
lawnmower_router.py - Генерация маршрута "газон" (lawnmower pattern)
для автономного сбора мазута MAZUT-CAT
"""

import math


def generate_lawnmower_path(
    bounds,
    track_width=0.3,
    overlap=0.15,
    entry_point=None,
    exit_point=None
):
    """
    Генерация маршрута типа "газон" для зоны сбора мазута.

    Args:
        bounds: list of (lat, lon) - полигон зоны сбора (минимум 4 точки)
        track_width: ширина прохода скиммера, м (default 0.3)
        overlap: перекрытие между проходами, доля (default 0.15)
        entry_point: (lat, lon) точка входа (default - первая вершина)
        exit_point: (lat, lon) точка выхода (default - entry_point)

    Returns:
        list of (lat, lon) - упорядоченный список waypoints
    """
    if len(bounds) < 3:
        raise ValueError("Зона должна содержать минимум 3 точки")

    effective_width = track_width * (1 - overlap)

    # Для простоты: преобразуем в локальную плоскость (equirectangular)
    ref_lat = sum(p[0] for p in bounds) / len(bounds)
    meters_per_deg_lat = 111132.92 - 559.82 * math.cos(2 * math.radians(ref_lat))
    meters_per_deg_lon = 111412.84 * math.cos(math.radians(ref_lat))

    def to_local(p):
        return ((p[1] - bounds[0][1]) * meters_per_deg_lon,
                (p[0] - bounds[0][0]) * meters_per_deg_lat)

    def to_global(xy):
        return (bounds[0][0] + xy[1] / meters_per_deg_lat,
                bounds[0][1] + xy[0] / meters_per_deg_lon)

    # Bounding box в локальных координатах
    local_pts = [to_local(p) for p in bounds]
    xs = [p[0] for p in local_pts]
    ys = [p[1] for p in local_pts]
    x_min, x_max = min(xs), max(xs)
    y_min, y_max = min(ys), max(ys)

    # Генерация параллельных линий по X
    waypoints_local = []
    direction = 1  # 1 = +Y, -1 = -Y
    x = x_min

    while x <= x_max + 1e-6:
        if direction == 1:
            waypoints_local.append((x, y_min))
            waypoints_local.append((x, y_max))
        else:
            waypoints_local.append((x, y_max))
            waypoints_local.append((x, y_min))
        x += effective_width
        direction *= -1

    # Преобразование обратно в глобальные координаты
    waypoints = [to_global(wp) for wp in waypoints_local]

    # Добавление точки входа/выхода
    if entry_point:
        waypoints.insert(0, entry_point)
    if exit_point:
        waypoints.append(exit_point)

    return waypoints


def calculate_mission_stats(waypoints, speed_ms=0.35, collect_speed_ms=0.22):
    """
    Расчёт статистики миссии.
    speed_ms: транзитная скорость (0.35 м/с ≈ 1.26 км/ч)
    collect_speed_ms: скорость сбора (0.22 м/с ≈ 0.8 км/ч)
    """
    total_dist = 0.0
    for i in range(1, len(waypoints)):
        lat1, lon1 = waypoints[i - 1]
        lat2, lon2 = waypoints[i]
        # Грубая оценка расстояния (haversine)
        R = 6371000
        phi1, phi2 = math.radians(lat1), math.radians(lat2)
        dphi = math.radians(lat2 - lat1)
        dlambda = math.radians(lon2 - lon1)
        a = math.sin(dphi / 2) ** 2 + math.cos(phi1) * math.cos(phi2) * math.sin(dlambda / 2) ** 2
        c = 2 * math.atan2(math.sqrt(a), math.sqrt(1 - a))
        total_dist += R * c

    # Считаем что 80% пути - сбор, 20% - транзит между проходами
    collect_dist = total_dist * 0.8
    transit_dist = total_dist * 0.2

    time_collect = collect_dist / collect_speed_ms
    time_transit = transit_dist / speed_ms
    total_time = time_collect + time_transit

    # Производительность 40-80 л/ч, берём среднее 60
    estimated_volume = (total_time / 3600) * 60

    return {
        "total_distance_m": round(total_dist, 1),
        "estimated_time_min": round(total_time / 60, 1),
        "estimated_volume_l": round(estimated_volume, 1),
        "waypoints_count": len(waypoints),
    }


if __name__ == "__main__":
    # Тестовая зона (пример: пляж в Туапсе)
    zone = [
        (44.1050, 39.0010),
        (44.1050, 39.0030),
        (44.1030, 39.0030),
        (44.1030, 39.0010),
    ]

    path = generate_lawnmower_path(zone, track_width=0.3, overlap=0.15)
    stats = calculate_mission_stats(path)

    print(f"Сгенерировано waypoints: {stats['waypoints_count']}")
    print(f"Длина маршрута: {stats['total_distance_m']} м")
    print(f"Время миссии: ~{stats['estimated_time_min']} мин")
    print(f"Ожидаемый сбор: ~{stats['estimated_volume_l']} л")
