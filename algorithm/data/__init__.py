__all__ = ["ObstacleDataManager", "load_obstacles_from_json"]


def __getattr__(name):
    if name == "ObstacleDataManager":
        from .data_manager import ObstacleDataManager

        return ObstacleDataManager
    if name == "load_obstacles_from_json":
        from .obstacle_loader import load_obstacles_from_json

        return load_obstacles_from_json
    raise AttributeError(name)
