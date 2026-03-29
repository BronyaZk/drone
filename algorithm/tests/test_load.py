from locust import HttpUser, between, task


class DroneDetectionUser(HttpUser):
    wait_time = between(0.1, 0.5)

    @task
    def detect_safe_route(self):
        self.client.post(
            "/api/v1/detect",
            json={
                "waypoints": [
                    {"lon": 117.05, "lat": 36.75, "altitude_m": 500.0},
                    {"lon": 117.06, "lat": 36.76, "altitude_m": 500.0},
                ]
            },
        )

    @task(2)
    def detect_complex_route(self):
        waypoints = []
        for i in range(25):
            waypoints.append({"lon": 117.05 + i * 0.001, "lat": 36.75 + (i % 5) * 0.0005, "altitude_m": 150.0})
        self.client.post("/api/v1/detect", json={"waypoints": waypoints})

    @task
    def health_check(self):
        self.client.get("/health")
