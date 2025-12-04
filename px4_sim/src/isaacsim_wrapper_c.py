import asyncio
from mavsdk import System
from mavsdk.action import OrbitYawBehavior


class IsaacSimWrapper_c:
    def __init__(self, server_port=50040):
        self.drone = System(port=server_port)

    async def connect(self, port=14550):
        await self.drone.connect(system_address="udpin://0.0.0.0:" + str(port))
        print("waiting for drone connect...")

        async for state in self.drone.core.connection_state():
            if state.is_connected:
                print("drone connected")
                break

        async for health in self.drone.telemetry.health():
            if health.is_global_position_ok and health.is_home_position_ok:
                print("-- global position is good enough to fly...")
                break

        async for home in self.drone.telemetry.home():
            self.absolute_altitude = home.absolute_altitude_m
            self.absolute_latitude = home.latitude_deg
            self.absolute_longitude = home.longitude_deg
            break

    def arm(self):
        asyncio.get_event_loop().run_until_complete(self.drone.action.arm())

    def takeoff(self):
        self.arm()
        asyncio.get_event_loop().run_until_complete(self.drone.action.takeoff())

    def land(self):
        asyncio.get_event_loop().run_until_complete(self.drone.action.land())

    def back(self):
        asyncio.get_event_loop().run_until_complete(self.drone.action.return_to_launch())

    def fly_to(self, x, y, z):
        asyncio.get_event_loop().run_until_complete(
            self.drone.action.goto_location(x, y, z, 0)
        )

    def get_drone_position(self):
        position = asyncio.get_event_loop().run_until_complete(
            self.drone.telemetry.position().__aiter__().__anext__()
        )
        return [position.latitude_deg, position.longitude_deg, position.absolute_altitude_m]

    def wait(self, second=5):
        asyncio.get_event_loop().run_until_complete(asyncio.sleep(second))

    def hold(self):
        asyncio.get_event_loop().run_until_complete(self.drone.action.hold())


# --------------------------------------------------------
# 🚁 Formation Controller with Async Parallel Movement
# --------------------------------------------------------
class FormationController:
    def __init__(self, drones):
        self.drones = drones
        self.lat_degree_per_meter = 0.00001141
        self.lon_degree_per_meter = 0.00000899

    async def _fly_formation_async(self, positions):
        tasks = []
        for i, drone in enumerate(self.drones):
            tasks.append(
                drone.drone.action.goto_location(
                    positions[i][0], positions[i][1], positions[i][2], 0
                )
            )
        await asyncio.gather(*tasks)

    # -------------------------------
    # 三角形编队
    # -------------------------------
    def triangle_formation(self, leader_index=0, side_length=2.0, altitude_offset=0.0):
        leader_pos = self.drones[leader_index].get_drone_position()
        leader_lat, leader_lon, leader_alt = leader_pos

        positions = [
            [leader_lat, leader_lon, leader_alt],
            [
                leader_lat - side_length * self.lat_degree_per_meter,
                leader_lon - (side_length / 2) * self.lon_degree_per_meter,
                leader_alt + altitude_offset,
            ],
            [
                leader_lat - side_length * self.lat_degree_per_meter,
                leader_lon + (side_length / 2) * self.lon_degree_per_meter,
                leader_alt + altitude_offset,
            ],
        ]
        asyncio.get_event_loop().run_until_complete(self._fly_formation_async(positions))

    # -------------------------------
    # 竖形编队
    # -------------------------------
    def vertical_formation(self, leader_index=0, vertical_spacing=1.0):
        leader_pos = self.drones[leader_index].get_drone_position()
        leader_lat, leader_lon, leader_alt = leader_pos

        positions = []
        for i in range(len(self.drones)):
            altitude = leader_alt + (i - leader_index) * vertical_spacing
            positions.append([leader_lat, leader_lon, altitude])

        asyncio.get_event_loop().run_until_complete(self._fly_formation_async(positions))

    # -------------------------------
    # 水平编队
    # -------------------------------
    def horizontal_line_formation(self, leader_index=0, horizontal_spacing=2.0):
        leader_pos = self.drones[leader_index].get_drone_position()
        leader_lat, leader_lon, leader_alt = leader_pos

        positions = []
        for i in range(len(self.drones)):
            lat_offset = (i - leader_index) * horizontal_spacing * self.lat_degree_per_meter
            positions.append([leader_lat + lat_offset, leader_lon, leader_alt])

        asyncio.get_event_loop().run_until_complete(self._fly_formation_async(positions))
