"""Serve the responsive robot-control UI and bridge WebSocket commands to ROS 2."""

import asyncio
import json
import math
import signal
import time
import uuid
from pathlib import Path

from aiohttp import web
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Twist
import rclpy
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    QoSProfile,
    ReliabilityPolicy,
)
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import Bool, String


class RosWebBridge(Node):
    """Publish validated browser commands to the existing CommandBridge topics."""

    def __init__(self, event_queue: asyncio.Queue):
        super().__init__("legged_control_web_server")

        self.event_queue = event_queue

        self.declare_parameter("robot_name", "legged_robot")
        self.declare_parameter("server_address", "127.42.37.19")
        self.declare_parameter("server_port", 49371)
        self.declare_parameter("max_linear_x", 0.3)
        self.declare_parameter("max_linear_y", 0.2)
        self.declare_parameter("max_angular_z", 0.2)
        self.declare_parameter("web_watchdog_timeout", 0.5)

        self.robot_name = (
            self.get_parameter("robot_name").get_parameter_value().string_value
        )
        self.server_address = (
            self.get_parameter("server_address").get_parameter_value().string_value
        )
        self.server_port = (
            self.get_parameter("server_port").get_parameter_value().integer_value
        )
        self.max_linear_x = (
            self.get_parameter("max_linear_x").get_parameter_value().double_value
        )
        self.max_linear_y = (
            self.get_parameter("max_linear_y").get_parameter_value().double_value
        )
        self.max_angular_z = (
            self.get_parameter("max_angular_z").get_parameter_value().double_value
        )
        self.web_watchdog_timeout = (
            self.get_parameter("web_watchdog_timeout")
            .get_parameter_value()
            .double_value
        )

        self._validate_parameters()

        self.available_gaits = []
        self.bridge_status = "WAITING_FOR_BRIDGE"

        self.gait_publisher = self.create_publisher(
            String, "/legged_control_gui/gait_command", 10
        )
        self.velocity_publisher = self.create_publisher(
            Twist, "/legged_control_gui/velocity_command", 10
        )
        self.stop_publisher = self.create_publisher(
            Bool, "/legged_control_gui/stop", 10
        )

        latched_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )

        self.create_subscription(
            String,
            "/legged_control_gui/status",
            self._status_callback,
            latched_qos,
        )
        self.create_subscription(
            String,
            "/legged_control_gui/available_gaits",
            self._gaits_callback,
            latched_qos,
        )

    def _validate_parameters(self):
        if not self.robot_name:
            raise ValueError("robot_name must not be empty")

        if not 1 <= self.server_port <= 65535:
            raise ValueError("server_port must be between 1 and 65535")

        limits = (
            self.max_linear_x,
            self.max_linear_y,
            self.max_angular_z,
            self.web_watchdog_timeout,
        )

        if any(not math.isfinite(value) or value <= 0.0 for value in limits):
            raise ValueError("velocity limits and watchdog timeout must be positive")

    def configuration(self):
        return {
            "type": "configuration",
            "robot_name": self.robot_name,
            "available_gaits": self.available_gaits,
            "limits": {
                "linear_x": self.max_linear_x,
                "linear_y": self.max_linear_y,
                "angular_z": self.max_angular_z,
            },
            "bridge_status": self.bridge_status,
            "command_rate": 20.0,
        }

    def _queue_event(self, event):
        try:
            self.event_queue.put_nowait(event)
        except asyncio.QueueFull:
            self.get_logger().warning("Web event queue is full")

    def _status_callback(self, message: String):
        self.bridge_status = message.data
        self._queue_event(
            {
                "type": "status",
                "value": message.data,
            }
        )

    def _gaits_callback(self, message: String):
        self.available_gaits = [
            name.strip()
            for name in message.data.split(",")
            if name.strip()
        ]

        self._queue_event(
            {
                "type": "gaits",
                "values": self.available_gaits,
            }
        )

    def publish_enable(self):
        message = Bool()
        message.data = False
        self.stop_publisher.publish(message)

    def publish_stop(self):
        stop_message = Bool()
        stop_message.data = True
        self.stop_publisher.publish(stop_message)

        self.publish_velocity(0.0, 0.0, 0.0)

    def publish_gait(self, gait_name: str):
        message = String()
        message.data = gait_name
        self.gait_publisher.publish(message)

    def publish_velocity(self, linear_x, linear_y, angular_z):
        values = (linear_x, linear_y, angular_z)

        if any(not math.isfinite(value) for value in values):
            raise ValueError("Velocity contains NaN or Inf")

        message = Twist()
        message.linear.x = max(
            -self.max_linear_x,
            min(self.max_linear_x, linear_x),
        )
        message.linear.y = max(
            -self.max_linear_y,
            min(self.max_linear_y, linear_y),
        )
        message.angular.z = max(
            -self.max_angular_z,
            min(self.max_angular_z, angular_z)
        )

        self.velocity_publisher.publish(message)


class ControlWebServer:
    """Own the WebSocket control lease and enforce browser-side safety."""

    def __init__(self, ros_node: RosWebBridge, event_queue: asyncio.Queue):
        self.ros_node = ros_node
        self.event_queue = event_queue

        self.clients = {}
        self.controller = None
        self.last_control_message = 0.0

        package_share = Path(
            get_package_share_directory("legged_control_gui")
        )
        self.web_root = package_share / "web"

        self.application = web.Application()
        self.application.router.add_get("/", self.index_handler)
        self.application.router.add_get("/api/config", self.config_handler)
        self.application.router.add_get("/ws", self.websocket_handler)
        self.application.router.add_static(
            "/static/",
            path=str(self.web_root),
            show_index=False,
            # colcon --symlink-install exposes these assets as symlinks.
            follow_symlinks=True,
        )

    async def index_handler(self, _request):
        return web.FileResponse(self.web_root / "index.html")

    async def config_handler(self, _request):
        return web.json_response(self.ros_node.configuration())

    async def send_json(self, socket, message):
        if not socket.closed:
            await socket.send_str(json.dumps(message))

    async def broadcast(self, message):
        disconnected = []

        for socket in list(self.clients):
            try:
                await self.send_json(socket, message)
            except (ConnectionError, RuntimeError):
                disconnected.append(socket)

        for socket in disconnected:
            await self.remove_client(socket)

    async def broadcast_loop(self):
        while rclpy.ok():
            event = await self.event_queue.get()
            await self.broadcast(event)

    async def ros_spin_loop(self):
        while rclpy.ok():
            rclpy.spin_once(self.ros_node, timeout_sec=0.0)
            await asyncio.sleep(0.005)

    async def safety_loop(self):
        while rclpy.ok():
            if self.controller is not None:
                command_age = time.monotonic() - self.last_control_message

                if command_age > self.ros_node.web_watchdog_timeout:
                    await self.emergency_stop("WEB_HEARTBEAT_TIMEOUT")

            await asyncio.sleep(0.05)

    async def emergency_stop(self, reason):
        self.ros_node.publish_stop()
        self.controller = None
        self.last_control_message = 0.0

        await self.broadcast(
            {
                "type": "control_state",
                "state": "stopped",
                "reason": reason,
            }
        )

    async def remove_client(self, socket):
        self.clients.pop(socket, None)

        if self.controller is socket:
            await self.emergency_stop("CONTROLLER_DISCONNECTED")

    async def process_message(self, socket, data):
        message_type = data.get("type", "")

        if message_type == "enable":
            if self.controller is not None and self.controller is not socket:
                await self.send_json(
                    socket,
                    {
                        "type": "error",
                        "message": "Another client currently owns control",
                    },
                )
                return

            self.controller = socket
            self.last_control_message = time.monotonic()
            self.ros_node.publish_enable()

            await self.send_json(
                socket,
                {
                    "type": "control_state",
                    "state": "enabled",
                },
            )
            return

        if message_type == "stop":
            await self.emergency_stop("USER_STOP")
            return

        if message_type == "gait":
            gait_name = str(data.get("name", "")).strip().lower()

            if gait_name == "stance":
                self.ros_node.publish_gait(gait_name)
                return

            if self.controller is not socket:
                raise PermissionError("Enable control before selecting this gait")

            if gait_name not in self.ros_node.available_gaits:
                raise ValueError(f"Unknown gait: {gait_name}")

            self.ros_node.publish_gait(gait_name)
            return

        if message_type == "velocity":
            if self.controller is not socket:
                raise PermissionError("This client does not own control")

            linear_x = float(data.get("linear_x", 0.0))
            linear_y = float(data.get("linear_y", 0.0))
            angular_z = float(data.get("angular_z", 0.0))

            self.ros_node.publish_velocity(
                linear_x,
                linear_y,
                angular_z,
            )
            self.last_control_message = time.monotonic()
            return

        raise ValueError(f"Unsupported message type: {message_type}")

    async def websocket_handler(self, request):
        socket = web.WebSocketResponse(
            heartbeat=10.0,
            receive_timeout=30.0,
        )
        await socket.prepare(request)

        client_id = str(uuid.uuid4())
        self.clients[socket] = client_id

        await self.send_json(
            socket,
            {
                **self.ros_node.configuration(),
                "client_id": client_id,
            },
        )

        try:
            async for message in socket:
                if message.type == web.WSMsgType.TEXT:
                    try:
                        data = json.loads(message.data)

                        if not isinstance(data, dict):
                            raise ValueError("Message must be a JSON object")

                        await self.process_message(socket, data)

                    except (
                        ValueError,
                        TypeError,
                        PermissionError,
                        json.JSONDecodeError,
                    ) as error:
                        await self.send_json(
                            socket,
                            {
                                "type": "error",
                                "message": str(error),
                            },
                        )

                elif message.type == web.WSMsgType.ERROR:
                    break
        finally:
            await self.remove_client(socket)

        return socket


async def run_server():
    event_queue = asyncio.Queue(maxsize=100)
    ros_node = RosWebBridge(event_queue)
    server = ControlWebServer(ros_node, event_queue)

    runner = web.AppRunner(server.application)
    await runner.setup()

    site = web.TCPSite(
        runner,
        ros_node.server_address,
        ros_node.server_port,
    )
    await site.start()

    ros_node.get_logger().info(
        f"Web control UI: http://{ros_node.server_address}:"
        f"{ros_node.server_port}"
    )

    tasks = [
        asyncio.create_task(server.ros_spin_loop()),
        asyncio.create_task(server.broadcast_loop()),
        asyncio.create_task(server.safety_loop()),
    ]

    ros_node.publish_stop()

    shutdown_requested = asyncio.Event()
    event_loop = asyncio.get_running_loop()
    event_loop.add_signal_handler(signal.SIGINT, shutdown_requested.set)
    event_loop.add_signal_handler(signal.SIGTERM, shutdown_requested.set)

    try:
        await shutdown_requested.wait()
    finally:
        ros_node.publish_stop()

        for task in tasks:
            task.cancel()

        await asyncio.gather(*tasks, return_exceptions=True)
        await runner.cleanup()
        ros_node.destroy_node()


def main(args=None):
    # asyncio owns SIGINT/SIGTERM so cleanup can publish Stop before the ROS
    # context is shut down.
    rclpy.init(
        args=args,
        signal_handler_options=SignalHandlerOptions.NO,
    )

    try:
        asyncio.run(run_server())
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
