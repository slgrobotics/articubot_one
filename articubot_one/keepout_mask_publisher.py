"""Update a Nav2 keep-in mask from a YAML polygon using Vector Object Server.

Run with the robot's SLAM and localization stack sourced and running:

    ros2 launch articubot_one keepout_mask_publisher.launch.py use_sim_time:=true

The server publishes keepout_filter_mask when the map and coordinates are ready.
"""

from contextlib import suppress
from math import isfinite
from pathlib import Path
from time import monotonic
from uuid import NAMESPACE_URL, uuid5

from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Point, Point32, PointStamped, TransformStamped
from nav2_msgs.msg import CircleObject, PolygonObject
from nav2_msgs.srv import AddShapes
from nav_msgs.msg import OccupancyGrid, Odometry
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from robot_localization.srv import FromLL
from tf2_geometry_msgs import do_transform_point
from tf2_ros import Buffer, TransformException, TransformListener
from unique_identifier_msgs.msg import UUID
import yaml


def shape_id(name):
    return UUID(uuid=list(uuid5(NAMESPACE_URL, f'articubot_one/keepout/{name}').bytes))


def transform_point(point, transform):
    return do_transform_point(PointStamped(point=point), transform).point


class KeepoutMaskPublisher(Node):
    def __init__(self):
        super().__init__('keepout_mask_publisher')
        default_file = (
            Path(get_package_share_directory('articubot_one'))
            / 'robots/dragger/config/keepout_test_patrol_world.yaml'
        )
        path = Path(self.declare_parameter('polygon_file', str(default_file)).value)
        config = yaml.safe_load(path.read_text())
        settings = config.get('keepout_mask_publisher', {})
        self.mode = self.declare_parameter(
            'coordinate_mode', settings.get('coordinate_mode', 'xy')).value
        if self.mode not in ('xy', 'gps'):
            raise ValueError('coordinate_mode must be xy or gps')

        rate = self.declare_parameter(
            'update_rate_hz', float(settings.get('update_rate_hz', 2.0))).value
        if not isfinite(rate) or rate <= 0:
            raise ValueError('update_rate_hz must be finite and positive')

        self.from_ll_frame = self.declare_parameter('from_ll_frame', '').value
        self.map_frame = self.declare_parameter('map_frame', 'map').value
        self.padding = self.declare_parameter('mask_padding_m', 5.0).value
        if not isfinite(self.padding) or self.padding < 1.0:
            raise ValueError('mask_padding_m must be finite and at least 1 m')

        keys = ('x', 'y') if self.mode == 'xy' else ('latitude', 'longitude')
        self.vertices = [
            tuple(float(vertex[key]) for key in keys)
            for vertex in config['keep_in_polygon']['vertices']
        ]
        if len(set(self.vertices)) < 3 or not all(
            isfinite(value) for vertex in self.vertices for value in vertex
        ):
            raise ValueError('keep_in_polygon requires at least three distinct finite vertices')
        if self.mode == 'gps' and any(
            abs(lat) > 90 or abs(lon) > 180 for lat, lon in self.vertices
        ):
            raise ValueError('keep_in_polygon contains an invalid latitude or longitude')

        self.elevation = float(config.get('world_origin', {}).get('elevation_m', 0.0))
        if not isfinite(self.elevation):
            raise ValueError('elevation_m must be finite')

        self.map_bounds = None
        self.gps_frame = None
        self.pending = []
        self.pending_client = None
        self.deadline = 0.0
        self.reported_success = False

        self.get_logger().info(
            f'polygon_file={path}, world={config.get("world")}, coordinate_mode={self.mode}, '
            f'vertex_fields={keys}, vertices={self.vertices}, update_rate_hz={rate}, '
            f'map_frame={self.map_frame}, mask_padding_m={self.padding}, '
            f'from_ll_frame={self.from_ll_frame or "from odometry/gps"}, '
            f'elevation_m={self.elevation}, use_sim_time={self.get_parameter("use_sim_time").value}'
        )

        self.create_subscription(
            OccupancyGrid, 'map', self.on_map,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )
        self.vector_client = self.create_client(AddShapes, 'keepout_vector_object_server/add_shapes')
        if self.mode == 'gps':
            self.geo_client = self.create_client(FromLL, '/fromLL')
            self.tf = Buffer(node=self)
            self.tf_listener = TransformListener(self.tf, self)
            if not self.from_ll_frame:
                self.create_subscription(Odometry, 'odometry/gps', self.on_gps_odometry,
                                         qos_profile_sensor_data)
        self.create_timer(1.0 / rate, self.update)

    def on_map(self, msg):
        if msg.header.frame_id != self.map_frame or not msg.info.width or not msg.info.height:
            self.map_bounds = None
            return
        origin = TransformStamped()
        pose = msg.info.origin
        origin.transform.translation.x = pose.position.x
        origin.transform.translation.y = pose.position.y
        origin.transform.translation.z = pose.position.z
        origin.transform.rotation = pose.orientation
        width = msg.info.width * msg.info.resolution
        height = msg.info.height * msg.info.resolution
        self.map_bounds = [
            transform_point(Point(x=x, y=y), origin)
            for x, y in ((0.0, 0.0), (width, 0.0), (width, height), (0.0, height))
        ]

    def on_gps_odometry(self, msg):
        self.gps_frame = msg.header.frame_id

    def update(self):
        if self.pending:
            if monotonic() >= self.deadline:
                pending, self.pending = self.pending, []
                for future in pending:
                    self.pending_client.remove_pending_request(future)
                    future.cancel()
                self.get_logger().warning('Keepout service request timed out', throttle_duration_sec=5)
            return
        if self.map_bounds is None or not self.vector_client.service_is_ready():
            self.get_logger().info(
                'Waiting for SLAM map and Vector Object Server', throttle_duration_sec=5)
            return
        if self.mode == 'xy':
            self.send_shapes([Point32(x=x, y=y) for x, y in self.vertices])
            return

        source_frame = self.from_ll_frame or self.gps_frame
        if not source_frame or not self.geo_client.service_is_ready():
            self.get_logger().info('Waiting for /fromLL and its output frame', throttle_duration_sec=5)
            return
        requests = []
        for lat, lon in self.vertices:
            request = FromLL.Request()
            request.ll_point.latitude = lat
            request.ll_point.longitude = lon
            request.ll_point.altitude = self.elevation
            requests.append(request)
        self.start_requests(
            self.geo_client, requests, lambda results: self.on_converted(results, source_frame))

    def start_requests(self, client, requests, complete):
        self.pending_client = client
        self.deadline = monotonic() + 3.0
        batch = [client.call_async(request) for request in requests]
        self.pending = batch

        def on_result(_future):
            if self.pending is not batch or not all(future.done() for future in batch):
                return
            self.pending = []
            try:
                complete([future.result() for future in batch])
            except (RuntimeError, TransformException, ValueError) as exc:
                self.get_logger().warning(f'Keepout update failed: {exc}', throttle_duration_sec=5)

        for future in batch:
            future.add_done_callback(on_result)

    def on_converted(self, results, source_frame):
        if not self.from_ll_frame and self.gps_frame != source_frame:
            return
        points = [result.map_point for result in results]
        if source_frame != self.map_frame:
            transform = self.tf.lookup_transform(self.map_frame, source_frame, Time())
            points = [transform_point(point, transform) for point in points]
        if len({(point.x, point.y) for point in points}) < 3 or not all(
            isfinite(point.x) and isfinite(point.y) for point in points
        ):
            raise ValueError('/fromLL returned invalid or collapsed polygon coordinates')
        self.send_shapes([Point32(x=point.x, y=point.y) for point in points])

    def send_shapes(self, points):
        if self.map_bounds is None:
            return
        interior = PolygonObject(uuid=shape_id('interior'), points=points, closed=True, value=-1)
        interior.header.frame_id = self.map_frame
        bounds = self.map_bounds + points
        extent = [
            (min(p.x for p in bounds) - self.padding, min(p.y for p in bounds) - self.padding),
            (max(p.x for p in bounds) + self.padding, max(p.y for p in bounds) + self.padding),
        ]
        # The server sizes its raster to the shapes. Two lethal corner circles
        # extend the lethal background over the map without overlapping the interior.
        corners = []
        for index, (x, y) in enumerate(extent):
            corner = CircleObject(uuid=shape_id(f'extent-{index}'), center=Point32(x=x, y=y),
                                  radius=0.1, fill=True, value=100)
            corner.header.frame_id = self.map_frame
            corners.append(corner)
        request = AddShapes.Request(circles=corners, polygons=[interior])
        self.start_requests(self.vector_client, [request], self.on_rasterized)

    def on_rasterized(self, results):
        if not results[0].success:
            raise RuntimeError('Vector Object Server rejected the polygon')
        if not self.reported_success:
            self.get_logger().info('Vector Object Server accepted the keep-in mask')
            self.reported_success = True


def main():
    rclpy.init()
    node = None
    try:
        node = KeepoutMaskPublisher()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        with suppress(KeyboardInterrupt):
            if node is not None:
                node.destroy_node()
            rclpy.try_shutdown()


if __name__ == '__main__':
    main()
