"""Mission node: finite state machine tying perception, mapping and planning together.

States
  EXPLORE  follow the right wall, record junction waypoints, look for the goal
  APPROACH goal seen: centre it in the camera image and drive up to it
  PLAN     at the goal: connect waypoints on the SLAM map and run A* back to the start
  EXECUTE  drive waypoint to waypoint along the A* path (shortest route home)
  DONE     stop

Subscribes: /scan (LaserScan), /odom (Odometry), /map (OccupancyGrid from Cartographer),
            /camera/image_raw (Image)
Publishes:  /cmd_vel (Twist)
"""
import math

import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import Twist
from nav_msgs.msg import OccupancyGrid as OccupancyGridMsg
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import Image, LaserScan

from .goal_detector import detect_goal
from .junction_detector import is_junction
from .topo_graph import OccupancyGrid, TopoGraph
from .wall_follower import PDWallFollower, sector_min


def yaw_from_quaternion(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class MissionNode(Node):
    def __init__(self):
        super().__init__("maze_mission")
        self.declare_parameter("goal_area_ratio", 0.15)
        self.goal_area_ratio = self.get_parameter("goal_area_ratio").value

        self.state = "EXPLORE"
        self.follower = PDWallFollower()
        self.graph = TopoGraph()
        self.grid = None
        self.scan = None
        self.pose = None  # (x, y, yaw)
        self.goal = None
        self.path, self.path_idx = [], 0
        self.start_node = None
        self.bridge = CvBridge()

        self.create_subscription(LaserScan, "/scan", self.on_scan, 10)
        self.create_subscription(Odometry, "/odom", self.on_odom, 10)
        self.create_subscription(OccupancyGridMsg, "/map", self.on_map, 1)
        self.create_subscription(Image, "/camera/image_raw", self.on_image, 5)
        self.cmd_pub = self.create_publisher(Twist, "/cmd_vel", 10)
        self.dt = 0.1
        self.create_timer(self.dt, self.step)

    # ---------- callbacks ----------
    def on_scan(self, msg):
        self.scan = msg

    def on_odom(self, msg):
        p = msg.pose.pose
        self.pose = (p.position.x, p.position.y, yaw_from_quaternion(p.orientation))
        if self.start_node is None:
            self.start_node = self.graph.add_node(self.pose[0], self.pose[1])

    def on_map(self, msg):
        info = msg.info
        self.grid = OccupancyGrid(list(msg.data), info.width, info.height, info.resolution,
                                  info.origin.position.x, info.origin.position.y)

    def on_image(self, msg):
        self.goal = detect_goal(self.bridge.imgmsg_to_cv2(msg, "bgr8"))

    # ---------- state machine ----------
    def step(self):
        if self.scan is None or self.pose is None:
            return
        handler = getattr(self, "state_" + self.state.lower())
        linear, angular = handler()
        cmd = Twist()
        cmd.linear.x, cmd.angular.z = float(linear), float(angular)
        self.cmd_pub.publish(cmd)

    def state_explore(self):
        s = self.scan
        if is_junction(s.ranges, s.angle_min, s.angle_increment):
            self.graph.add_node(self.pose[0], self.pose[1])
        if self.goal is not None:
            self.state = "APPROACH"
            return 0.0, 0.0
        front = sector_min(s.ranges, s.angle_min, s.angle_increment, 0, 30)
        right = sector_min(s.ranges, s.angle_min, s.angle_increment, -90, 30)
        return self.follower.compute(front, right, self.dt)

    def state_plan(self):
        if self.grid is None:
            return 0.0, 0.0  # wait for the first SLAM map
        goal_node = self.graph.add_node(self.pose[0], self.pose[1])
        self.graph.rebuild_edges(self.grid)
        t0 = self.get_clock().now()
        path = self.graph.astar(goal_node, self.start_node)
        ms = (self.get_clock().now() - t0).nanoseconds / 1e6
        self.get_logger().info(f"A* on {len(self.graph.nodes)} nodes took {ms:.2f} ms: {path}")
        if path is None:
            self.get_logger().warn("No path on graph, exploring further")
            self.state = "EXPLORE"
            return 0.0, 0.0
        self.path, self.path_idx = path, 1
        self.state = "EXECUTE"
        return 0.0, 0.0

    def state_execute(self):
        if self.path_idx >= len(self.path):
            self.get_logger().info("Back at the start")
            self.state = "DONE"
            return 0.0, 0.0
        tx, ty = self.graph.nodes[self.path[self.path_idx]]
        x, y, yaw = self.pose
        dist = math.hypot(tx - x, ty - y)
        if dist < 0.15:
            self.path_idx += 1
            return 0.0, 0.0
        heading_err = math.atan2(math.sin(math.atan2(ty - y, tx - x) - yaw),
                                 math.cos(math.atan2(ty - y, tx - x) - yaw))
        return (0.15 if abs(heading_err) < 0.4 else 0.0), 1.5 * heading_err

    def state_approach(self):
        if self.goal is None:
            return 0.0, 0.3  # search by rotating
        if self.goal["area_ratio"] >= self.goal_area_ratio:
            self.get_logger().info("Goal reached, planning the way back")
            self.state = "PLAN"
            return 0.0, 0.0
        return 0.12, -0.8 * self.goal["offset"]

    def state_done(self):
        return 0.0, 0.0


def main():
    rclpy.init()
    node = MissionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.cmd_pub.publish(Twist())
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
