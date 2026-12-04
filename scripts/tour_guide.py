#!/usr/bin/env python3
"""Interactive TurtleBot 4 tour manager using Nav2."""

import math
import os
import threading

import yaml
from ament_index_python.packages import get_package_share_directory

import rclpy
from rclpy.signals import SignalHandlerOptions
from action_msgs.msg import GoalStatus
from nav2_msgs.action import NavigateToPose, BackUp, ComputePathToPose
from geometry_msgs.msg import PoseStamped
from irobot_create_msgs.msg import (
    HazardDetection,
    HazardDetectionVector
)
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

# Get robots current location
from tf2_ros import Buffer, TransformListener, TransformException
from rclpy.time import Time
from rclpy.duration import Duration



def load_tour_stops(config_filename="tour_stops.yaml"):
    """Load tour destinations from the selected YAML configuration."""
    package_share = get_package_share_directory("reactive_turtlebot")

    config_path = os.path.join(
        package_share, "config", config_filename
    )

    with open(config_path, "r", encoding="utf-8") as config_file:
        config = yaml.safe_load(config_file)

    if not isinstance(config, dict):
        raise ValueError("Tour configuration must be a YAML mapping.")

    navigation_enabled = config.get("navigation_enabled", False)

    if not isinstance(navigation_enabled, bool):
        raise ValueError(
            "navigation_enabled must be true or false."
        )

    stops = config.get("tour_stops")

    if not isinstance(stops, list) or not stops:
        raise ValueError("Configuration must contain a nonempty tour_stops list.")

    tour_stops = {}

    for stop in stops:
        if not isinstance(stop, dict):
            raise ValueError("Each tour stop must be a mapping.")

        name = stop["name"]

        if not isinstance(name, str) or not name.strip():
            raise ValueError("Each tour stop needs a valid name.")

        if name in tour_stops:
            raise ValueError(f"Duplicate tour stop: {name}")

        coordinates = (stop["x"], stop["y"], stop["yaw"])

        if any(
            isinstance(value, bool)
            or not isinstance(value, (int, float))
            or not math.isfinite(value)
            for value in coordinates
        ):
            raise ValueError(f"Invalid coordinates for {name}")

        tour_stops[name] = tuple(float(value) for value in coordinates)

    return tour_stops, navigation_enabled


# Loaded once at startup.
TOUR_STOPS = None
NAVIGATION_ENABLED = False


class TourGuide(Node):
    def __init__(self):
        super().__init__("tour_guide")
        self.nav_client = ActionClient(
            self, NavigateToPose, "navigate_to_pose"
        )

        # Nav2 backup action client
        self.backup_client = ActionClient(
            self, BackUp, "backup"
        )

        # Nav2 path optimization action client
        self.path_client = ActionClient(
            self, ComputePathToPose, "compute_path_to_pose"
        )

        # Physical TurtleBot 4 bumper detection
        self.hazard_sub = self.create_subscription(
            HazardDetectionVector,
            "/hazard_detection",
            self._hazard_callback,
            qos_profile_sensor_data
        )

        self.lock = threading.Lock()
        self.goal_handle = None
        self.busy = False
        self.cancel_requested = False
        self.full_tour = False
        self.tour_queue = []
        self.last_feedback_distance = None

        # Path optimization
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        # Current destination
        self.current_stop = None

        # Bumper recovery state
        self.recovery_requested = False
        self.recovery_in_progress = False
        self.bump_active = False

        # Backup action tracking
        self.backup_goal_handle = None

        self.get_logger().info("Tour guide ready. Waiting for a command.")

    def show_stops(self):
        print("\nAvailable tour stops:")
        for index, (name, coords) in enumerate(TOUR_STOPS.items(), 1):
            x, y, yaw = coords
            print(f"{index}. {name}: x={x}, y={y}, yaw={yaw}")

    def start_navigation(self, stop_names, full_tour=False):
        if not NAVIGATION_ENABLED:
            self.get_logger().warn(
                "Navigation is disabled in tour_stops.yaml. "
                "Verify the map and tour-stop coordinates before enabling it."
            )
            return

        with self.lock:
            if self.busy:
                print("Navigation is already active.")
                return

            if not stop_names:
                print("No tour stops selected.")
                return

            self.busy = True
            self.cancel_requested = False
            self.full_tour = full_tour
            self.tour_queue = list(stop_names)
            # count how many stops are in the queue
            self.get_logger().info(
                f"Starting tour with {len(self.tour_queue)} destinations: "
                f"{self.tour_queue}"
            )

        self._send_next_goal()

    def _send_next_goal(self):
        with self.lock:
            if self.cancel_requested or not self.tour_queue:
                self._reset_locked()
                return

            stop_name = self.tour_queue.pop(0)
            self.current_stop = stop_name
            # Count remaining stops in queue
            self.get_logger().info(
                f"Next destination: {stop_name}. "
                f"Destinations remaining in queue: {len(self.tour_queue)}"
            )

        if not self.nav_client.wait_for_server(timeout_sec=2.0):
            self.get_logger().error("Nav2 action server is unavailable.")
            self._finish_navigation()
            return

        # Cancellation may have been requested while waiting for Nav2.
        with self.lock:
            if self.cancel_requested:
                self.get_logger().info(
                    "Navigation canceled before goal submission."
                )
                self._reset_locked()
                return

        x, y, yaw = TOUR_STOPS[stop_name]

        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = "map"
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = x
        goal.pose.pose.position.y = y
        goal.pose.pose.orientation.z = math.sin(yaw / 2.0)
        goal.pose.pose.orientation.w = math.cos(yaw / 2.0)

        # Coordinate goal submission with cancellation requests.
        with self.lock:
            if self.cancel_requested:
                self._reset_locked()
                self.get_logger().info(
                    "Navigation canceled before goal submission."
                )
                return

            self.get_logger().info(f"Sending navigation goal: {stop_name}")

            future = self.nav_client.send_goal_async(
                goal, feedback_callback=self._feedback_callback
            )

        # Register the callback outside the lock.
        future.add_done_callback(self._goal_response_callback)


    # Nav2 path opitimization: Calculate the path length to a destination using Nav2's ComputePathToPose action
    def calculate_path_distance(self, path):

        total_distance = 0.0

        for i in range(1, len(path.poses)):

            previous = path.poses[i - 1].pose.position
            current = path.poses[i].pose.position

            distance = math.sqrt(
                (current.x - previous.x) ** 2 +
                (current.y - previous.y) ** 2
            )

            total_distance += distance

        return total_distance

    # Path optimization: Get the robot's current position in the map frame
    def get_robot_position(self):
        try:
            transform = self.tf_buffer.lookup_transform(
                "map",
                "base_link",
                Time(),
                timeout=Duration(seconds=1.0)
            )

            x = transform.transform.translation.x
            y = transform.transform.translation.y

            return x, y

        except TransformException as exc:
            self.get_logger().error(
                f"Could not get robot position: {exc}"
            )
            return None


    # Optimize list of tour stops
    def optimize_tour(self, stop_names, start_position):

        current_x, current_y = start_position

        remaining_stops = list(stop_names)
        optimized_stops = []

        while remaining_stops:

            closest_stop = None
            shortest_distance = float('inf')

            for stop_name in remaining_stops:

                x, y, yaw = TOUR_STOPS[stop_name]

                distance = math.sqrt(
                    (x - current_x) ** 2 +
                    (y - current_y) ** 2
                )

                if distance < shortest_distance:
                    shortest_distance = distance
                    closest_stop = stop_name

            optimized_stops.append(closest_stop)

            current_x, current_y, yaw = TOUR_STOPS[closest_stop]

            remaining_stops.remove(closest_stop)

        return optimized_stops


        # add path nav2 method
        # Get the robot's current pose in the map frame.
    def get_robot_pose(self):
        try:
            transform = self.tf_buffer.lookup_transform(
                    "map",
                    "base_link",
                    Time(),
                    timeout=Duration(seconds=2.0)
                )

            pose = PoseStamped()
            pose.header.frame_id = "map"
            pose.header.stamp = self.get_clock().now().to_msg()

            pose.pose.position.x = transform.transform.translation.x
            pose.pose.position.y = transform.transform.translation.y
            pose.pose.position.z = transform.transform.translation.z
            pose.pose.orientation = transform.transform.rotation

            return pose

        except TransformException as exc:
            self.get_logger().error(
                f"Could not get robot pose: {exc}"
            )
            return None




    # Make a map-frame pose for a named tour destination.
    def make_stop_pose(self, stop_name):
        x, y, yaw = TOUR_STOPS[stop_name]

        pose = PoseStamped()
        pose.header.frame_id = "map"
        pose.header.stamp = self.get_clock().now().to_msg()

        pose.pose.position.x = x
        pose.pose.position.y = y

        pose.pose.orientation.z = math.sin(yaw / 2.0)
        pose.pose.orientation.w = math.cos(yaw / 2.0)

        return pose



    # Wait for an asynchronous ROS action future.
    def wait_for_action_future(self, future, timeout_sec):
        finished = threading.Event()

        future.add_done_callback(
            lambda completed_future: finished.set()
        )

        if not finished.wait(timeout_sec):
            raise TimeoutError(
                f"Timed out waiting {timeout_sec} seconds for Nav2 planner."
            )

        return future.result()



    # Calculate the length of a path returned by Nav2.
    def calculate_path_distance(self, path):
        total_distance = 0.0

        for index in range(1, len(path.poses)):
            previous = path.poses[index - 1].pose.position
            current = path.poses[index].pose.position

            total_distance += math.sqrt(
                (current.x - previous.x) ** 2 +
                (current.y - previous.y) ** 2
        )

        return total_distance


    # Ask Nav2 to plan from a supplied start pose to one destination.
    def get_nav2_path_distance(self, start_pose, stop_name):

        if not self.path_client.wait_for_server(timeout_sec=5.0):
            raise RuntimeError(
                "Nav2 ComputePathToPose action server is unavailable."
            )

        goal = ComputePathToPose.Goal()

        goal.start = start_pose
        goal.start.header.frame_id = "map"
        goal.start.header.stamp = self.get_clock().now().to_msg()

        goal.use_start = True

        goal.goal = self.make_stop_pose(stop_name)

        goal.planner_id = ""

        goal_future = self.path_client.send_goal_async(goal)

        goal_handle = self.wait_for_action_future(
            goal_future, 15.0
        )

        if not goal_handle.accepted:
            raise RuntimeError(
                f"Nav2 rejected the path request for {stop_name}."
            )

        result_future = goal_handle.get_result_async()

        wrapped_result = self.wait_for_action_future(
            result_future, 30.0
        )

        if wrapped_result.status != GoalStatus.STATUS_SUCCEEDED:
            raise RuntimeError(
                f"Nav2 could not calculate a path to {stop_name}; "
                f"action status was {wrapped_result.status}."
            )

        path = wrapped_result.result.path

        if not path.poses:
            raise RuntimeError(
                f"Nav2 returned an empty path to {stop_name}."
            )

        return self.calculate_path_distance(path)



    # Optimize tour order using Nav2's planned path lengths.
    def optimize_tour_nav2(self, stop_names, start_pose):

        remaining_stops = list(stop_names)
        optimized_stops = []

        current_pose = start_pose

        while remaining_stops:

            shortest_stop = None
            shortest_distance = float("inf")

            for stop_name in remaining_stops:

                try:
                    distance = self.get_nav2_path_distance(
                        current_pose,
                        stop_name
                    )

                    self.get_logger().info(
                        f"Nav2 path to {stop_name}: {distance:.2f} m"
                    )

                    if distance < shortest_distance:
                        shortest_distance = distance
                        shortest_stop = stop_name

                except (RuntimeError, TimeoutError) as exc:
                    self.get_logger().warn(
                        f"Skipping {stop_name} for this selection: {exc}"
                    )

            if shortest_stop is None:
                raise RuntimeError(
                    "Nav2 could not find a valid path to any remaining "
                    "tour destination. The optimized tour was not started."
                )

            optimized_stops.append(shortest_stop)
            remaining_stops.remove(shortest_stop)

            current_pose = self.make_stop_pose(shortest_stop)

            self.get_logger().info(
                f"Selected next stop: {shortest_stop} "
                f"(planned path: {shortest_distance:.2f} m)"
            )

        return optimized_stops



    

    def _hazard_callback(self, msg):
        bump_detected = any(
        detection.type == HazardDetection.BUMP
        for detection in msg.detections
    )

        with self.lock:
        
        # Only respond to a new bumper collision.
            new_bump = bump_detected and not self.bump_active
            
        self.bump_active = bump_detected

        if not new_bump:
            return

        if not self.busy or self.cancel_requested:
            return

        if self.recovery_in_progress:
            return

        if self.current_stop is None:
            return

        self.recovery_requested = True
        self.recovery_in_progress = True

        handle = self.goal_handle

        self.get_logger().warn(
        "BUMPER COLLISION DETECTED!"
    )

        # Cancel the current navigation goal if it exists.
        if handle is not None:
            self.get_logger().warn(
            "Canceling navigation for bumper recovery."
        )
        handle.cancel_goal_async()


    def _goal_response_callback(self, future):
        try:
            handle = future.result()
        except Exception as exc:
            self.get_logger().error(f"Goal request failed: {exc}")
            self._finish_navigation()
            return

        if not handle.accepted:
            self.get_logger().error("Nav2 rejected the navigation goal.")
            self._finish_navigation()
            return

        with self.lock:
            self.goal_handle = handle
            should_cancel = (
                self.cancel_requested or self.recovery_requested
            )

        self.get_logger().info("Navigation goal accepted.")

        result_future = handle.get_result_async()
        result_future.add_done_callback(self._result_callback)

        if should_cancel:
            handle.cancel_goal_async()

    def _feedback_callback(self, message):
        distance = message.feedback.distance_remaining

        with self.lock:
            previous = self.last_feedback_distance
            if previous is not None and abs(distance - previous) < 2.0:
                return
            self.last_feedback_distance = distance

        self.get_logger().info(f"Distance remaining: {distance:.2f} m")

    def _result_callback(self, future):
        try:
            result = future.result()
        except Exception as exc:
            self.get_logger().error(f"Navigation result error: {exc}")
            self._finish_navigation()
            return

        with self.lock:
            canceled = self.cancel_requested

            recovering = (
                self.recovery_requested and not canceled
            )

            self.goal_handle = None
            self.last_feedback_distance = None

        # Bumper caused cancellation
        if recovering:
            self.get_logger().warn(
                "Navigation canceled due to bumper collision. "
                "Initiating recovery maneuver."
            )
            self._start_backup()
            return

        # User canceled navigation
        if canceled or result.status == GoalStatus.STATUS_CANCELED:
            self.get_logger().warn("Tour navigation canceled.")
            self._finish_navigation()

        # Navigation succeeded    
        elif result.status == GoalStatus.STATUS_SUCCEEDED:
            self.get_logger().info("Tour stop reached.")

            with self.lock:
                remaining_stops = len(self.tour_queue)
                # Check full tour status
                self.get_logger().info(
                    f"Navigation result status: {result.status}. "
                    f"Remaining destinations: {remaining_stops}"
                )

            if remaining_stops == 0:
                if self.full_tour:
                    self.get_logger().info(
                        "Tour completed successfully. All destinations reached."
                    )
                else:
                    self.get_logger().info(
                        "Destination reached successfully."
                    )

            self._send_next_goal()
        else:
            self.get_logger().error(
                f"Navigation failed (status {result.status}). Tour stopped."
            )
            self._finish_navigation()

    def cancel_navigation(self):
        with self.lock:
            if not self.busy:
                print("No active navigation to cancel.")
                return

            self.cancel_requested = True
            self.recovery_requested = False
            self.tour_queue.clear()
            
            handle = self.goal_handle
            backup_handle = self.backup_goal_handle

        if handle is not None:
            handle.cancel_goal_async()
            print("Navigation cancellation requested.")
        else:
            print("Cancellation queued while goal is being submitted.")

        if backup_handle is not None:
            backup_handle.cancel_goal_async()
            print("Backup cancellation requested.")



    # Start backup
    def _start_backup(self):

        if not self.backup_client.wait_for_server(timeout_sec=2.0):

            self.get_logger().error(
            "Nav2 backup action server unavailable."
            )

            self._finish_navigation()
            return

        with self.lock:
            canceled = self.cancel_requested

        if canceled:
            self._finish_navigation()
            return

        self.get_logger().warn(
            "Backing away from obstacle."
            )

        goal = BackUp.Goal()

        # Reverse 0.15 meters
        goal.target.x = 0.15

        # Backup speed
        goal.speed = 0.10

        # Maximum backup time
        goal.time_allowance.sec = 15

        future = self.backup_client.send_goal_async(goal)

        future.add_done_callback(
            self._backup_goal_response_callback
        )


    # Check if Nav2 accepted backup goal
    def _backup_goal_response_callback(self, future):

        try:
            handle = future.result()

        except Exception as exc:
            self.get_logger().error(
                f"Backup request failed: {exc}"
            )
            self._finish_navigation()
            return

        if not handle.accepted:

            self.get_logger().error(
                "Nav2 rejected backup request."
            )

            self._finish_navigation()
            return

        with self.lock:
            self.backup_goal_handle = handle
            canceled = self.cancel_requested

        if canceled:
            handle.cancel_goal_async()

        result_future = handle.get_result_async()

        result_future.add_done_callback(
            self._backup_result_callback
        )



    # Resume navigation after backing up
    def _backup_result_callback(self, future):

        try:
            result = future.result()

        except Exception as exc:
            self.get_logger().error(
                f"Backup result error: {exc}"
            )
            self._finish_navigation()
            return

        with self.lock:

            canceled = self.cancel_requested

            self.backup_goal_handle = None

            stop_name = self.current_stop

            if (
                not canceled
                and result.status == GoalStatus.STATUS_SUCCEEDED
                and stop_name is not None
            ):

                # End recovery mode
                self.recovery_requested = False
                self.recovery_in_progress = False

                # Put interrupted destination back at the front
                self.tour_queue.insert(0, stop_name)

        if canceled:
            self.get_logger().warn(
                "Recovery canceled by user."
            )
            self._finish_navigation()
            return

        if result.status != GoalStatus.STATUS_SUCCEEDED:

            self.get_logger().error(
                f"Backup failed. "
                f"Status: {result.status}, "
                f"Error code: {result.result.error_code}, "
                f"Error message: {result.result.error_msg}"
            )

            self._finish_navigation()
            return

        self.get_logger().info(
            "Backup successful. Resuming previous destination."
        )

        self._send_next_goal()



    def _reset_locked(self):
        self.busy = False
        self.cancel_requested = False
        self.full_tour = False
        self.tour_queue.clear()
        self.goal_handle = None
        self.last_feedback_distance = None

        self.current_stop = None
        self.recovery_requested = False
        self.recovery_in_progress = False
        self.backup_goal_handle = None

    def _finish_navigation(self):
        with self.lock:
            self._reset_locked()


    def shutdown_navigation(self, timeout=5.0):
        """Request cancellation and wait briefly before shutting down."""
        with self.lock:
            active = self.busy

        if not active:
            return True

        self.get_logger().info(
            "Active navigation detected. Requesting cancellation."
        )
        self.cancel_navigation()

        # Keep the ROS executor running so cancellation callbacks
        # can be processed while we wait.
        import time

        deadline = time.monotonic() + timeout

        while time.monotonic() < deadline:
            with self.lock:
                if not self.busy:
                    self.get_logger().info(
                        "Navigation finished. Safe to shut down the tour manager."
                    )
                    return True

            time.sleep(0.1)

        self.get_logger().error(
            "Timed out waiting for navigation cancellation. "
            "Robot stop is not confirmed."
        )
        return False


def main(args=None):
    global TOUR_STOPS, NAVIGATION_ENABLED

    import argparse

    parser = argparse.ArgumentParser(
        description="TurtleBot 4 Nav2 tour guide"
    )
    parser.add_argument(
        "--mock",
        action="store_true",
        help="Use the mock-testing tour-stop configuration.",
    )

    options, ros_args = parser.parse_known_args(args)

    config_filename = (
        "tour_stops_mock.yaml"
        if options.mock
        else "tour_stops.yaml"
    )

    TOUR_STOPS, NAVIGATION_ENABLED = load_tour_stops(config_filename)

    rclpy.init(
        args=ros_args,
        signal_handler_options=SignalHandlerOptions.NO,
    )
    node = TourGuide()

    executor_thread = threading.Thread(
        target=rclpy.spin, args=(node,), daemon=True
    )
    executor_thread.start()

    try:
        while rclpy.ok():
            print("\n========== TurtleBot 4 Tour Guide ==========")
            print("1. Show available tour stops")
            print("2. Navigate to a selected stop")
            print("3. Start the complete tour (original order)")
            print("4. Optimize tour order based on current location")
            print("5. Optimize tour order using Nav2 path distance")
            print("6. Cancel current navigation")
            print("7. Exit")

            choice = input("Select an option: ").strip()

            if choice == "1":
                node.show_stops()

            elif choice == "2":
                node.show_stops()
                selection = input("Enter stop number: ").strip()

                if not selection.isdigit():
                    print("Please enter a valid number.")
                    continue

                index = int(selection) - 1
                names = list(TOUR_STOPS)

                if 0 <= index < len(names):
                    node.start_navigation([names[index]])
                else:
                    print("Unknown stop number.")

            elif choice == "3":
                node.start_navigation(list(TOUR_STOPS), full_tour=True)

            elif choice == "4":

                # Get the robot's current position
                start_position = node.get_robot_position()

                if start_position is None:
                    print("Unable to determine robot position. "
                          "Cannot optimize tour.")
                    continue

                # Calculate optimized tour order based on current position
                optimized_stops = node.optimize_tour(
                    list(TOUR_STOPS), start_position
                )

                print("Optimized tour order:")

                for index, stop in enumerate(optimized_stops, 1):
                    print(f"{index}. {stop}")

                # Start navigation with the optimized order
                node.start_navigation(optimized_stops, full_tour=True)

            elif choice == "5":

                # Get the robot's current pose
                start_pose = node.get_robot_pose()

                if start_pose is None:
                    print("Unable to determine robot pose. Cannot optimize tour.")
                    continue

                try:
                    # Calculate optimized order using Nav2 path distances
                    optimized_stops = node.optimize_tour_nav2(
                        list(TOUR_STOPS), start_pose
                    )

                except (RuntimeError, TimeoutError) as exc:
                    print(f"Nav2 optimization failed: {exc}")
                    continue

                print("Nav2 optimized tour order:")

                for index, stop in enumerate(optimized_stops, 1):
                    print(f"{index}. {stop}")

                # Start navigation using the optimized order
                node.start_navigation(optimized_stops, full_tour=True)

            elif choice == "6":
                node.cancel_navigation()

            elif choice == "7":
                with node.lock:
                    active = node.busy

                if active:
                    print("Cancel the active navigation before exiting.")
                else:
                    break

            else:
                print("Invalid menu option.")


    except (KeyboardInterrupt, EOFError):
        print("\nShutdown requested.")
    finally:
        shutdown_ok = node.shutdown_navigation(timeout=5.0)

        if shutdown_ok:
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
            executor_thread.join(timeout=2.0)
        else:
            print(
                "WARNING: Navigation cancellation was not confirmed. "
                "Do not assume the robot has stopped."
            )
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
            executor_thread.join(timeout=2.0)


if __name__ == "__main__":
    main()
