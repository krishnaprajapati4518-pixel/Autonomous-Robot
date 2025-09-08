#!/usr/bin/env python3
"""
Autonomous Robot Controller
A basic controller for an autonomous robot with obstacle avoidance,
path planning, and sensor integration.
"""

import time
import random
import math
from enum import Enum
from dataclasses import dataclass
from typing import List, Tuple, Optional

class RobotState(Enum):
    IDLE = "idle"
    MOVING_FORWARD = "moving_forward"
    TURNING_LEFT = "turning_left"
    TURNING_RIGHT = "turning_right"
    AVOIDING_OBSTACLE = "avoiding_obstacle"
    MAPPING = "mapping"

@dataclass
class SensorData:
    ultrasonic_front: float
    ultrasonic_left: float
    ultrasonic_right: float
    imu_heading: float
    encoder_left: int
    encoder_right: int
    battery_voltage: float

@dataclass
class Position:
    x: float
    y: float
    heading: float

class MotorController:
    def __init__(self):
        self.left_speed = 0
        self.right_speed = 0
        self.max_speed = 100
    
    def set_motor_speeds(self, left: int, right: int):
        """Set motor speeds (-100 to 100)"""
        self.left_speed = max(-self.max_speed, min(self.max_speed, left))
        self.right_speed = max(-self.max_speed, min(self.max_speed, right))
        print(f"Motors: L={self.left_speed}, R={self.right_speed}")
    
    def move_forward(self, speed: int = 70):
        self.set_motor_speeds(speed, speed)
    
    def turn_left(self, speed: int = 50):
        self.set_motor_speeds(-speed, speed)
    
    def turn_right(self, speed: int = 50):
        self.set_motor_speeds(speed, -speed)
    
    def stop(self):
        self.set_motor_speeds(0, 0)

class SensorManager:
    def __init__(self):
        self.last_reading = None
    
    def read_sensors(self) -> SensorData:
        """Simulate sensor readings (replace with actual sensor code)"""
        return SensorData(
            ultrasonic_front=random.uniform(5, 200),  # cm
            ultrasonic_left=random.uniform(10, 150),
            ultrasonic_right=random.uniform(10, 150),
            imu_heading=random.uniform(0, 360),       # degrees
            encoder_left=random.randint(0, 1000),
            encoder_right=random.randint(0, 1000),
            battery_voltage=random.uniform(11.5, 12.6) # volts
        )

class PathPlanner:
    def __init__(self):
        self.waypoints = []
        self.current_waypoint_idx = 0
    
    def add_waypoint(self, x: float, y: float):
        self.waypoints.append((x, y))
    
    def get_next_waypoint(self) -> Optional[Tuple[float, float]]:
        if self.current_waypoint_idx < len(self.waypoints):
            return self.waypoints[self.current_waypoint_idx]
        return None
    
    def waypoint_reached(self):
        self.current_waypoint_idx += 1

class ObstacleAvoidance:
    def __init__(self):
        self.min_distance = 30  # cm
        self.turn_time = 1.0    # seconds
    
    def should_avoid(self, sensors: SensorData) -> bool:
        return (sensors.ultrasonic_front < self.min_distance or
                sensors.ultrasonic_left < self.min_distance * 0.7 or
                sensors.ultrasonic_right < self.min_distance * 0.7)
    
    def get_avoidance_direction(self, sensors: SensorData) -> str:
        if sensors.ultrasonic_left > sensors.ultrasonic_right:
            return "left"
        else:
            return "right"

class AutonomousRobot:
    def __init__(self):
        self.motors = MotorController()
        self.sensors = SensorManager()
        self.planner = PathPlanner()
        self.avoider = ObstacleAvoidance()
        
        self.state = RobotState.IDLE
        self.position = Position(0, 0, 0)
        self.state_start_time = time.time()
        
        # Add some random waypoints for demo
        self.planner.add_waypoint(100, 0)
        self.planner.add_waypoint(100, 100)
        self.planner.add_waypoint(0, 100)
        self.planner.add_waypoint(0, 0)
    
    def update_position(self, sensors: SensorData):
        """Update robot position based on encoder data (simplified)"""
        # This is a simplified dead reckoning - in real robots you'd use
        # more sophisticated localization (SLAM, GPS, etc.)
        dt = 0.1  # time step
        avg_encoder = (sensors.encoder_left + sensors.encoder_right) / 2
        
        # Convert encoder ticks to distance (example conversion)
        distance_moved = avg_encoder * 0.01  # 0.01 cm per tick
        
        self.position.x += distance_moved * math.cos(math.radians(sensors.imu_heading))
        self.position.y += distance_moved * math.sin(math.radians(sensors.imu_heading))
        self.position.heading = sensors.imu_heading
    
    def calculate_heading_to_waypoint(self, waypoint: Tuple[float, float]) -> float:
        """Calculate required heading to reach waypoint"""
        dx = waypoint[0] - self.position.x
        dy = waypoint[1] - self.position.y
        target_heading = math.degrees(math.atan2(dy, dx))
        return target_heading
    
    def heading_difference(self, target: float, current: float) -> float:
        """Calculate the shortest angular difference between headings"""
        diff = target - current
        while diff > 180:
            diff -= 360
        while diff < -180:
            diff += 360
        return diff
    
    def state_machine(self, sensors: SensorData):
        """Main state machine for robot behavior"""
        current_time = time.time()
        time_in_state = current_time - self.state_start_time
        
        # Check for obstacles first (highest priority)
        if self.avoider.should_avoid(sensors) and self.state != RobotState.AVOIDING_OBSTACLE:
            self.change_state(RobotState.AVOIDING_OBSTACLE)
            return
        
        if self.state == RobotState.IDLE:
            # Start moving towards first waypoint
            if self.planner.get_next_waypoint():
                self.change_state(RobotState.MOVING_FORWARD)
        
        elif self.state == RobotState.MOVING_FORWARD:
            waypoint = self.planner.get_next_waypoint()
            if waypoint:
                target_heading = self.calculate_heading_to_waypoint(waypoint)
                heading_error = self.heading_difference(target_heading, self.position.heading)
                
                # Check if we need to turn
                if abs(heading_error) > 15:  # degrees
                    if heading_error > 0:
                        self.change_state(RobotState.TURNING_LEFT)
                    else:
                        self.change_state(RobotState.TURNING_RIGHT)
                else:
                    self.motors.move_forward()
                    
                    # Check if waypoint reached
                    distance = math.sqrt((waypoint[0] - self.position.x)**2 + 
                                       (waypoint[1] - self.position.y)**2)
                    if distance < 10:  # cm
                        self.planner.waypoint_reached()
                        if not self.planner.get_next_waypoint():
                            self.change_state(RobotState.IDLE)
        
        elif self.state == RobotState.TURNING_LEFT:
            self.motors.turn_left()
            if time_in_state > 0.5:  # Turn for 0.5 seconds
                self.change_state(RobotState.MOVING_FORWARD)
        
        elif self.state == RobotState.TURNING_RIGHT:
            self.motors.turn_right()
            if time_in_state > 0.5:
                self.change_state(RobotState.MOVING_FORWARD)
        
        elif self.state == RobotState.AVOIDING_OBSTACLE:
            direction = self.avoider.get_avoidance_direction(sensors)
            if direction == "left":
                self.motors.turn_left()
            else:
                self.motors.turn_right()
            
            if time_in_state > 1.0:  # Avoid for 1 second
                if not self.avoider.should_avoid(sensors):
                    self.change_state(RobotState.MOVING_FORWARD)
    
    def change_state(self, new_state: RobotState):
        """Change robot state and reset timer"""
        print(f"State change: {self.state.value} -> {new_state.value}")
        self.state = new_state
        self.state_start_time = time.time()
    
    def log_status(self, sensors: SensorData):
        """Log robot status for debugging"""
        print(f"State: {self.state.value}")
        print(f"Position: ({self.position.x:.1f}, {self.position.y:.1f}, {self.position.heading:.1f}°)")
        print(f"Sensors: F={sensors.ultrasonic_front:.1f}cm, L={sensors.ultrasonic_left:.1f}cm, R={sensors.ultrasonic_right:.1f}cm")
        print(f"Battery: {sensors.battery_voltage:.2f}V")
        print("-" * 50)
    
    def emergency_stop(self):
        """Emergency stop function"""
        self.motors.stop()
        self.change_state(RobotState.IDLE)
        print("EMERGENCY STOP ACTIVATED!")
    
    def run(self):
        """Main robot control loop"""
        print("Autonomous Robot Controller Started")
        print("Press Ctrl+C to stop")
        
        try:
            while True:
                # Read sensors
                sensor_data = self.sensors.read_sensors()
                
                # Check battery level
                if sensor_data.battery_voltage < 11.0:
                    print("LOW BATTERY WARNING!")
                    self.emergency_stop()
                    break
                
                # Update position
                self.update_position(sensor_data)
                
                # Run state machine
                self.state_machine(sensor_data)
                
                # Log status every 10 iterations
                if hasattr(self, '_log_counter'):
                    self._log_counter += 1
                else:
                    self._log_counter = 0
                
                if self._log_counter % 10 == 0:
                    self.log_status(sensor_data)
                
                # Control loop delay
                time.sleep(0.1)  # 10Hz control loop
                
        except KeyboardInterrupt:
            print("\nShutting down robot...")
            self.motors.stop()

# Main execution
if __name__ == "__main__":
    robot = AutonomousRobot()
    robot.run()