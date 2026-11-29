#MyRobot Control Code
#Authored by: Josueh Ramirez (carlos56), Nathaniel Leblanc (nleblanc)
#CDA4621 F26
from robot_systems.robot import HamBot
import time
import math

# Module-level constants
HUES = {"red": 171, "blue": 106, "yellow": 27, "green": 40}
HUE_TOL = 5
CAMERA_HFOV_DEG = 60.0      
LIDAR_WINDOW_DEG = 3       
LANDMARK_RADIUS_M = 0.0699   # 5.5 in diameter / 2, in meters
LANDMARKS = {
    "yellow": (-1.1049,  1.1430),   # measured center, not the corner (see note)
    "red":    ( 1.2192,  1.2192),
    "green":  (-1.2192, -1.2192),
    "blue": (1.2192, -1.2192),    # left out: placement still in question
}
CELL_M = 0.6096          # 2 ft per cell
HALF_M = 2 * CELL_M      # 4x4 grid, origin at the center

THRESH_M = 0.6       # wall if closer than this 
WINDOW_DEG = 3       # median over +/- 3 degrees to ignore single bad samples

# LiDAR index for each side of the robot (0 = rear, 90 = left, 180 = front, 270 = right)
SIDE_INDEX = {"front": 180, "left": 90, "back": 0, "right": 270}

# Counter-clockwise order of compass directions, starting from North
CCW = ["N", "W", "S", "E"]

def trilaterate(points, dists):
    """Least-squares (x, y) from three or more landmark distances."""
    (x1, y1), d1 = points[0], dists[0]
    ata = [[0.0, 0.0], [0.0, 0.0]]
    atb = [0.0, 0.0]
    for (xi, yi), di in zip(points[1:], dists[1:]):
        a0 = 2 * (xi - x1)
        a1 = 2 * (yi - y1)
        b = d1**2 - di**2 + xi**2 - x1**2 + yi**2 - y1**2
        ata[0][0] += a0 * a0
        ata[0][1] += a0 * a1
        ata[1][0] += a1 * a0
        ata[1][1] += a1 * a1
        atb[0] += a0 * b
        atb[1] += a1 * b

    det = ata[0][0] * ata[1][1] - ata[0][1] * ata[1][0]
    if abs(det) < 1e-9:
        return None                         # degenerate landmark layout
    x = (atb[0] * ata[1][1] - ata[0][1] * atb[1]) / det
    y = (ata[0][0] * atb[1] - ata[1][0] * atb[0]) / det
    return x, y

def to_cell(x, y):
    """1-based cell index, row-major from the top-left (confirm vs Figure 4)."""
    col = math.floor((x + HALF_M) / CELL_M)
    row = math.floor((HALF_M - y) / CELL_M)
    if not (0 <= col < 4 and 0 <= row < 4):
        return None
    return row * 4 + col + 1

#discrete PID controller. output = kp*error + ki*integral + kd*derivative,
#clamped to [lo, hi]. Anti-windup: if the output saturates, this pass's
#integral contribution is undone so the integral can't grow while clamped.
class PIDController:
    def __init__(self, kp, ki, kd, dt, lo, hi):
        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.dt = dt    # s per control loop pass; sensors update at 20 Hz
        self.lo = lo
        self.hi = hi
        self.integral = 0
        self.prev_error = None
        
    def update(self, error):
        self.integral += error * self.dt
        if self.prev_error is not None:
            derivative = (error - self.prev_error) / self.dt 
        else:
            derivative = 0

        raw_output = self.kp * error + self.ki * self.integral + self.kd * derivative
        clamped_output = min(max(self.lo, raw_output), self.hi)
        if raw_output != clamped_output:
            self.integral -= error * self.dt

        self.prev_error = error
        return clamped_output

class MyRobot(HamBot):
    def __init__(self):
        super().__init__(lidar_enabled=True, camera_enabled=True)
        self.camera.set_target_colors(
            [(171, 197, 197), (106, 252, 223), (27, 255, 254), (40, 173, 168)],
            hue_tolerance=5,
            min_saturation=150,
        )
        self.wait_for_frame()
        self.wheel_radius = 0.045
        self.axel_radius = 0.205/2
        self.default_linear_speed = 0.2
        self.dt = 0.05
        self.carpet_scale = 0.91   # measured on carpet at home: 1 ft and 3 ft runs
        self.lidar_offset = 0.097   # m, lidar center to front edge (measured)
    
    #saturation function to make sure velocity is within a safe range for the robot
    def sat(self, v):
        if v > 15:
            return 15
        elif v < -15:
            return -15
        return v
    #helper function to translate linear distance to revolutions, given radius and linear distance in meters
    def linear_to_rev(self, radius, distance):
        return distance/((2*math.pi)*radius)
    #helper functions convert speed in m/s to equivalent value in rpm
    def m_s_to_rpm(self, speed):
        return ((speed/0.045)*(60/(2*math.pi)))
    #helper function to return calibration status
    def get_calibration_status(self):
        return self.imu.sensor.calibration_status

    #default speed is .2 m/s

    #returns a wheel-speed trim (rpm) that keeps the robot on its starting heading
    #while driving straight. Positive trim = robot has drifted clockwise, so the
    #right wheel is sped up and the left slowed (left = speed - trim, right = speed + trim).
    #kh is the gain in rpm per degree of drift; the trim is capped at +-10 rpm.
    #added because the robot veered on carpet when driving in one direction
    def heading_trim(self, hold, kh=1.0):
        heading = self.get_heading(blocking=True)
        drift = ((hold - heading + 180) % 360) - 180
        return max(-10, min(10, kh * drift))

    #function to gradually accelerate to target speed, to avoid
    #abnormal behavior from jumping to speed right away
    def ramp_speed(self, target, current, step=5):
        if target > current:
            return (current + min(step, target - current))
        elif target < current:
            return (current - min(step, current - target))
        return target

    #function to move robot forward x meters
    def move_forward(self, distance, speed=None):
        if speed is None:
            speed = self.default_linear_speed

        speed_rpm = self.m_s_to_rpm(speed)
        #find the equivalent revolutions first
        revolutions = self.linear_to_rev(self.wheel_radius, distance)
        minutes = revolutions/speed_rpm
        seconds = minutes*60
        self.set_left_motor_speed(speed_rpm)
        self.set_right_motor_speed(speed_rpm)
        time.sleep(seconds)

        self.stop_motors()

    #forward distance pid controlled motion primitive with encoder feedback
    #takes distance to be traveled as parameter
    #note: Encoder distance on carpet varied by about ±0.5 in between identical runs (wheel slip). 
    #calibrated with carpet_scale = 0.91 from 1 ft and 3 ft runs.
    def forward_encoder(self, goal, kp, ki, kd):
        pid = PIDController(kp, ki, kd, self.dt, -50, 50)
        current = 0
        start = time.time()
        self.reset_encoders()
        hold = self.get_heading(blocking=True)

        try:
            while True:
                left_rad = self.get_left_encoder_reading()
                right_rad = self.get_right_encoder_reading()
                left_dist = left_rad * self.wheel_radius
                right_dist = right_rad * self.wheel_radius
                traveled = (left_dist + right_dist) / 2
                error = goal - traveled
                desired = pid.update(error) 
                current = self.ramp_speed(desired, current)
                trim = self.heading_trim(hold)
                self.set_left_motor_speed(current - trim)
                self.set_right_motor_speed(current + trim)
                #exit when within tolerance, or after 15 s as a safety timeout
                if abs(error) < 0.01 or time.time() - start > 15:
                    break
                time.sleep(self.dt)
        finally:
            self.stop_motors()
            
    #wrapper for forward_encoder that takes feet
    #set on_carpet to True when running on carpet, since the thick pile 
    #makes the wheels travel less than the encoders report
    #to be set to false otherwise
    #Default gain constants meant to be final for lab 2
    def fwd_encoder_ft(self, goal, on_carpet, kp=250, ki=5, kd=2):
        goal_meters = goal * 0.3048
        
        if on_carpet:
            goal_meters = goal_meters / self.carpet_scale

        self.forward_encoder(goal_meters, kp, ki, kd)
    
    #forward distance pid controlled motion primitive with lidar feedback
    #takes goal distance from wall as parameter
    #takes distance in meters and converts to mm
    def forward_lidar(self, goal, kp, ki, kd):
        goal_mm = goal * 1000
        pid = PIDController(kp, ki, kd, self.dt, -50, 50)
        current = 0
        start = time.time()
        hold = self.get_heading(blocking=True)

        try:
            while True:
                distance = self.get_range_image()[180]
                #skip invalid lidar readings
                if distance <= 0:
                    time.sleep(self.dt)
                    continue
                error = distance - goal_mm
                desired = pid.update(error) 
                current = self.ramp_speed(desired, current)
                trim = self.heading_trim(hold)
                self.set_left_motor_speed(current - trim)
                self.set_right_motor_speed(current + trim)
                #exit when within tolerance, or after 15 s as a safety timeout
                if abs(error) < 10 or time.time() - start > 15:
                    break
                time.sleep(self.dt)
        finally:
            self.stop_motors()

    #wrapper for forward_lidar that takes feet
    #Default gain constants meant to be final for lab 2
    def fwd_lidar_ft(self, goal, kp=0.25, ki=0.005, kd=0.02):
        goal_meters = goal * 0.3048 + self.lidar_offset #for accurate measurement from front of bot
        self.forward_lidar(goal_meters, kp, ki, kd)

    #positive angle = counterclockwise
    #negative angle = clockwise
    #Default gain constants meant to be final for lab 2
    #tracks the total angle turned by summing small wrapped heading changes,
    #so +-180 degree turns have a definite direction (a wrapped heading error
    #is ambiguous at exactly 180). Error = requested angle - angle turned so far.
    def rotate_imu(self, angle, kp=1, ki=0.05, kd=0.1):
        pid = PIDController(kp, ki, kd, self.dt, -40, 40)

        speed = 0
        start = time.time()

        last = self.get_heading(blocking=True)
        turned = 0
        
        try:
            while True:
                heading = self.get_heading(blocking=True)
                step = ((heading - last + 180) % 360) - 180
                turned += step
                last = heading
                error = angle - turned

                desired = pid.update(error)
                speed = self.ramp_speed(desired, speed)

                self.set_left_motor_speed(-speed)
                self.set_right_motor_speed(speed)
                #exit when within tolerance, or after 15 s as a safety timeout
                if abs(error) < 0.5 or time.time() - start > 15:
                    break
                time.sleep(self.dt)
        finally:
            self.stop_motors()

    def forward_distance_pid_calc(self, setpoint=0.5, kp=20):
        forward_dist = self.get_range_image()[180]
        forward_dist = forward_dist if not math.isinf(forward_dist) else 100

        error = forward_dist - setpoint
        p = kp * error
        return self.sat(p)

    #turn in place given angle (in degrees), speed can be optionally set as well
    def turn_in_place(self, angle, speed=None):
        if speed is None:
            speed = self.default_linear_speed

        speed_rpm = self.m_s_to_rpm(speed)
        turn_distance = (((2*math.pi) * self.axel_radius)/360) * abs(angle)
        turn_distance_rev = self.linear_to_rev(self.wheel_radius, turn_distance)
        turn_mins = turn_distance_rev/speed_rpm
        turn_secs = turn_mins * 60

        if angle < 0:
            self.set_left_motor_speed(speed_rpm)
            self.set_right_motor_speed(speed_rpm * -1)
        else:
            self.set_left_motor_speed(speed_rpm * -1)
            self.set_right_motor_speed(speed_rpm)
        time.sleep(turn_secs)

        self.stop_motors()

    #move in counter-clockwise curved arc given arc radius (meters) and optional speed
    def travel_arc_ccw(self, radius, speed=None):
        if speed is None:
            speed = self.default_linear_speed

        speed_rpm = self.m_s_to_rpm(speed)
        #distance and time right wheel travels at default speed
        rw_travel_distance = (2*math.pi)*(radius+self.axel_radius)
        rw_revs = self.linear_to_rev(self.wheel_radius, rw_travel_distance)
        travel_mins = rw_revs/speed_rpm
        travel_secs = travel_mins * 60

        #computing speed at which left wheel travels
        lw_travel_distance = (2*math.pi)*(radius-self.axel_radius)
        lw_revs = self.linear_to_rev(self.wheel_radius, lw_travel_distance)
        lw_speed = lw_revs/travel_mins

        self.set_left_motor_speed(lw_speed)
        self.set_right_motor_speed(speed_rpm)
        time.sleep(travel_secs)

        self.stop_motors()

    #move in clockwise curved arc given arc radius (meters) and optional speed
    def travel_arc_cw(self, radius, speed=None):
        if speed is None:
            speed = self.default_linear_speed

        speed_rpm = self.m_s_to_rpm(speed)
        #distance and time left wheel travels at default speed
        lw_travel_distance = (2*math.pi)*(radius+self.axel_radius)
        lw_revs = self.linear_to_rev(self.wheel_radius, lw_travel_distance)
        travel_mins = lw_revs/speed_rpm
        travel_secs = travel_mins * 60

        #computing speed at which right wheel travels
        rw_travel_distance = (2*math.pi)*(radius-self.axel_radius)
        rw_revs = self.linear_to_rev(self.wheel_radius, rw_travel_distance)
        rw_speed = rw_revs/travel_mins

        self.set_right_motor_speed(rw_speed)
        self.set_left_motor_speed(speed_rpm)
        time.sleep(travel_secs)

        self.stop_motors()

    def wait_for_frame(self, timeout_s=5.0):
        """Block until the camera has produced its first frame, or time out."""
        waited = 0.0
        while self.camera.get_frame(copy=False) is None:
            if waited >= timeout_s:
                raise RuntimeError("camera never produced a frame")
            time.sleep(0.05)
            waited += 0.05

    def find_landmark(self, color):
        target = HUES[color]
        for lm in self.camera.find_landmarks(min_area=50):
            diff = abs(lm.h - target)
            diff = min(diff, 180 - diff)
            if diff <= HUE_TOL:
                return lm
        return None
    
    def pixel_to_bearing(self, x, width):
        fraction = (x - width / 2) / (width / 2)
        return -fraction * (CAMERA_HFOV_DEG / 2)

    def lidar_distance_m(self, index):
        ranges = self.get_range_image()
        values = []
        for offset in range(-LIDAR_WINDOW_DEG, LIDAR_WINDOW_DEG + 1):
            r = ranges[(index + offset) % 360]
            if r > 0:
                values.append(r)
        if not values:
            return None
        values.sort()
        return values[len(values) // 2] / 1000.0   # mm -> m

    def bearing_and_distance(self, color):
        lm = self.find_landmark(color)
        if lm is None:
            return None
        width = self.camera.get_frame(copy=False).shape[1]
        bearing = self.pixel_to_bearing(lm.x, width)
        index = round(180 - bearing) % 360
        surface = self.lidar_distance_m(index)
        if surface is None:
            return None
        center = surface + LANDMARK_RADIUS_M   # LiDAR center to cylinder center
        return bearing, center

    def sweep_for_landmarks(self, colors=("red", "yellow", "green"), rpm=20, timeout_s=30):
        found = {}
        start = time.time()
        try:
            while len(found) < len(colors) and time.time() - start < timeout_s:
                self.set_left_motor_speed(-rpm)      # spin counterclockwise
                self.set_right_motor_speed(rpm)
                for color in colors:
                    if color in found:
                        continue
                    if self.find_landmark(color) is not None:
                        result = self.bearing_and_distance(color)
                        if result is not None and abs(result[0]) < 8:   # near center only
                            self.stop_motors()
                            time.sleep(0.5)
                            result = self.bearing_and_distance(color)   # re-read while still
                            if result is not None:
                                found[color] = result[1]
                                time.sleep(0.1)
        finally:
            self.stop_motors()
        return found

    def face_and_measure(self, color):
        for _ in range(8):                       # up to a full turn in 45-degree steps
            result = self.bearing_and_distance(color)
            if result is not None:
                bearing, distance = result
                self.rotate_imu(bearing)         # center the landmark
                self.stop_motors()
                final = self.bearing_and_distance(color)
                return final[1] if final else None
            self.rotate_imu(45)                  # nothing visible, sweep and try again
            self.stop_motors()
        return None

    def localize(self):
        colors = ("red", "yellow", "green")
        readings = {c: [] for c in colors}

        for _ in range(3):                       # three sweep passes
            found = self.sweep_for_landmarks(colors=colors)
            for color, dist in found.items():
                readings[color].append(dist)

        final = {}
        for color in colors:
            vals = sorted(readings[color])
            if len(vals) >= 2:
                final[color] = vals[len(vals) // 2]
                print(f"{color}: median {final[color]:.3f} m, spread {vals[-1] - vals[0]:.3f} m")
            else:
                print(f"{color}: only {len(vals)} reading(s)")

        if len(final) < 3:
            print("not enough landmarks")
            return None

        points = [LANDMARKS[c] for c in colors]
        dists = [final[c] for c in colors]
        x, y = trilaterate(points, dists)
        cell = to_cell(x, y)
        print(f"estimate: x={x:.3f} m, y={y:.3f} m, cell={cell}")
        return x, y, cell

    def _median_range_m(self, ranges, index, window_deg=WINDOW_DEG):
        """Median of valid readings around one LiDAR index, in meters. None if no valid reading."""
        vals = []
        for d in range(-window_deg, window_deg + 1):
            mm = ranges[(index + d) % 360]
            if mm is not None and mm > 0:      # -1 means invalid
                vals.append(mm / 1000.0)
        if not vals:
            return None
        vals.sort()
        return vals[len(vals) // 2]

    def read_robot_walls(self, threshold_m=THRESH_M):
        """
        Returns (walls, dists): walls maps 'front','left','back','right' to
        1 (wall), 0 (open), or None (no reading). dists holds the raw distances.
        """
        ranges = self.get_range_image()
        if ranges is None:
            return None, None
        walls, dists = {}, {}
        for side, idx in SIDE_INDEX.items():
            d = self._median_range_m(ranges, idx)
            dists[side] = d
            walls[side] = None if d is None else (1 if d < threshold_m else 0)
        return walls, dists

    def read_grid_walls(self):
        """Walls around the robot as (N, E, S, W), using the current heading."""
        walls, dists = self.read_robot_walls()
        if walls is None:
            return None, None
        heading = self.get_heading(blocking=True)
        k = round((heading - 90) / 90) % 4     # CCW quarter turns from facing North
        world = {}
        for offset, side in enumerate(["front", "left", "back", "right"]):
            world[CCW[(k + offset) % 4]] = walls[side]
        return (world["N"], world["E"], world["S"], world["W"]), dists

    def print_cell_walls(self):
        """Print the walls around the robot's current cell in (N, E, S, W) order."""
        grid_walls, dists = self.read_grid_walls()
        if grid_walls is None:
            print("No range data yet, try again")
            return
        print("walls (N,E,S,W):", grid_walls)
        for side in ["front", "left", "back", "right"]:
            d = dists[side]
            shown = "no reading" if d is None else f"{d:.3f} m"
            print(f"  {side}: {shown}")

    def drive_one_cell(self, speed=0.3, cell_m=CELL_M, tol_m=0.03, timeout_s=10.0):
        """
        Drive forward one cell using the front LiDAR distance as the reference.
        Returns True if the move finished, False if it was refused or timed out.
        """
        ranges = self.get_range_image()
        start = None if ranges is None else self._median_range_m(ranges, SIDE_INDEX["front"])
        if start is None:
            print("No front reading, not moving")
            return False
        if start < cell_m + 0.1:
            print(f"Front wall at {start:.3f} m, not enough room for one cell")
            return False

        target = start - cell_m
        print(f"start {start:.3f} m, target {target:.3f} m")
        self.set_left_motor_speed(speed)
        self.set_right_motor_speed(speed)
        t0 = time.time()
        try:
            while time.time() - t0 < timeout_s:
                ranges = self.get_range_image()
                d = None if ranges is None else self._median_range_m(ranges, SIDE_INDEX["front"])
                if d is not None and d <= target + tol_m:
                    print(f"stopped at {d:.3f} m")
                    return True
                time.sleep(0.02)
            print("timed out before reaching target")
            return False
        finally:
            self.stop_motors()
