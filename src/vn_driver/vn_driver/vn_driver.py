# Your topic name is “/imu”
# Parse the $VNYMR strings to get accel x, y, z, gyro x, y, z, orientation roll, pitch, yaw, and magnetometer 
# x, y, z data. Refer to the user_manual for more information. Do not use the pynmea library.
import rclpy, time, calendar, serial
import math

from rclpy.node import Node
from custom_msg.msg import Vectornav
from std_msgs.msg import Header
from builtin_interfaces.msg import Time

class MinimalPublisher(Node):
    def __init__(self):
        super().__init__('minimal_publisher')

        # declare 'serial_port' parameter with default value
        self.declare_parameter('serial_port', '/dev/ttyUSB1')
        serialPortAddr = self.get_parameter('serial_port').get_parameter_value().string_value

        self.get_logger().info(f'Using serial port: {serialPortAddr}')      # utilizing f-strings (formatted-string literals) for inline expression evaluation

        self.publisher_ = self.create_publisher(Vectornav, '/imu', 10)

        self.msg = Vectornav()
        self.msg.header = Header()
        self.msg.header.frame_id = 'IMU_Frame'
        self.UTC = None
        self.LatitudeDir = None
        self.LongitudeDir = None

        self.serialPort = serial.Serial(serialPortAddr, 115200, timeout=0.1) #This line opens the port
        timer_period = 1/40  # seconds (since the IMU data is at 40Hz) Note: Remember to configure VNav to output at 40Hz
        self.timer = self.create_timer(timer_period, self.publish_msg)

    def isVNYMRinString(self, inputString):
        if inputString.startswith("$VNYMR"):        # check with input string
            return 1
        else:
            return 0
    
    # helper function
    def read_imu_string(self):
        #Stuff you will do in a loop to read the incoming VNYMR data:
        if self.serialPort.in_waiting > 0:
            # Read available data
            inputString = self.serialPort.readline().decode('utf-8')
            if self.isVNYMRinString(inputString):       # only returns VNYMR strings
                return inputString
        return None
        # return '$VNYMR,123.45,6.78,-9.01,0.12,0.34,0.56,1.23,4.56,7.89,0.01,0.02,0.03*42'

    def convert_to_quaternion(self, yaw, pitch, roll):
        from scipy.spatial.transform import Rotation as R
        r = R.from_euler('zyx', [yaw, pitch, roll], degrees=True)   # creates a rotation object from euler angles
        q = r.as_quat()  # returns in the order of [x, y, z, w]
        return q

    # helper function
    def vnymrStringSplit(self, inputString):                # split vnymrRead
        inputString = inputString.strip()                   # Remove any leading/trailing whitespace or newline characters

        # separating checksum
        try:
            self.inputString_data, self.checksum = inputString.split('*', 1)
        except ValueError:
            self.get_logger().warn("No checksum found in VNYMR sentence")
            return None
        
        vnymrSplit = self.inputString_data.split(',')

        # Min validation check: expecting at least 13 fields:
        # 0:$VNYMR 1:yaw 2:pitch 3:roll 4:magx 5:magy 6:magz 7:accelx 8:accely 9:accelz 
        # 10:gyrox 11:gyroy 12:gyroz
        if len(vnymrSplit) < 13:
            self.get_logger().warn("Incomplete VNYMR sentence")
            return
        
        # parsing the fields
        try:
            self.yaw_euluer = float(vnymrSplit[1])                 # yaw in degrees
            self.pitch_euluer = float(vnymrSplit[2])               # pitch in degrees
            self.roll_euluer = float(vnymrSplit[3])                # roll in degrees
            quaternion_array = self.convert_to_quaternion(self.yaw_euluer, self.pitch_euluer, self.roll_euluer)
            self.msg.imu.orientation.x = quaternion_array[0]
            self.msg.imu.orientation.y = quaternion_array[1]
            self.msg.imu.orientation.z = quaternion_array[2]
            self.msg.imu.orientation.w = quaternion_array[3]

            self.mag_x = float(vnymrSplit[4])              # gyro x in Gauss
            self.mag_y = float(vnymrSplit[5])              # gyro y in Gauss
            self.mag_z = float(vnymrSplit[6])              # gyro z in Gauss
            GAUSS_TO_TESLA = 1e-4
            self.msg.mag_field.magnetic_field.x = self.mag_x * GAUSS_TO_TESLA
            self.msg.mag_field.magnetic_field.y = self.mag_y * GAUSS_TO_TESLA
            self.msg.mag_field.magnetic_field.z = self.mag_z * GAUSS_TO_TESLA

            self.msg.imu.linear_acceleration.x = float(vnymrSplit[7])    # accel x in m/s^2
            self.msg.imu.linear_acceleration.y = float(vnymrSplit[8])    # accel y in m/s^2
            self.msg.imu.linear_acceleration.z = float(vnymrSplit[9])    # accel z in m/s^2

            self.msg.imu.angular_velocity.x = float(vnymrSplit[10])      # gyro x in rad/s
            self.msg.imu.angular_velocity.y = float(vnymrSplit[11])      # gyro y in rad/s
            self.msg.imu.angular_velocity.z = float(vnymrSplit[12])      # gyro z in rad/s
        
        except ValueError as e:
            self.get_logger().warn(f"Malformed VNYMR values: {e}")
            return False
        
        return True

    def publish_msg(self):
        """Publish IMU data from VNYMR string with comprehensive defensive checks"""
        try:
            # Read VNYMR string from serial port
            vnymr_string = self.read_imu_string()
            
            if vnymr_string is None:
                self.get_logger().debug("No VNYMR string available from serial port")
                return
            
            # Parse the VNYMR string
            if not self.vnymrStringSplit(vnymr_string):
                self.get_logger().warn("Failed to parse VNYMR string, skipping publish")
                return
            
            # Defensive check: Validate critical sensor data
            if not self._validate_sensor_data():
                self.get_logger().warn("Sensor data validation failed, skipping publish")
                return
            
            # Set timestamp
            self.msg.header.stamp = self.get_clock().now().to_msg()
            
            # Publish the message
            self.publisher_.publish(self.msg)
            
            # Log successful publish with key data
            self.get_logger().info('Published IMU data: Header frame_id:%s, Header Stamp (s):%d, Header Stamp (ns):%d, '
                                 'Orientation (x,y,z,w):(%.3f,%.3f,%.3f,%.3f), '
                                 'Linear Accel (x,y,z):(%.3f,%.3f,%.3f), '
                                 'Angular Vel (x,y,z):(%.3f,%.3f,%.3f), '
                                 'Mag Field (x,y,z):(%.3f,%.3f,%.3f)' % 
                                 (self.msg.header.frame_id, 
                                  self.msg.header.stamp.sec, 
                                  self.msg.header.stamp.nanosec,
                                  self.msg.imu.orientation.x, self.msg.imu.orientation.y, 
                                  self.msg.imu.orientation.z, self.msg.imu.orientation.w,
                                  self.msg.imu.linear_acceleration.x, self.msg.imu.linear_acceleration.y, 
                                  self.msg.imu.linear_acceleration.z,
                                  self.msg.imu.angular_velocity.x, self.msg.imu.angular_velocity.y, 
                                  self.msg.imu.angular_velocity.z,
                                  self.msg.mag_field.magnetic_field.x, self.msg.mag_field.magnetic_field.y, 
                                  self.msg.mag_field.magnetic_field.z))
                                  
        except Exception as e:
            self.get_logger().error(f"Failed to publish IMU message: {e}")

    def _validate_sensor_data(self):
        """Validate sensor data for reasonable ranges and completeness"""
        try:
            # Check if orientation quaternion is valid (normalized)
            quat_norm = (self.msg.imu.orientation.x**2 + self.msg.imu.orientation.y**2 + 
                        self.msg.imu.orientation.z**2 + self.msg.imu.orientation.w**2)**0.5
            if abs(quat_norm - 1.0) > 0.1:  # Allow some tolerance
                self.get_logger().warn(f"Invalid quaternion normalization: {quat_norm}")
                return False
            
            # Check for reasonable acceleration values (Earth gravity ~9.8 m/s²)
            accel_magnitude = (self.msg.imu.linear_acceleration.x**2 + 
                             self.msg.imu.linear_acceleration.y**2 + 
                             self.msg.imu.linear_acceleration.z**2)**0.5
            if accel_magnitude > 50.0:  # 50 m/s² seems excessive
                self.get_logger().warn(f"Unreasonable acceleration magnitude: {accel_magnitude}")
                return False
            
            # Check for reasonable angular velocity (rad/s)
            gyro_magnitude = (self.msg.imu.angular_velocity.x**2 + 
                             self.msg.imu.angular_velocity.y**2 + 
                             self.msg.imu.angular_velocity.z**2)**0.5
            if gyro_magnitude > 10.0:  # 10 rad/s seems excessive for most applications
                self.get_logger().warn(f"Unreasonable angular velocity magnitude: {gyro_magnitude}")
                return False
            
            # Check for reasonable magnetic field values (Tesla)
            mag_magnitude = (self.msg.mag_field.magnetic_field.x**2 + 
                           self.msg.mag_field.magnetic_field.y**2 + 
                           self.msg.mag_field.magnetic_field.z**2)**0.5
            if mag_magnitude > 0.1:  # 0.1 Tesla seems excessive for Earth's magnetic field
                self.get_logger().warn(f"Unreasonable magnetic field magnitude: {mag_magnitude}")
                return False
            
            # Check for NaN or infinite values
            if (not all(math.isfinite(v) for v in [
                    self.msg.imu.orientation.x, 
                    self.msg.imu.orientation.y, 
                    self.msg.imu.orientation.z, 
                    self.msg.imu.orientation.w]) or
                not all(math.isfinite(v) for v in [
                    self.msg.imu.linear_acceleration.x, 
                    self.msg.imu.linear_acceleration.y, 
                    self.msg.imu.linear_acceleration.z]) or
                not all(math.isfinite(v) for v in [
                    self.msg.imu.angular_velocity.x, 
                    self.msg.imu.angular_velocity.y, 
                    self.msg.imu.angular_velocity.z]) or
                not all(math.isfinite(v) for v in [
                    self.msg.mag_field.magnetic_field.x, 
                    self.msg.mag_field.magnetic_field.y, 
                    self.msg.mag_field.magnetic_field.z])):
                self.get_logger().warn("NaN or infinite values detected in sensor data")
                return False
            
            return True
            
        except Exception as e:
            self.get_logger().error(f"Error during sensor data validation: {e}")
            return False

def main(args=None):
    rclpy.init(args=args)
    minimal_publisher = MinimalPublisher()
    rclpy.spin(minimal_publisher)
    minimal_publisher.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()