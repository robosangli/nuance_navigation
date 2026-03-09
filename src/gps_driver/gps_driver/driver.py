import rclpy, utm, time, calendar, serial

from rclpy.node import Node
from custom_msg.msg import Customgps
from std_msgs.msg import Header
from builtin_interfaces.msg import Time


class MinimalPublisher(Node):

    def __init__(self):
        super().__init__('minimal_publisher')

        # declare 'serial_port' parameter with default value
        self.declare_parameter('serial_port', '/dev/ttyUSB0')
        serialPortAddr = self.get_parameter('serial_port').get_parameter_value().string_value

        self.get_logger().info(f'Using serial port: {serialPortAddr}')      # utilizing f-strings (formatted-string literals) for inline expression evaluation

        self.publisher_ = self.create_publisher(Customgps, '/gps', 10)

        self.msg = Customgps()
        self.msg.header = Header()
        self.msg.header.frame_id = 'GPS1_Frame'
        self.UTC = None
        self.LatitudeDir = None
        self.LongitudeDir = None

        # TODO: Replace with serial read later
        #Stuff you will do only when the script is first run:
        # OK to hardcode for now, but eventually your launch file should handle this
        # serialPortAddr = '/dev/pts/5'                                   # serial port hardcoded from sensor emulator
        # serialPortAddr = '/dev/ttyUSB0'
        self.serialPort = serial.Serial(serialPortAddr, 4800, timeout=0.1) #This line opens the port

        timer_period = 1  # seconds (since the GPS puck has 1Hz)
        self.timer = self.create_timer(timer_period, self.publish_msg)

    def isGPGGAinString(self, inputString):
        if inputString.startswith("$GPGGA"):        # check with input string
            return 1
        else:
            return 0

    # helper function
    def read_gps_string(self):
        #Stuff you will do in a loop to read the incoming GPGGA datat:
        if self.serialPort.in_waiting > 0:
            # Read available data
            inputString = self.serialPort.readline().decode('utf-8')
            if self.isGPGGAinString(inputString):       # only returns GPGGA strings
                return inputString
        return None
        # return '$GPGGA,202530.00,5109.0262,N,11401.8407,W,5,40,0.5,1097.36,M,-17.00,M,18,TSTR*61'

    # helper function
    def gpggaStringSplit(self, inputString):              # split gpggaRead into its components
        gpggaSplit = inputString.split(',')
        if len(gpggaSplit) < 10:
            self.get_logger().warn("Incomplete GPGGA sentence")
            return
        
        # safety check for NaN or bad value from GPS
        fix_quality = int(gpggaSplit[6])
        if fix_quality < 1:
            self.get_logger().warn("No valid GPS fix.")
            return
        
        try:
            self.UTC = float(gpggaSplit[1])                 # float
            self.raw_latitude = gpggaSplit[2]               # raw latitude (string)
            self.LatitudeDir = gpggaSplit[3]                # string
            self.raw_longitude = gpggaSplit[4]              # raw longitude (string)
            self.LongitudeDir = gpggaSplit[5]               # string
            self.msg.hdop = float(gpggaSplit[8])            # float
            self.msg.altitude = float(gpggaSplit[9])        # float
            self.msg.gpgga_read = str(inputString)          # string

            # ensure directions are valid
            if self.LatitudeDir not in {'N', 'S'} or self.LongitudeDir not in {'E', 'W'}:
                self.get_logger().warn(f"Invalid directions: {self.LatitudeDir}, {self.LongitudeDir}")
                self.LatitudeDir = None
                self.LongitudeDir = None

        except ValueError as e:
            self.get_logger().warn(f"Malformed GPGGA values: {e}")
    
    # helper function
    def degMinstoDegDec(self, LatOrLong, is_Longitude=False):                 # converting from DDmm.mm to DD.dddd
        # defensive check
        str_LatOrLong = str(LatOrLong)
        if not str_LatOrLong.replace('.', '', 1).isdigit() or len(str_LatOrLong) < 4:
            raise ValueError(f"Invalid GPS value: '{str_LatOrLong}'")


        if is_Longitude:                            # since Lat is DDmm.mm & Long is DDDmm.mm
            deg = float(str_LatOrLong[:3])         # Replace 0 with a line of code that gets just the degrees from LatOrLong
            mins = float(str_LatOrLong[3:])        # Replace 0 with a line of code that gets just the minutes from LatOrLong

        else:
            deg = float(str_LatOrLong[:2])
            mins = float(str_LatOrLong[2:])
        degDec = (mins/60)                          # Replace 0 with a line of code that converts minutes to decimal degrees
        return (deg+degDec)

    #helper function
    def LatLongSignConvention(self, LatOrLong, LatOrLongDir):  # sign conventions from dir value
        if LatOrLongDir == "W" or LatOrLongDir == "S":               # Negative value
            LatOrLong = -LatOrLong
        return LatOrLong

    # helper functions
    def convertToUTM(self, LatitudeStr, LatitudeDir, LongitudeStr, LongitudeDir):
        if None in [LatitudeStr, LatitudeDir, LongitudeStr, LongitudeDir]:
            self.get_logger().warn("Latitude, Longitude, or their directions are missing.")
            return
        
        try:
            LatitudeSigned = self.LatLongSignConvention(self.degMinstoDegDec(LatitudeStr, is_Longitude=False), LatitudeDir)
            LongitudeSigned = self.LatLongSignConvention(self.degMinstoDegDec(LongitudeStr, is_Longitude=True), LongitudeDir)
            # self.get_logger().debug(f"Converting to UTM: lat={LatitudeSigned}, lon={LongitudeSigned}")
            UTMVals = utm.from_latlon(LatitudeSigned, LongitudeSigned)
            self.msg.utm_easting = float(UTMVals[0])
            self.msg.utm_northing = float(UTMVals[1])
            self.msg.zone = int(UTMVals[2])
            self.msg.letter = str(UTMVals[3])
            self.msg.latitude = LatitudeSigned
            self.msg.longitude = LongitudeSigned
            # self.get_logger().info(
            # f"UTM converted: lat={LatitudeSigned}, lon={LongitudeSigned}, "
            # f"easting={self.msg.utm_easting}, northing={self.msg.utm_northing}, "
            # f"zone={self.msg.zone}, letter={self.msg.letter}")

        except Exception as e:
            self.get_logger().warn(f"Error in UTM conversion: {e}")

    # helper functions
    def UTCtoUTCEpoch(self, UTC):
        h = UTC // 10000
        m = (UTC % 10000) // 100
        s = UTC % 100
        UTCinSecs =  (h * 3600) + (m * 60) + s      # Replace with a line that converts the UTC float in hhmmss.ss to seconds as a float
        TimeSinceEpoch = time.time()                # Replace with a 1-line method to get time since epoch
        
        # utc_now = time.gmtime(TimeSinceEpoch)
        # calendar.timegm() uses utc time & time.mktime uses local time which might have timezones
        # TimeSinceEpochBOD = calendar.timegm((utc_now.tm_year, utc_now.tm_mon, utc_now.tm_mday, 0, 0, 0, 0, 0, 0))# Use the time since epoch to get the time since epoch *at the beginning of the day*
        
        TimeSinceEpochBOD = TimeSinceEpoch - (TimeSinceEpoch % 86400)
        CurrentTime = TimeSinceEpochBOD + UTCinSecs
        CurrentTimeSec = int(CurrentTime) #Replace with a 1-line calculation to get total seconds as an integer
        self.msg.header.stamp.sec = CurrentTimeSec
        self.msg.header.stamp.nanosec = int((CurrentTime - CurrentTimeSec)* 1e9) # Replace with a 1-line calculation to get remaining nanoseconds as an integer (between CurrentTime and CurrentTimeSec )


    def publish_msg(self):
        # Read string & update the message
        stringReadfromPort = str(self.read_gps_string())
        if stringReadfromPort:
            self.gpggaStringSplit(stringReadfromPort)

            # defensive check
            if self.UTC is not None and self.LatitudeDir and self.LongitudeDir:
                try:
                    self.UTCtoUTCEpoch(self.UTC)
                    self.convertToUTM(self.raw_latitude, self.LatitudeDir, self.raw_longitude, self.LongitudeDir)

                    self.publisher_.publish(self.msg)

                    self.get_logger().info('Publishing: Header frame_id:%s, Header Stamp (s):%d, Header Stamp (ns):%d, ' \
                    'Latitude:%f, Longitude:%f, Altitude:%f, Easting:%f, Northing:%f, Zone:%d, Letter:%s, HDOP:%f, GPGGA_Read:%s' % 
                    (self.msg.header.frame_id, self.msg.header.stamp.sec, self.msg.header.stamp.nanosec, self.msg.latitude, 
                    self.msg.longitude, self.msg.altitude, self.msg.utm_easting, self.msg.utm_northing, self.msg.zone, self.msg.letter, 
                    self.msg.hdop, self.msg.gpgga_read))
                except Exception as e:
                    self.get_logger().error(f"Failed to publish GPS message: {e}")
            else:
                self.get_logger().warn("GPS data incomplete, skipping publish.")
        else:
            self.get_logger().warn("No GPGGA sentence read from serial.")


def main(args=None):
    rclpy.init(args=args)

    minimal_publisher = MinimalPublisher()

    rclpy.spin(minimal_publisher)

    # Destroy the node explicitly
    # (optional - otherwise it will be done automatically
    # when the garbage collector destroys the node object)
    minimal_publisher.destroy_node()
    rclpy.shutdown()



if __name__ == '__main__':
    main()

# from builtin_interfaces.msg import Time

# msg = GpsData()
# msg.header.stamp = node.get_clock().now().to_msg()
# msg.header.frame_id = "gps_link"
