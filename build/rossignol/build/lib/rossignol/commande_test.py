import rclpy
import math
from rclpy.node import Node
from std_msgs.msg import String
from std_msgs.msg import Float32
import serial, time


# ser = serial.Serial("/dev/ttyACM0", 115200)        

class Commande_test (Node) :
    def __init__ (self) :
        super().__init__('commande_test')
        self.cg = 0
        self.cd = 0
        self.publisher = self.create_publisher(String, 'commande_roue', 10)
        self.sub_rfnn_left = self.create_subscription(Float32, 'rfnn/cmd_left', self.cb_rfnn_left, 10)
        self.sub_rfnn_right = self.create_subscription(Float32, 'rfnn/cmd_right', self.cb_rfnn_right, 10)
        self.sub_calib = self.create_subscription(String, 'calibration', self.calib_cb, 10)

    def cb_rfnn_left(self, msg) :
        out = msg.data
        self.cg = out/0.008

    def cb_rfnn_right(self, msg) :
        out = msg.data
        self.cd = out/0.008
        
    def timer_callback(self) :
        msg = String()
        if not math.isfinite(self.cg) or not math.isfinite(self.cd):
            self.get_logger().error(
                "Commande RFNN non finie, arrêt des deux roues",
                throttle_duration_sec=1.0,
            )
            self.cg = 0.0
            self.cd = 0.0

        if self.cg > 100 :
            self.cg = 100
        if self.cd > 100 :
            self.cd = 100

        msg.data = f"{int(self.cg)},{int(self.cd)}"
        # ser.write(f"{int(self.cg)},{int(self.cd)}\n".encode())

        self.publisher.publish(msg)

    def calib_cb(self, msg) : 
        time.sleep(2) 
        self.timer = self.create_timer(0.01, self.timer_callback)



def main():
    rclpy.init()
    node = Commande_test()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()