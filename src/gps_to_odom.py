#!/usr/bin/env python3
import rospy
from sensor_msgs.msg import NavSatFix
from nav_msgs.msg import Odometry
import math

class GpsToOdom:
    def __init__(self):
        rospy.init_node('gps_to_odom_node')
        self.pub = rospy.Publisher('/gps/odom', Odometry, queue_size=10)
        self.sub = rospy.Subscriber('/navsat/fix', NavSatFix, self.gps_callback)
        
        # Ponto de origem para referencial local (0, 0)
        self.origin_lat = None
        self.origin_lon = None
        
        # Raio medio da Terra em metros
        self.R = 6378137.0

    def gps_callback(self, msg):
        # Ignora as mensagens se o GPS não tiver sinal (status < 0)
        if msg.status.status < 0:
            return

        if self.origin_lat is None:
            self.origin_lat = msg.latitude
            self.origin_lon = msg.longitude
            rospy.loginfo("Origem do GPS definida para: Lat %f, Lon %f", self.origin_lat, self.origin_lon)
            
        # Conversão simples por projeção equirretangular
        # Essa aproximação funciona muito bem para distâncias curtas (como o laboratório)
        d_lat = math.radians(msg.latitude - self.origin_lat)
        d_lon = math.radians(msg.longitude - self.origin_lon)
        
        lat_rad = math.radians(self.origin_lat)
        
        x = self.R * d_lon * math.cos(lat_rad)
        y = self.R * d_lat
        
        odom = Odometry()
        odom.header.stamp = msg.header.stamp
        odom.header.frame_id = "odom"
        odom.child_frame_id = msg.header.frame_id
        
        odom.pose.pose.position.x = x
        odom.pose.pose.position.y = y
        odom.pose.pose.position.z = 0.0
        
        # Como o GPS não dá orientação, definimos como neutra
        odom.pose.pose.orientation.x = 0.0
        odom.pose.pose.orientation.y = 0.0
        odom.pose.pose.orientation.z = 0.0
        odom.pose.pose.orientation.w = 1.0
        
        # Preencher as covariâncias de x e y baseadas na precisão do GPS
        # O vetor position_covariance tem tamanho 9: [x, 0, 0, 0, y, 0, 0, 0, z]
        if msg.position_covariance[0] > 0:
            odom.pose.covariance[0] = msg.position_covariance[0]
            odom.pose.covariance[7] = msg.position_covariance[4]
        else:
            odom.pose.covariance[0] = 1.0
            odom.pose.covariance[7] = 1.0
            
        # O restante das covariâncias (z e orientações) vamos deixar com erro alto
        odom.pose.covariance[14] = 99999.0 # z
        odom.pose.covariance[21] = 99999.0 # roll
        odom.pose.covariance[28] = 99999.0 # pitch
        odom.pose.covariance[35] = 99999.0 # yaw
        
        self.pub.publish(odom)

if __name__ == '__main__':
    try:
        node = GpsToOdom()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass
