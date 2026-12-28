#!/usr/bin/env python3
import rospy
from sensor_pkg.msg import barometer
import board
import busio
import adafruit_bmp3xx

def main():
  
  rospy.init_node("barometer_node")
  pub = rospy.Publisher("/baro",barometer,queue_size=5)
  rospy.loginfo("Baro data has been started..")

    
  i2c = busio.I2C(sda=board.SDA,scl=board.SCL)
  bmp = adafruit_bmp3xx.BMP3XX_I2C(i2c,address=0x77)
  
  bmp.pressure_oversampling = 32
  bmp.temperature_oversampling = 2   
  bmp.ord = 0
  rate = rospy.Rate(30)
  msg = barometer()
  
  while not rospy.is_shutdown():
      msg.header.stamp = rospy.Time.now()
      msg.header.frame_id = "baro_link"
      pressure = bmp.pressure
      temperature = bmp.temperature
      altitude = bmp.altitude
      
      msg.pressure = pressure
      msg.temperature = temperature
    #   msg.altitude = 44330 * (1.0 - (pressure / 1013.25) ** 0.1903)
      msg.altitude = altitude
      # print(f"Pressure is  {pressure}")

      pub.publish(msg)
      rate.sleep()

if __name__ == "__main__":
    try:
        main() 
    except rospy.ROSInterruptException:
       pass       
