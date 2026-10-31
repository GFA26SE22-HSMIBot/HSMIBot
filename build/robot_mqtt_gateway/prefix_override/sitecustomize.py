import sys
if sys.prefix == '/usr':
    sys.real_prefix = sys.prefix
    sys.prefix = sys.exec_prefix = '/home/hau/Documents/SEP490/HSMIBot/install/robot_mqtt_gateway'
