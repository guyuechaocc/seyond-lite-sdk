import seyond_driver
import threading

def print_point_cloud_info(cloud: seyond_driver.LidarPointCloud):
    print(f"========= Point Cloud Info =========")
    print(f"Index: {cloud.index}")
    print(f"Timestamp: {cloud.timestamp:.6f} (s)")
    print(f"Points Num: {cloud.pointsNum()}")
    print(f"First 3 Points:")
    for i in range(min(3, cloud.pointsNum())):
        point = cloud.points[i]
        print(f"  Point {i}: x: {point.x:.3f}, y: {point.y:.3f}, z: {point.z:.3f}, intensity: {point.intensity}, timestamp: {point.timestamp:.6f}")
    print(f"====================================\n")

def packet_copyback_thread(driver: seyond_driver.LidarDriver):
    try:
        while True:
            packet = driver.getPacketCopy()  # packet: bytes
            if packet is not None:
                if len(packet) > 0:
                    print(f"Packet length: {len(packet)}")
                    pass
                elif driver.isSourceExitRecv():
                    print("Source exit, thread exiting")
                    break
    except KeyboardInterrupt:
        print("Ctrl-C caught, stopping...")

def main():
    # (1) Create the driver parameters
    driver_param = seyond_driver.DriverParam()
    driver_param.source_param.source_ip = "172.168.1.10"
    driver_param.source_param.source_port = 8010

    # (2) Create the driver
    driver = seyond_driver.LidarDriver()

    # (3) Initialize the driver
    init_success = driver.init(driver_param)
    if not init_success:
        return

    # Optional: register packet copyback callback
    # driver.regPacketCopyCallbackback()
    # packet_thread = threading.Thread(target=packet_copyback_thread, args=(driver,))
    # packet_thread.daemon = True
    # packet_thread.start()

    # (4) Start the driver
    driver.start()

    try:
        while True:
            point_cloud = driver.getPointCloudCopy()
            
            if point_cloud is None:
                if driver.isSourceExitRecv():
                    print("Source exit")
                    break
                continue

            if point_cloud.pointsNum() > 0:
                print_point_cloud_info(point_cloud)
    except KeyboardInterrupt:
        print("Ctrl-C caught, stopping...")



if __name__ == "__main__":
    main()
