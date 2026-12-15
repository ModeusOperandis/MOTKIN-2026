
import pyrealsense2 as rs
import numpy as np
import cv2

# Create a pipeline
pipeline = rs.pipeline()

# Configure streams
config = rs.config()

config.enable_stream(
    rs.stream.depth,
    640, 480,
    rs.format.z16,
    90
)

config.enable_stream(
    rs.stream.color,
    640, 480,
    rs.format.bgr8,
    90
)

try:
    pipeline.start(config)

    while True:
        frames = pipeline.wait_for_frames()

        depth_frame = frames.get_depth_frame()
        color_frame = frames.get_color_frame()

        if not depth_frame or not color_frame:
            continue

        depth_image = np.asanyarray(depth_frame.get_data())
        color_image = np.asanyarray(color_frame.get_data())


        hsv = cv2.cvtColor(color_image, cv2.COLOR_BGR2HSV)

        # color range
        lower_green = np.array([35, 80, 60])
        upper_green = np.array([90, 255, 255])

        # Create mask
        mask = cv2.inRange(hsv, lower_green, upper_green)
        mask_color = cv2.cvtColor(mask, cv2.COLOR_GRAY2BGR)




        # Etape 3 : Centre de la balle Yves ZENG
        contours, _ = cv2.findContours(
            mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE
                                        )


        # Filtrage des petits contours
        contours = [c for c in contours if cv2.contourArea(c) > 50]
        
        if len(contours) > 0:
            contour = max(contours, key=cv2.contourArea)

            (x, y), radius = cv2.minEnclosingCircle(contour)

            x = int(x)
            y = int(y)

            cv2.circle(color_image, (x, y), 3, (0, 0, 255), -1)
            cv2.circle(color_image, (x, y), int(radius), (0, 0, 255), 2)
            cv2.circle(mask_color, (x, y), 3, (0, 0, 255), -1)
            cv2.circle(mask_color, (x, y), int(radius), (0, 0, 255), 2)


            #Pour mettre des coordonnées sur l'image
            cv2.putText(color_image, f"x = {x}, y = {y}",
            (10, 30), cv2.FONT_HERSHEY_SIMPLEX,
            0.7, (0, 0, 255), 2)



        # Display images
        cv2.imshow("RGB", color_image)
        cv2.imshow("Depth", depth_image)
        cv2.imshow("Green Mask", mask_color)

        cv2.waitKey(1)

except KeyboardInterrupt:
    print("\nArrêt demandé")

finally:
    pipeline.stop()
    cv2.destroyAllWindows()

