from perceive import initPerceive, detectParkingSpace, destroyPerceive
from contour import draw_parking_rectangles_bev
import cv2


cx = initPerceive()

while True:
    rectangles, bev = detectParkingSpace(cx)

    debug_bev = draw_parking_rectangles_bev(
        bev,
        rectangles,
    )


    cv2.imshow("edges", debug_bev)

    key = cv2.waitKey(1) & 0xFF

    # Press 'q' on the keyboard to exit the loop
    if key == ord("q"):
        break


destroyPerceive(cx)
