
import cv2

for i in range(6):
    print(f"\nChecking camera index {i}...")

    cap = cv2.VideoCapture(i)

    if cap.isOpened():
        ret, frame = cap.read()

        if ret:
            print(f"CAMERA {i}: SUCCESS")
            cv2.imshow(f"Camera {i}", frame)
            cv2.waitKey(2000)
            cv2.destroyAllWindows()
        else:
            print(f"CAMERA {i}: Cannot read image")
    else:
        print(f"CAMERA {i}: Not available")

    cap.release()

print("SCAN COMPLETED!")
