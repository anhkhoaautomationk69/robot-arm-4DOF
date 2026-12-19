
import cv2
import numpy as np
import time
import serial   # pip install pyserial

# ==========================================================================
# Ban nay = camera_detect_color_code.py (giu NGUYEN phan nhan dien mau)
#          + phan [ROBOT] gui toa do vat cho STM32F411 BlackPill (project CubeIDE RobotArm_4DOF).
# STM32 nhan "V <MAU> <center_x> <center_y>", tu doi pixel -> mm (homography),
# tinh IK atan2, noi suy quintic va gap / dat vao o cua mau do, roi tra "DONE".
#
# Phim: P = gap 1 vat | A = tu dong gap het | H = ve home | S = dung | Q = thoat
# ==========================================================================

# ==========================================
# 1. CAMERA CONFIGURATION
# ==========================================

CAMERA_INDEX = 0  # USB Camera is index 0  (dung findcam.py de tim index)

cap = cv2.VideoCapture(CAMERA_INDEX)

if not cap.isOpened():
    print("ERROR: Cannot open USB Camera!")
    exit()

# Camera resolution
cap.set(cv2.CAP_PROP_FRAME_WIDTH, 1280)
cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 720)

print("USB CAMERA CONNECTED!")
print("Color detection started!")
print("Press Q to quit.")

# ==========================================
# [ROBOT] SERIAL CONFIGURATION
# ==========================================

SERIAL_PORT = "COM5"   # cong USB Serial Device cua BlackPill (Device Manager). None = chi nhan dien, khong noi robot
BAUD = 115200
AUTO_PICK = False      # True = tu dong gap het cac vat khi bat dau
IGNORE_PX = 40         # bo qua vat cach diem da bi tu choi < IGNORE_PX pixel
SETTLE_S = 1.0         # cho anh on dinh sau moi lan robot xong (webcam con giu khung hinh cu)

robot = None
if SERIAL_PORT:
    try:
        robot = serial.Serial(SERIAL_PORT, BAUD, timeout=0)
        print("ROBOT: connecting to", SERIAL_PORT, "...")
        time.sleep(2.5)                  # cho cong COM on dinh roi xoa du lieu cu
        robot.reset_input_buffer()
        robot.write(b"A\n")              # bat servo
        time.sleep(0.2)
        robot.write(b"H\n")              # ve home
        print("ROBOT CONNECTED!")
    except Exception as e:
        print("ROBOT: khong mo duoc cong", SERIAL_PORT, "->", e)
        print("ROBOT: chi chay nhan dien mau.")
        robot = None

rx_buf = b""
robot_busy = robot is not None     # dang ve home luc khoi dong
auto_pick = AUTO_PICK
ignore_points = []                 # (cx, cy) robot tu choi (ngoai tam voi / da nam trong o dat)
current_target = None
ready_time = 0.0                   # chi gui lenh moi sau thoi diem nay
robot_status = "ROBOT: P = gap 1 vat | A = tu dong | H = home | S = dung"


def robot_lines():
    """doc cac dong STM32 gui ve (khong chan chuong trinh)"""
    global rx_buf
    out = []
    if robot is None:
        return out
    rx_buf += robot.read(1024)
    while b"\n" in rx_buf:
        line, rx_buf = rx_buf.split(b"\n", 1)
        line = line.decode(errors="ignore").strip()
        if line:
            print("STM32:", line)
            out.append(line)
    return out


def robot_send(cmd):
    print("SEND:", cmd)
    robot.write((cmd + "\n").encode())


# ==========================================
# 2. COLOR CONFIGURATION - HSV
# ==========================================

colors = {
    "BLUE": {
        "lower": np.array([90, 70, 50]),
        "upper": np.array([135, 255, 255]),
        "draw": (255, 0, 0)
    },

    "RED": {
        "lower1": np.array([0, 100, 70]),
        "upper1": np.array([10, 255, 255]),
        "lower2": np.array([170, 100, 70]),
        "upper2": np.array([180, 255, 255]),
        "draw": (0, 0, 255)
    },

    "GREEN": {
        "lower": np.array([35, 60, 50]),
        "upper": np.array([85, 255, 255]),
        "draw": (0, 255, 0)
    },

    "YELLOW": {
        "lower": np.array([18, 80, 80]),
        "upper": np.array([35, 255, 255]),
        "draw": (0, 255, 255)
    }
}

# ==========================================
# 3. IMAGE PROCESSING CONFIGURATION
# ==========================================

kernel = np.ones((3, 3), np.uint8)

MIN_AREA = 1500

# ==========================================
# 4. MAIN LOOP
# ==========================================

while True:

    ret, frame = cap.read()

    if not ret:
        print("ERROR: Cannot read camera frame!")
        break

    # Convert BGR to HSV
    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)

    detected_objects = []

    # ======================================
    # 5. DETECT EACH COLOR
    # ======================================

    for name, data in colors.items():

        # Create color mask
        if name == "RED":

            mask1 = cv2.inRange(
                hsv,
                data["lower1"],
                data["upper1"]
            )

            mask2 = cv2.inRange(
                hsv,
                data["lower2"],
                data["upper2"]
            )

            mask = cv2.bitwise_or(mask1, mask2)

        else:

            mask = cv2.inRange(
                hsv,
                data["lower"],
                data["upper"]
            )

        # Remove noise
        mask = cv2.morphologyEx(
            mask,
            cv2.MORPH_OPEN,
            kernel
        )

        mask = cv2.morphologyEx(
            mask,
            cv2.MORPH_CLOSE,
            kernel
        )

        # Find contours
        contours, _ = cv2.findContours(
            mask,
            cv2.RETR_EXTERNAL,
            cv2.CHAIN_APPROX_SIMPLE
        )

        # ==================================
        # 6. OBJECT POSITION DETECTION
        # ==================================

        for contour in contours:

            area = cv2.contourArea(contour)

            if area < MIN_AREA:
                continue

            # Bounding box
            x, y, w, h = cv2.boundingRect(contour)

            # Calculate centroid
            M = cv2.moments(contour)

            if M["m00"] == 0:
                continue

            cx = int(M["m10"] / M["m00"])
            cy = int(M["m01"] / M["m00"])

            # Store detected object
            detected_objects.append({
                "color": name,
                "center_x": cx,
                "center_y": cy,
                "area": int(area)
            })

            # Draw bounding box
            cv2.rectangle(
                frame,
                (x, y),
                (x + w, y + h),
                data["draw"],
                2
            )

            # Draw center point
            cv2.circle(
                frame,
                (cx, cy),
                5,
                (255, 255, 255),
                -1
            )

            # Display label
            label = f"{name} ({cx}, {cy})"

            cv2.putText(
                frame,
                label,
                (x, max(y - 10, 20)),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.65,
                data["draw"],
                2
            )

        # ==================================
        # 7. DISPLAY MASK
        # ==================================

        cv2.imshow(name + " Mask", mask)

    # ======================================
    # 8. DISPLAY OBJECT INFORMATION
    # ======================================

    print("\nDetected objects:")

    for obj in detected_objects:

        print(
            f'{obj["color"]} | '
            f'X: {obj["center_x"]} px | '
            f'Y: {obj["center_y"]} px | '
            f'Area: {obj["area"]} px'
        )

    # ======================================
    # [ROBOT] 8b. NHAN KET QUA TU STM32
    # ======================================

    for line in robot_lines():
        if line.startswith("DONE"):
            robot_busy = False
            ready_time = time.time() + SETTLE_S
            robot_status = "ROBOT: xong. P = vat tiep | A = tu dong"
        elif "ERR" in line or line.startswith("STOP"):
            robot_busy = False
            ready_time = time.time() + SETTLE_S
            if current_target is not None:       # vat nay robot khong gap duoc -> bo qua
                ignore_points.append((current_target["center_x"], current_target["center_y"]))
            robot_status = "ROBOT: " + line

    # vat con lai robot co the gap (bo qua diem da bi tu choi), vat lon nhat truoc
    targets = [o for o in detected_objects
               if all(abs(o["center_x"] - u) + abs(o["center_y"] - v) > IGNORE_PX for u, v in ignore_points)]
    targets.sort(key=lambda o: -o["area"])

    if robot is not None:
        cv2.putText(frame, ("ROBOT DANG CHAY" if robot_busy else robot_status) +
                    ("  [AUTO]" if auto_pick else ""), (10, 30),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 255) if robot_busy else (0, 128, 0), 2)

    # Display camera
    cv2.imshow("ROBOT CAMERA - COLOR DETECTION", frame)

    # ======================================
    # 9. EXIT + [ROBOT] PHIM DIEU KHIEN
    # ======================================

    key = cv2.waitKey(1) & 0xFF

    if key == ord('q'):
        break

    if robot is not None:
        if key == ord('s'):
            robot_send("S")
            robot_busy, auto_pick = False, False
        elif key == ord('h') and not robot_busy:
            robot_send("H")
            robot_busy = True
        elif key == ord('a'):
            auto_pick = not auto_pick

        if (key == ord('p') or auto_pick) and not robot_busy and time.time() >= ready_time:
            if targets:
                current_target = targets[0]
                robot_send(f'V {current_target["color"]} '
                           f'{current_target["center_x"]} {current_target["center_y"]}')
                robot_busy = True
                robot_status = "ROBOT: dang gap " + current_target["color"]
            elif auto_pick:
                auto_pick = False
                robot_status = "ROBOT: het vat co the gap"
                print(robot_status)

# ==========================================
# 10. RELEASE RESOURCES
# ==========================================

if robot is not None:
    robot.write(b"H\n")
    robot.close()

cap.release()
cv2.destroyAllWindows()

print("PROGRAM STOPPED!")
