
import serial
import pyautogui
import time

ser = serial.Serial("COM10", 115200, timeout=0.1)

pyautogui.PAUSE = 0

deadzone = 7.5
sensitivity = 1.0

last_left = 0
last_right = 0
last_packet = time.monotonic()


def calculate_speed(angle):
    if abs(angle) <= deadzone:
        return 0

    speed = (abs(angle) - deadzone) * sensitivity

    return int(speed if angle > 0 else -speed)


try:
    while True:

        data = ser.readline().decode(
            "utf-8", errors="ignore"
        ).strip()

        # 解析 UART 五筆資料
        try:
            r, p, left, right, sens = map(
                int, data.split(",")
            )

            if left not in (0, 1) or right not in (0, 1):
                raise ValueError

            if not 50 <= sens <= 300:
                raise ValueError

        except ValueError:
            # 通訊中斷保護
            if time.monotonic() - last_packet > 0.3:
                if last_left:
                    pyautogui.mouseUp(button="left")
                    last_left = 0

                if last_right:
                    pyautogui.mouseUp(button="right")
                    last_right = 0

            continue

        last_packet = time.monotonic()

        roll = r / 100.0
        pitch = p / 100.0

        # ADC 可變電阻控制靈敏度
        sensitivity = sens / 50.0

        # 計算滑鼠位移
        dx = calculate_speed(roll)
        dy = -calculate_speed(pitch)

        # 左鍵控制
        if left == 1 and last_left == 0:
            pyautogui.mouseDown(button="left")

        elif left == 0 and last_left == 1:
            pyautogui.mouseUp(button="left")

        # 右鍵控制
        if right == 1 and last_right == 0:
            pyautogui.mouseDown(button="right")

        elif right == 0 and last_right == 1:
            pyautogui.mouseUp(button="right")

        # 記錄上一次按鈕狀態
        last_left = left
        last_right = right

        # 滑鼠移動
        if dx != 0 or dy != 0:
            pyautogui.moveRel(dy, -dx)

except KeyboardInterrupt:
    pass

finally:
    pyautogui.FAILSAFE = False

    try:
        pyautogui.mouseUp(button="left")
        pyautogui.mouseUp(button="right")
    finally:
        ser.close()
        pyautogui.FAILSAFE = True
