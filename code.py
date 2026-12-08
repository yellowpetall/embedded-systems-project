import RPi.GPIO as GPIO
import time
import os
import fcntl
from collections import deque

# =====================================================================
# 1. KONFÝGÜRASYON, PIN TANIMLARI VE GRAF MODELÝ
# =====================================================================

GPIO.setmode(GPIO.BCM)
GPIO.setwarnings(False)

# I2C LCD Ayarlarý (0x27 çalýþmazsa 0x3f yapýn)
I2C_ADDR = 0x27
I2C_BUS = 1
I2C_SLAVE = 0x0703

LCD_CHR = 1
LCD_CMD = 0
LCD_LINE_1 = 0x80
LCD_LINE_2 = 0xC0
LCD_BACKLIGHT = 0x08
ENABLE = 0b00000100

# Kapý Sensörü ve Servo Pinleri
GATE_TRIG_PIN = 23       # Fiziksel Pin 16
GATE_ECHO_PIN = 24       # Fiziksel Pin 18
SERVO_PIN = 18           # Fiziksel Pin 12

# Park Sensörleri Ortak Trigger Pini
PARK_SHARED_TRIG = 25    # Fiziksel Pin 22

# Park Yerleri Donaným Tanýmlarý
parking_spots = {
    "SOL_1": {
        "echo_pin": 17,           # Fiziksel Pin 11
        "red_led_pin": 4,         # Fiziksel Pin 7
        "green_led_pin": 5,       # Fiziksel Pin 29
        "is_occupied": False,
        "detect_start_time": None,
        "exit_start_time": None
    },
    "SAG_1": {
        "echo_pin": 27,           # Fiziksel Pin 13
        "red_led_pin": 14,        # Fiziksel Pin 8
        "green_led_pin": 6,       # Fiziksel Pin 31
        "is_occupied": False,
        "detect_start_time": None,
        "exit_start_time": None
    },
    "SOL_2": {
        "echo_pin": 22,           # Fiziksel Pin 15
        "red_led_pin": 15,        # Fiziksel Pin 10
        "green_led_pin": 13,      # Fiziksel Pin 33
        "is_occupied": False,
        "detect_start_time": None,
        "exit_start_time": None
    },
    "SAG_2": {
        "echo_pin": 16,           # Fiziksel Pin 36 (Güncellendi)
        "red_led_pin": 12,        # Fiziksel Pin 32
        "green_led_pin": 19,      # Fiziksel Pin 35
        "is_occupied": False,
        "detect_start_time": None,
        "exit_start_time": None
    }
}

# Otopark Topolojisi (Yönlü Graf / Komþuluk Listesi)
PARKING_GRAPH = {
    "GATE":  ["SOL_1", "SAG_1"],
    "SOL_1": ["SOL_2"],
    "SAG_1": ["SAG_2"],
    "SOL_2": [],
    "SAG_2": []
}

# Eþik ve Zamanlama Deðerleri
MAX_SENSOR_RANGE_CM = 7.0       # Sensörlerin maksimum okuma sýnýrý
MIN_SENSOR_RANGE_CM = 0.5       # 2 cm kör nokta dalgalanmalarýný tolere eden alt sýnýr
GATE_DETECT_DISTANCE_CM = 5.0   # Kapýda araç algýlama mesafesi (maks 5 cm)
SPOT_OCCUPIED_DIST_CM = 6.0     # Park yerinde araç var sayýlma mesafesi
PARK_CONFIRM_SECONDS = 5.0      # Park edildi sayýlmasý için bekleme süresi
EXIT_CONFIRM_SECONDS = 2.0      # Anlýk hatalý okumalarý önleyen çýkýþ onay süresi

# Durum Deðiþkenleri
gate_is_open = False
guiding_spot_id = None
last_lcd_text = ("", "")
i2c_fd = None


# =====================================================================
# 2. PAKETSÝZ I2C LCD FONKSÝYONLARI
# =====================================================================

def i2c_write_byte(data):
    os.write(i2c_fd, bytes([data]))

def lcd_toggle_enable(bits):
    time.sleep(0.0005)
    i2c_write_byte(bits | ENABLE)
    time.sleep(0.0005)
    i2c_write_byte(bits & ~ENABLE)
    time.sleep(0.0005)

def lcd_byte(bits, mode):
    bits_high = mode | (bits & 0xF0) | LCD_BACKLIGHT
    bits_low = mode | ((bits << 4) & 0xF0) | LCD_BACKLIGHT
    i2c_write_byte(bits_high)
    lcd_toggle_enable(bits_high)
    i2c_write_byte(bits_low)
    lcd_toggle_enable(bits_low)

def lcd_init():
    global i2c_fd
    i2c_fd = os.open(f"/dev/i2c-{I2C_BUS}", os.O_RDWR)
    fcntl.ioctl(i2c_fd, I2C_SLAVE, I2C_ADDR)
    lcd_byte(0x33, LCD_CMD)
    lcd_byte(0x32, LCD_CMD)
    lcd_byte(0x06, LCD_CMD)
    lcd_byte(0x0C, LCD_CMD)
    lcd_byte(0x28, LCD_CMD)
    lcd_byte(0x01, LCD_CMD)
    time.sleep(0.005)

def lcd_clear():
    lcd_byte(0x01, LCD_CMD)
    time.sleep(0.005)

def update_lcd(line1, line2):
    global last_lcd_text
    if (line1, line2) != last_lcd_text:
        msg1 = line1.ljust(16, " ")[:16]
        msg2 = line2.ljust(16, " ")[:16]
        lcd_byte(LCD_LINE_1, LCD_CMD)
        for char in msg1:
            lcd_byte(ord(char), LCD_CHR)
        lcd_byte(LCD_LINE_2, LCD_CMD)
        for char in msg2:
            lcd_byte(ord(char), LCD_CHR)
        last_lcd_text = (line1, line2)


# =====================================================================
# 3. ALGORÝTMÝK EN KISA YOL BULMA (BFS) VE DONANIM FONKSÝYONLARI
# =====================================================================

def find_nearest_spot_bfs(start_node="GATE"):
    """
    Breadth-First Search (BFS) ile kapýya en yakýn boþ park yerini
    ve o yere giden en kýsa LED güzergahýný dinamik olarak hesaplar.
    """
    queue = deque([(start_node, [])])
    visited = {start_node}

    while queue:
        current_node, path = queue.popleft()

        if current_node in parking_spots and not parking_spots[current_node]["is_occupied"]:
            return current_node, path

        for neighbor in PARKING_GRAPH.get(current_node, []):
            if neighbor not in visited:
                visited.add(neighbor)
                queue.append((neighbor, path + [neighbor]))

    return None, []


def setup_hardware():
    lcd_init()
    GPIO.setup(GATE_TRIG_PIN, GPIO.OUT)
    GPIO.setup(GATE_ECHO_PIN, GPIO.IN)
    GPIO.setup(PARK_SHARED_TRIG, GPIO.OUT)
    GPIO.output(GATE_TRIG_PIN, GPIO.LOW)
    GPIO.output(PARK_SHARED_TRIG, GPIO.LOW)

    for spot in parking_spots.values():
        GPIO.setup(spot["echo_pin"], GPIO.IN)
        GPIO.setup(spot["red_led_pin"], GPIO.OUT)
        GPIO.setup(spot["green_led_pin"], GPIO.OUT)
        GPIO.output(spot["red_led_pin"], GPIO.LOW)
        GPIO.output(spot["green_led_pin"], GPIO.LOW)

    GPIO.setup(SERVO_PIN, GPIO.OUT)
    servo = GPIO.PWM(SERVO_PIN, 50)
    servo.start(0)
    return servo


def measure_distance(trig_pin, echo_pin):
    GPIO.output(trig_pin, GPIO.HIGH)
    time.sleep(0.00001)
    GPIO.output(trig_pin, GPIO.LOW)

    timeout = time.time() + 0.02
    pulse_start = time.time()
    while GPIO.input(echo_pin) == 0:
        pulse_start = time.time()
        if pulse_start > timeout:
            return 999.0

    pulse_end = time.time()
    while GPIO.input(echo_pin) == 1:
        pulse_end = time.time()
        if pulse_end > timeout:
            return 999.0

    distance = round((pulse_end - pulse_start) * 17150, 2)
    if distance > MAX_SENSOR_RANGE_CM:
        return 999.0
    return distance


def set_servo_angle(servo, angle):
    duty = 2.5 + (angle / 18.0)
    GPIO.output(SERVO_PIN, True)
    servo.ChangeDutyCycle(duty)
    time.sleep(0.4)
    GPIO.output(SERVO_PIN, False)
    servo.ChangeDutyCycle(0)


def open_gate(servo):
    global gate_is_open
    if not gate_is_open:
        set_servo_angle(servo, 90)
        gate_is_open = True
        print("[KAPI] Açýldý.")


def close_gate(servo):
    global gate_is_open
    if gate_is_open:
        set_servo_angle(servo, 0)
        gate_is_open = False
        print("[KAPI] Kapandý.")


def turn_off_all_green_leds():
    for spot in parking_spots.values():
        GPIO.output(spot["green_led_pin"], GPIO.LOW)


def animate_path(led_path):
    """BFS'in ürettiði güzergah üzerindeki yeþil LED'leri sýrayla yakar."""
    turn_off_all_green_leds()
    for spot_id in led_path:
        GPIO.output(parking_spots[spot_id]["green_led_pin"], GPIO.HIGH)
        time.sleep(0.25)
    print(f"[BFS ROTA] {' -> '.join(led_path)}")


def update_spot_status(spot_id, spot, current_distance):
    status_changed = False
    car_present = (MIN_SENSOR_RANGE_CM <= current_distance <= SPOT_OCCUPIED_DIST_CM)

    if car_present:
        spot["exit_start_time"] = None
        if not spot["is_occupied"]:
            if spot["detect_start_time"] is None:
                spot["detect_start_time"] = time.time()
            elif (time.time() - spot["detect_start_time"]) >= PARK_CONFIRM_SECONDS:
                spot["is_occupied"] = True
                GPIO.output(spot["red_led_pin"], GPIO.HIGH)
                status_changed = True
                print(f"[{spot_id}] Araç park etti. Kýrmýzý LED aktif.")
    else:
        spot["detect_start_time"] = None
        if spot["is_occupied"]:
            if spot["exit_start_time"] is None:
                spot["exit_start_time"] = time.time()
            elif (time.time() - spot["exit_start_time"]) >= EXIT_CONFIRM_SECONDS:
                spot["is_occupied"] = False
                spot["exit_start_time"] = None
                GPIO.output(spot["red_led_pin"], GPIO.LOW)
                status_changed = True
                print(f"[{spot_id}] Araç çýkýþ yaptý. Park yeri boþaldý.")

    return status_changed


# =====================================================================
# 4. ANA DÖNGÜ
# =====================================================================

servo = setup_hardware()
set_servo_angle(servo, 0)
print("BFS Tabanlý Akýllý Otopark Sistemi Baþlatýldý...")

try:
    while True:
        # 1. Sensörleri tara ve durumlarý debounce ile güncelle
        for spot_id, spot in parking_spots.items():
            dist = measure_distance(PARK_SHARED_TRIG, spot["echo_pin"])
            changed = update_spot_status(spot_id, spot, dist)
            time.sleep(0.03)

            if changed and spot["is_occupied"] and guiding_spot_id == spot_id:
                turn_off_all_green_leds()
                guiding_spot_id = None

        # 2. Doluluk istatistiklerini hesapla
        total = len(parking_spots)
        occupied = sum(1 for s in parking_spots.values() if s["is_occupied"])
        ratio = int((occupied / total) * 100) if total > 0 else 0
        is_full = (occupied == total)

        # 3. Kapý sensörünü kontrol et
        gate_dist = measure_distance(GATE_TRIG_PIN, GATE_ECHO_PIN)
        car_at_gate = (MIN_SENSOR_RANGE_CM <= gate_dist <= GATE_DETECT_DISTANCE_CM)

        if car_at_gate:
            if is_full:
                update_lcd("OTOPARK DOLU!", f"Doluluk: %{ratio}")
                close_gate(servo)
            else:
                target_id, shortest_path = find_nearest_spot_bfs("GATE")
                update_lcd("HOSGELDINIZ!", f"Yer: {target_id}")
                open_gate(servo)

                if guiding_spot_id != target_id:
                    guiding_spot_id = target_id
                    animate_path(shortest_path)
        else:
            if gate_is_open:
                time.sleep(1.5)
                close_gate(servo)

            if is_full:
                update_lcd("OTOPARK DOLU!", f"Dolu: {occupied}/{total} (%{ratio})")
            else:
                update_lcd(f"Doluluk: %{ratio}", f"Bos Yer: {total - occupied}/{total}")

        time.sleep(0.1)

except KeyboardInterrupt:
    print("\nSistem kapatýlýyor...")
finally:
    turn_off_all_green_leds()
    for spot in parking_spots.values():
        GPIO.output(spot["red_led_pin"], GPIO.LOW)
    servo.stop()
    try:
        lcd_clear()
        os.close(i2c_fd)
    except Exception:
        pass
    GPIO.cleanup()
