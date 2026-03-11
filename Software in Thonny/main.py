from machine import Pin, PWM, I2C, Timer, ADC
from time import sleep
from imu import MPU6050
import math
import utime
from ssd1306 import SSD1306_I2C
import framebuf
import network
import socket
import uasyncio as asyncio
import json
import os

#----------------FUNCTIONS-------------------
def display_view(roll, pitch, distance):
    display.text("Roll: {:>6.1f} ".format(roll),10, 10)
    display.text("Pitch: {:>6.1f} ".format(pitch),10, 30)
    display.text("Distance: {:>6.1f} ".format(distance),10, 50)
    display.show()
    display.fill(0)
    
def get_MPU6050():
    ay = imu.accel.y
    az = imu.accel.z
    roll = math.atan2(ay, az) * 180 / math.pi
    
    Gx = imu.gyro.x
    G_corrected = Gx - gyro_offset_x
    
    return roll,  G_corrected

def echo_handler(pin):
    global start_time, distance_cm
    if pin.value() == 1: 
        start_time = utime.ticks_us()
    else: 
        end_time = utime.ticks_us()
        duration = utime.ticks_diff(end_time, start_time)
        distance_cm = (duration * 0.0343) / 2
        
def trigger_sensor(t):
    trig_pin.low()
    utime.sleep_us(2)
    trig_pin.high()
    utime.sleep_us(10)
    trig_pin.low()
    
def H_bridge(function, directionA, directionB, pid_pwm):
    
    pwm1_pin.duty_u16(pid_pwm)
    pwm2_pin.duty_u16(pid_pwm)
    if function == 1:
        if directionA == "P" and directionB == "P":
            dir1_A.high()
            dir2_A.low()    
            dir1_B.high()
            dir2_B.low()
        elif directionA == "L" and directionB == "L":
            dir1_A.low()
            dir2_A.high()    
            dir1_B.low()
            dir2_B.high()
        elif directionA == "P" and directionB == "L":
            dir1_A.high()
            dir2_A.low()
            dir1_B.low()
            dir2_B.high()
        elif directionA == "L" and directionB == "P":
            dir1_A.low()
            dir2_A.high()
            dir1_B.high()
            dir2_B.low()
    elif function == 0:
            dir1_A.high()
            dir2_A.high()    
            dir1_B.high()
            dir2_B.high()

def PID_regulator(dt):
    global error_sum, error_diff, last_error
    
    e = target_angle - filtered_roll
    error_sum += e * dt  
    error_sum = max(min(error_sum, 100), -100)
    error_diff = (e - last_error) / dt  
    
    output = (Kp * e) + (Ki * error_sum) + (Kd * error_diff)  
    last_error = e
    print(output)

    pwm = int(abs(output)) + pwm_offset 
    if pwm > 65535: pwm = 65535 
    
    if output > 0:
        H_bridge(1, "L", "L", int(pwm))
    else:
        H_bridge(1, "P", "P", int(pwm))
        
def setup_wifi_config():
    ap = network.WLAN(network.AP_IF)
    ap.config(essid="Robot-Config", password="password123")
    ap.active(True)
    
    print("AP Aktywne. Połącz się z 'Robot-Config' i wejdź na 192.168.4.1")
    
    html = """<!DOCTYPE html>
    <html>
    <head> <title>Konfiguracja Robota</title> </head>
    <body> <h1>Podaj dane Wi-Fi</h1>
        <form action="/save" method="get">
            SSID: <input type="text" name="ssid"><br>
            Haslo: <input type="password" name="password"><br>
            <input type="submit" value="Zapisz i Polacz">
        </form>
    </body>
    </html>
    """

    s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    s.bind(('', 80))
    s.listen(5)

    while True:
        conn, addr = s.accept()
        request = str(conn.recv(1024))
        
        if "/save" in request:
            try:
                params = request.split('?')[1].split(' ')[0]
                ssid = params.split('&')[0].split('=')[1]
                password = params.split('&')[1].split('=')[1]
                
                conn.send('HTTP/1.1 200 OK\n\n')
                conn.send("Zapisano! Robot probuje sie polaczyc...")
                conn.close()
                s.close()
                ap.active(False)
                conn.close()
                s.close()
                utime.sleep(1) 
                ap.active(False)
                return ssid, password
            except:
                conn.send('HTTP/1.1 400 Bad Request\n\n')
        else:
            conn.send('HTTP/1.1 200 OK\n\n')
            conn.send(html)
        conn.close()

async def serve_client(reader, writer):
    global remote_command, target_angle, Kp, Ki, Kd
    
    try:
        request_line = await reader.readline()
        request = str(request_line)
        
        if "GET /update" in request:
            try:
                params_str = request.split('?')[1].split(' ')[0]
                params = dict(p.split('=') for p in params_str.split('&'))
                
                def safe_float(val, default):
                    if val is None or val == "": return default
                    return float(val.replace(',', '.'))

                Kp = safe_float(params.get('kp'), Kp)
                Ki = safe_float(params.get('ki'), Ki)
                Kd = safe_float(params.get('kd'), Kd)
                target_angle = safe_float(params.get('angle'), target_angle)
                
                print(f">>> ZAPISANO NOWE NASTAWY: Kp={Kp}, Ki={Ki}, Kd={Kd}, Angle={target_angle}")
            except Exception as e:
                print("Błąd parsowania danych:", e)

        elif "GET /forward" in request:
            remote_command = "FORWARD"
            target_angle = -5.0
        elif "GET /stop" in request:
            remote_command = "STOP"
            target_angle = 0.0

        html = f"""<!DOCTYPE html>
<html>
<head>
    <meta charset="utf-8">
    <meta name="viewport" content="width=device-width, initial-scale=1">
    <style>
        body {{ font-family: sans-serif; text-align: center; background: #f4f4f4; padding: 10px; }}
        .card {{ background: white; padding: 15px; border-radius: 10px; box-shadow: 0 2px 5px rgba(0,0,0,0.1); margin-bottom: 20px; }}
        .btn {{ display:block; width:100%; padding:15px; margin:10px 0; font-size:20px; color:white; border:none; border-radius:8px; text-decoration:none; cursor: pointer; box-sizing: border-box; }}
        .fwd {{ background-color: #2ecc71; }}
        .stp {{ background-color: #e74c3c; }}
        .save {{ background-color: #3498db; width: 100%; margin-top: 15px; }}
        input {{ width: 80px; padding: 10px; font-size: 16px; margin: 5px; border: 1px solid #ccc; border-radius: 4px; }}
        label {{ font-weight: bold; display: inline-block; width: 80px; text-align: right; }}
    </style>
</head>
<body>
    <div class="card">
        <h1>Sterowanie</h1>
        <p>Status: <b>{remote_command}</b> | Kąt: <b>{filtered_roll:.2f}°</b></p>
        <a href="/forward" class="btn fwd">PRZÓD (-5°)</a>
        <a href="/stop" class="btn stp">STOP (0°)</a>
    </div>

    <div class="card">
        <h3>Tuning PID / Kąt</h3>
        <form action="/update" method="get">
            <div><label>Kp:</label><input type="text" name="kp" value="{Kp}"></div>
            <div><label>Ki:</label><input type="text" name="ki" value="{Ki}"></div>
            <div><label>Kd:</label><input type="text" name="kd" value="{Kd}"></div>
            <div><label>Angle:</label><input type="text" name="angle" value="{target_angle}"></div>
            <button type="submit" class="btn save">ZAPISZ NASTAWY</button>
        </form>
    </div>
</body>
</html>
"""
        response = "HTTP/1.1 200 OK\r\nContent-Type: text/html\r\nConnection: close\r\n\r\n" + html
        writer.write(response.encode('utf-8'))
        await writer.drain()
        
    except Exception as e:
        print("Błąd serwera:", e)
    finally:
        await writer.wait_closed()
    
async def balancing_loop():
    global last_time, filtered_roll, error_sum
    print("Pętla balansu wystartowała!")
    
    while True:
        current_time = utime.ticks_us()
        dt = utime.ticks_diff(current_time, last_time) / 1_000_000.0
        last_time = current_time
        
        roll, gyro = get_MPU6050()
        filtered_roll = alpha * (filtered_roll + gyro * dt) + (1 - alpha) * roll
        
        if abs(filtered_roll - target_angle) > 45:
            H_bridge(0, "P", "P", 0)
            error_sum = 0
        else:
            PID_regulator(dt)
            
        await asyncio.sleep_ms(1)
            
#---------------INICIALIZATION----------------
        
#WIFI
ssid, password = setup_wifi_config()

wlan = network.WLAN(network.STA_IF)
wlan.active(True)
wlan.connect(ssid, password)

print("Próbuję połączyć z:", ssid)

max_wait = 20 
while max_wait > 0:
    if wlan.isconnected():
        ip = wlan.ifconfig()[0]
        print("")
        print("-" * 25)
        print("POŁĄCZONO Z WIFI!")
        print("TWÓJ ADRES IP:", ip)
        print("-" * 25)
        break
    
    print(".", end="") 
    max_wait -= 1
    sleep(1)

if not wlan.isconnected():
    print("\nBŁĄD: Nie udało się połączyć. Robot będzie balansował bez sieci.")
    print("Sprawdź czy hasło wpisane na stronie było poprawne.")

max_wait = 10
while max_wait > 0:
    if wlan.isconnected():
        print("Połączono! IP:", wlan.ifconfig()[0])
        break
    max_wait -= 1
    sleep(1)

print("Startuję silniki i balansowanie...")

#MPU6050
i2c = I2C(0, sda=Pin(0), scl=Pin(1), freq=400000)
imu = MPU6050(i2c)
alpha = 0.98            
filtered_roll = 0.0    
last_time = utime.ticks_us()
gyro_offset_x = -2.56

#ultrasonic sensor
echo_pin = Pin(16, Pin.IN)
trig_pin = Pin(17, Pin.OUT)
start_time = 0
distance_cm = 0

#interrupts and timer
echo_pin.irq(trigger=Pin.IRQ_RISING | Pin.IRQ_FALLING, handler=echo_handler)
timer = Timer(-1)
timer.init(period=60, mode=Timer.PERIODIC, callback=trigger_sensor)

#motors
pwm1_pin = PWM(Pin(15))
pwm2_pin = PWM(Pin(14))

pwm1_pin.freq(10000)
pwm2_pin.freq(10000)

dir1_B = Pin(13,Pin.OUT)
dir2_B = Pin(12,Pin.OUT)
dir1_A = Pin(10,Pin.OUT)
dir2_A = Pin(11,Pin.OUT)

#PID
remote_command = "STOP"
target_angle = 0
error_sum = 0
last_error = 0
Kp = 3000
Ki = 0
Kd = 0
pwm_offset = 18000

#ADC
adc = machine.ADC(26)
last_adc_val = adc.read_u16()
rotation_count = 0
wheel_circuit = 21.2 
total_distance = 0
conversion_factor = 3.3 / 65535
THRESHOLD_JUMP = 30000

#--------------- GŁÓWNA PĘTLA ----------------

async def main():
    try:
        print("Uruchamiam serwer na porcie 8080...")
        server = await asyncio.start_server(serve_client, "0.0.0.0", 8080)
        print("SERWER DZIAŁA!")
        print("Wpisz w przeglądarkę: http://192.168.0.183:8080")
        
        await balancing_loop()
    except Exception as e:
        print("Błąd serwera:", e)
    
try:
    asyncio.run(main())
except KeyboardInterrupt:
    print("Zatrzymano przez użytkownika")
except Exception as e:
    print("Wystąpił błąd:", e)
finally:
    asyncio.new_event_loop()