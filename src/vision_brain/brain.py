import cv2
import numpy as np
import serial
import time
import json
import ssl
import paho.mqtt.client as mqtt

# =================================================================
# 1. SERIAL COMMUNICATION
# =================================================================
serial_port = '/dev/cu.usbserial-1120' 
baud_rate = 115200

try:
    ser = serial.Serial(serial_port, baud_rate, timeout=1)
    time.sleep(2) 
    print(f"Connected to ESP32 on {serial_port}")
except:
    print("WARNING: Serial port not found. Running in Vision-Only mode.")
    ser = None

# =================================================================
# 2. MQTT CLOUD CONNECTION (HIVEMQ)
# =================================================================
def on_message(client, userdata, msg):
    try:
        payload = json.loads(msg.payload.decode())
        # Catch the slider commands from the dashboard
        if payload.get("command") == "MANUAL_IK":
            tx = payload.get("target_x", 0.0)
            tz = payload.get("target_z", 10.2)
            if ser:
                # Send the "M" command followed by X and Z floats to the ESP32
                command_str = f"M {tx} {tz}\n"
                ser.write(command_str.encode())
                print(f"CLOUD COMMAND RECEIVED: {command_str.strip()}")
    except Exception as e:
        print("MQTT Parse Error:", e)

client = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2, client_id="python_gateway")
client.tls_set(tls_version=ssl.PROTOCOL_TLS)
client.username_pw_set("bipedal_bot", "Mqtt_pass1")
client.on_message = on_message

print("Connecting to Cloud Dashboard...")
client.connect("74fbfe3379c8413b9aa65a569c161732.s1.eu.hivemq.cloud", 8883)
client.subscribe("robot/command")
client.loop_start() # Run MQTT in a background thread

# =================================================================
# 3. COMPUTER VISION & CONTROL LOOP
# =================================================================
cap = cv2.VideoCapture(0) 

color_lower = np.array([95, 100, 100])
color_upper = np.array([130, 255, 255])

cooldown_time = 0
last_telemetry_time = 0
current_state = "STOP"

commitment_radius = 100
steps_to_take = 3 
steps_remaining = 0 
center_x = 320
x_tolerance = 80 

print("Hybrid Dead Reckoning Brain Active. Press 'q' to quit.")

while True:
    ret, frame = cap.read()
    if not ret: break

    frame = cv2.resize(frame, (640, 480))
    blurred = cv2.GaussianBlur(frame, (11, 11), 0)
    hsv = cv2.cvtColor(blurred, cv2.COLOR_BGR2HSV)

    mask = cv2.inRange(hsv, color_lower, color_upper)
    mask = cv2.erode(mask, None, iterations=2)
    mask = cv2.dilate(mask, None, iterations=2)

    contours, _ = cv2.findContours(mask.copy(), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    
    ball_found = False
    x, y, radius = 0, 0, 0

    cv2.line(frame, (center_x - x_tolerance, 0), (center_x - x_tolerance, 480), (255, 255, 255), 1)
    cv2.line(frame, (center_x + x_tolerance, 0), (center_x + x_tolerance, 480), (255, 255, 255), 1)

    if len(contours) > 0:
        c = max(contours, key=cv2.contourArea)
        ((x, y), radius) = cv2.minEnclosingCircle(c)
        
        if radius > 40:
            ball_found = True
            
            if current_state == "BLIND_APPROACH":
                target_color = (0, 0, 255) 
                distance_text = f"COMMITTED! {steps_remaining} steps left..."
            elif radius < commitment_radius:
                target_color = (0, 255, 255) 
                distance_text = "FAR (Visual Tracking)"
            else:
                target_color = (0, 255, 0) 
                distance_text = "TRIGGERING BLIND APPROACH!"

            cv2.circle(frame, (int(x), int(y)), int(radius), target_color, 3)
            cv2.circle(frame, (int(x), int(y)), 5, (0, 0, 255), -1)
            
            cv2.putText(frame, f"Size (Dist): {int(radius)}", (10, 80), cv2.FONT_HERSHEY_SIMPLEX, 0.7, target_color, 2)
            cv2.putText(frame, distance_text, (10, 110), cv2.FONT_HERSHEY_SIMPLEX, 0.7, target_color, 2)

            if time.time() > cooldown_time:
                if current_state != "BLIND_APPROACH":
                    if (center_x - x_tolerance) < x < (center_x + x_tolerance):
                        if radius >= commitment_radius:
                            print("\n>>> TARGET ACQUIRED! INITIATING BLIND APPROACH <<<")
                            current_state = "BLIND_APPROACH"
                            steps_remaining = steps_to_take
                            cooldown_time = time.time() + 0.1 
                        elif radius < commitment_radius:
                            current_state = "WALK"
                            if ser: ser.write(b'W')
                            cooldown_time = time.time() + 1.0 
                    else:
                        current_state = "WALK"
                        if ser: ser.write(b'W')
                        cooldown_time = time.time() + 1.0 

    if current_state == "BLIND_APPROACH" and time.time() > cooldown_time:
        if steps_remaining > 0:
            if ser: ser.write(b'W')
            print(f"Blind Step Executed. {steps_remaining} steps remaining...")
            steps_remaining -= 1
            cooldown_time = time.time() + 1.0 
        else:
            if ser: ser.write(b'K')
            print(">>> BOOM! TERMINAL STRIKE! <<<")
            current_state = "KICKING" 
            cooldown_time = time.time() + 4.0

    if not ball_found and current_state != "BLIND_APPROACH" and time.time() > cooldown_time:
        current_state = "SEARCHING"
        if ser: ser.write(b'S')
        cooldown_time = time.time() + 0.3

    # =================================================================
    # 4. PUBLISH TELEMETRY TO DASHBOARD (10Hz)
    # =================================================================
    if time.time() - last_telemetry_time > 0.1:
        telemetry = {
            "ball_x": round(x, 1) if ball_found else 0.0,
            "ball_z": round(radius, 1) if ball_found else 0.0,
            "theta1": 0.0, # Visualizer defaults (requires reverse math to extract true angles from x/z)
            "theta2": 0.0, 
            "state": current_state
        }
        client.publish("robot/telemetry", json.dumps(telemetry))
        last_telemetry_time = time.time()

    cv2.putText(frame, f"STATE: {current_state}", (10, 40), cv2.FONT_HERSHEY_SIMPLEX, 1, (255, 255, 255), 2)
    cv2.imshow("Robot Brain", frame)

    if cv2.waitKey(1) & 0xFF == ord('q'):
        break

cap.release()
cv2.destroyAllWindows()
client.loop_stop()
if ser: ser.close()