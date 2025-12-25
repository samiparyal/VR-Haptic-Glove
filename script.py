import serial
import time
import bpy
import math

# serial to esp

def send_servo_limit(finger_index, limit_angle):
    # ESP32 expects: F<n>_STOP:<angle>
    msg = f"F{finger_index}_STOP:{int(limit_angle)}\n"
    try:
        ser.write(msg.encode('utf-8'))
        # print("send:", msg.strip())
    except Exception as e:
        print("Serial write error:", e)

PORT = 'COM5'      
BAUD = 115200
ser = serial.Serial(PORT, BAUD, timeout=0)
time.sleep(2)
ser.reset_input_buffer()
print("Connected. Fast mode ON.")

#armature setup

ob = bpy.data.objects['Armature']   # armature object
bpy.context.view_layer.objects.active = ob
if ob.mode != 'POSE':
    bpy.ops.object.mode_set(mode='POSE')

lowLimit  = [0, 0, 0, 0, 0]
highLimit = [1023, 1023, 1023, 1023, 1023]
axis      = ['X', 'X', 'X', 'X', 'Z']
actuationAngle = [100, 100, 100, 100, 150]

fingerBones = [
    ob.pose.bones["finger_pinky.01.L"],
    ob.pose.bones["finger_ring.01.L"],
    ob.pose.bones["finger_middle.01.L"],
    ob.pose.bones["finger_index.01.L"],
    ob.pose.bones["thumb.02.L"]
]

for f in fingerBones:
    f.rotation_mode = 'XYZ'

##
can_obj = bpy.data.objects["SodaCan"]

##

last = [0, 0, 0, 0, 0]   # last finger angles
buf = ""

SMOOTH = 0.5
ALPHA  = 0.95
SCALE  = 0.7

lp = lr = ly = 0.0
t_redraw = 0.0

start_time = time.time()
MAX_RUNTIME = 85

base_p = base_r = base_y = None


GRAB_DISTANCE = 0.10          # 10 cm
GRAB_START_THRESH = [10, 15, 15, 15, 5]     # deg
GRAB_MIN_FINGERS  = 2                  

FULL_OPEN_THRESH  = [20, 30, 30, 30, 20]    
RELEASE_MIN_FINGERS = 3                

# force feedback limit
ANGLE_STOP_THRESH =  [1, 2, 2, 2, 1]      # deg

finger_locked = [False, False, False, False, False]
is_grabbing = False

TOUCH_DISTANCE = 0.1  

##

def count_bent_for_grab():
    bent = 0
    for i in range(5):
        if last[i] > GRAB_START_THRESH[i]:
            bent += 1
    return bent

def count_fully_open():
    opened = 0
    for i in range(5):
        if last[i] < FULL_OPEN_THRESH[i]:
            opened += 1
    return opened

def update_grab_and_can_follow():

    global is_grabbing

    arm = ob
    palm_bone = arm.pose.bones["finger_middle.01.L"]
    palm_world = arm.matrix_world @ palm_bone.matrix

    palm_pos = palm_world.translation
    can_pos  = can_obj.matrix_world.translation
    dist = (palm_pos - can_pos).length

    bent_fingers = count_bent_for_grab()
    fully_open   = count_fully_open()

    # start grab
    if (not is_grabbing) and dist < GRAB_DISTANCE and bent_fingers >= GRAB_MIN_FINGERS:
        is_grabbing = True
        print("GRAB STARTED")

    # release grab
    if is_grabbing and fully_open >= RELEASE_MIN_FINGERS:
        is_grabbing = False
        print("GRAB RELEASED")

    # while grabbing snap can to palm 
    if is_grabbing:
        can_obj.matrix_world.translation = palm_pos
        can_obj.rotation_euler = palm_world.to_euler()

def update_servo_brake():
    
    global is_grabbing

    # touching check (distance between palm and can)
    arm = ob
    palm_bone = arm.pose.bones["finger_middle.01.L"]
    palm_world = arm.matrix_world @ palm_bone.matrix
    palm_pos = palm_world.translation
    can_pos  = can_obj.matrix_world.translation
    touching = (palm_pos - can_pos).length < TOUCH_DISTANCE

    if is_grabbing or touching:
        for i in range(5):
            angle = last[i]
            if (not finger_locked[i]) and angle > ANGLE_STOP_THRESH[i]:
                send_servo_limit(i, angle)
                finger_locked[i] = True
    else:
        for i in range(5):
            if finger_locked[i]:
                send_servo_limit(i, -1)
                finger_locked[i] = False


##

def process_line(line):
    global last, lp, lr, ly, t_redraw, base_p, base_r, base_y

    # validate characters
    for c in line:
        if not (c.isdigit() or c in '-.&'):
            return

    parts = line.split('&')
    if len(parts) < 8:
        return

    #fingers
    for i in range(5):
        try:
            val = float(parts[i])
        except ValueError:
            return

        current = ((highLimit[i] - val) * actuationAngle[i] /
                   (highLimit[i] - lowLimit[i]))
        if current < 0:
            current = 0

        current = last[i] + (current - last[i]) * SMOOTH

        fingerBones[i].rotation_euler.rotate_axis(
            axis[i], math.radians(current - last[i])
        )

        last[i] = current

    # orientation
    try:
        p = float(parts[5])
        r = float(parts[6])
        y = float(parts[7])
    except:
        return

    if base_p is None:
        base_p, base_r, base_y = p, r, y

    p -= base_p
    r -= base_r
    y -= base_y

    lp = ALPHA * lp + (1 - ALPHA) * p
    lr = ALPHA * lr + (1 - ALPHA) * r
    ly = ALPHA * ly + (1 - ALPHA) * y

    ob.rotation_euler.x = math.radians(lp * SCALE)
    ob.rotation_euler.y = math.radians(lr * SCALE)
    ob.rotation_euler.z = math.radians(ly * SCALE)

    # redraw
    now = time.time()
    if now - t_redraw > 0.005:
        bpy.ops.wm.redraw_timer(type='DRAW_WIN_SWAP', iterations=1)
        t_redraw = now

# main

try:
    while True:
        if time.time() - start_time > MAX_RUNTIME:
            break

        n = ser.in_waiting
        if n:
            chunk = ser.read(n).decode('utf-8', errors='ignore')
            if chunk:
                buf += chunk
                last_nl = buf.rfind('\n')
                if last_nl != -1:
                    block = buf[:last_nl]
                    buf = buf[last_nl+1:]
                    last_line = block.split('\n')[-1].strip()
                    if last_line:
                        process_line(last_line)
                        update_grab_and_can_follow()
                        update_servo_brake()

        time.sleep(0.0005)

finally:
    # straighten fingers visually
    for i in range(5):
        fingerBones[i].rotation_euler.rotate_axis(axis[i], math.radians(-last[i]))

    bpy.ops.wm.redraw_timer(type='DRAW_WIN_SWAP', iterations=1)

    # release servos on exit 
    try:
        for i in range(5):
            send_servo_limit(i, -1)
    except:
        pass

    try:
        ser.close()
    except:
        pass

    print("Stopped & serial closed.")