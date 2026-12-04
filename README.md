# Smart Robot for Award Distribution

An autonomous robot for award ceremonies. It recognises one enrolled guest by face, drives up to them, stops about 1 metre away, raises a tray carrying the certificate, and drives back to its start position when an operator taps **GO HOME**.

The robot is controlled entirely from a website.

---

## Table of contents

1. [How it works](#how-it-works)
2. [Features](#features)
3. [Components used](#components-used)
4. [System architecture](#system-architecture)
5. [Wiring and pin map](#wiring-and-pin-map)
6. [Repository layout](#repository-layout)
7. [Setup from scratch](#setup-from-scratch)
8. [How to activate the robot (event-day checklist)](#how-to-activate-the-robot-event-day-checklist)
9. [Using the phone page](#using-the-phone-page)
10. [Configuration and tuning](#configuration-and-tuning)
11. [HTTP commands (ESP32 API)](#http-commands-esp32-api)
12. [Failures and how to solve them](#failures-and-how-to-solve-them)
13. [Safety notes](#safety-notes)
14. [Known limitations](#known-limitations)
15. [Future improvements](#future-improvements)

---

## How it works

```
  ENROLL face  ->  START  ->  robot scans for the guest
                                 |
                  guest recognised (3 matching frames)
                                 |
                      tray goes UP (two servos)
                                 |
        robot drives toward guest: fast, then slows from 1.6 m
                                 |
                  stops about 1.0 m in front of the guest
                                 |
                     guest takes the certificate
                                 |
  operator taps GO HOME -> tray goes DOWN -> robot replays its
  recorded moves in reverse and returns to the start spot
```

1. The operator **enrolls** the guest's face with the robot's own camera (several snapshots).
2. The operator taps **START**. The robot scans for faces. A face must match the enrolled face for 3 frames in a row before the robot moves.
3. When the guest is identified, the **tray rises**. The two servos move together in opposite directions: servo A goes 0 to 90 degrees and servo B goes 90 to 0 degrees.
4. The robot steers toward the guest and slows from 1.6 m. It stops at 1.0 m. If the guest's head is turned away, the robot circles until the guest faces the camera.
5. After the guest takes the certificate, the operator taps **GO HOME**. The tray lowers first. Then the robot replays all recorded driving commands in reverse (forward becomes backward, left becomes right) to return to the start spot.

---

## Features

- Face recognition of one enrolled guest (`face_recognition` / dlib + OpenCV)
- Distance estimation from the face width in the camera image (no distance sensor)
- Low-light handling: dim frames are brightened automatically, and the camera can expose for longer in the dark
- 6-wheel drive (3 motors per side, wired in parallel) with speed ramping and a short active brake
- Two-servo tray that goes up when the guest is identified and down automatically on GO HOME
- Return to start by replaying the recorded path in reverse
- Phone web page with live camera preview, status, and large START / STOP buttons
- The ESP32 creates its own WiFi network, so no router or venue WiFi is needed
- Starts automatically when the Raspberry Pi boots, but nothing moves until START is tapped
- STOP always works and sends a stop command to the wheels immediately

---

## Components used

| # | Component | Quantity | Purpose |
|---|-----------|----------|---------|
| 1 | ESP32 development board | 1 | Drives motors and servos, creates the WiFi network |
| 2 | Raspberry Pi 4 (4 GB) | 1 | Camera, face recognition, phone web page, robot decisions |
| 3 | Raspberry Pi Camera Module (imx219) | 1 | Sees the guest |
| 4 | BTS7960 motor driver (43 A H-bridge) | 2 | One per side (left and right) |
| 5 | DC gear motors | 6 | 3 per side, wired in parallel (fill in your motor model/voltage here) |
| 6 | Wheels and chassis | 6 wheels | 6-wheel drive platform |
| 7 | Servo motors | 2 | Mirrored tray lift (fill in your servo model here) |
| 8 | Battery: 12 V, 3S Li-ion/LiPo, 4000 mAh | 1 | Powers the motors |
| 9 | Regulated 5 V supply (buck converter) | 1 | Powers the Pi and the ESP32 (logic) |
| 10 | Separate 5-6 V supply for servos | 1 | Powers the tray servos (do not use the ESP32 pin) |
| 11 | Switch for the motor battery | 1 | Emergency cut-off, keep it within reach |
| 12 | Tray and certificate holder | 1 | Carries the certificate |
| 13 | Phone | 1 | Controller (joins the robot's WiFi) |
| 14 | Wires, connectors, fuse | - | Fuse the battery line |

Software and libraries:

| Where | Software |
|-------|----------|
| ESP32 | Arduino IDE with the ESP32 board package (Arduino core 2.x), `WiFi.h`, `WebServer.h` |
| Raspberry Pi | Raspberry Pi OS Lite 64-bit (Debian trixie, Python 3.13) |
| Raspberry Pi | Python packages: `face_recognition` (dlib), `opencv-python` (cv2), `numpy`, `requests`, `flask`, `picamera2` |

> `mediapipe` crashes on this Pi. Do not use it.

---

## System architecture

```
   Phone  --(WiFi: RobotNet)-->  Raspberry Pi 4          192.168.4.50:5000
                                  - Pi Camera
                                  - face recognition + tracking
                                  - web page (Flask)
                                  - records every driving command
                                        |
                                        | HTTP commands (WiFi: RobotNet)
                                        v
                                  ESP32 (access point)   192.168.4.1
                                  - BTS7960 left  -> 3 left motors
                                  - BTS7960 right -> 3 right motors
                                  - 2 tray servos (GPIO 22, 23)
```

- The **ESP32** creates a WiFi network called `RobotNet`.
- The **Raspberry Pi** and the **phone** both join `RobotNet`.
- The phone talks to the Pi. The Pi talks to the ESP32. The phone never talks to the ESP32 directly.
- The Pi's camera does all the vision work. The ESP32 only moves hardware.

---

## Wiring and pin map

![Wiring diagram](https://github.com/NaviyaGaming/Smart_Robot_For_Award_Distribution/blob/main/smart-robot-for-award-system.png)

### ESP32 pins

| Function | GPIO |
|----------|------|
| Left BTS7960 RPWM | 25 |
| Left BTS7960 LPWM | 26 |
| Left BTS7960 R_EN | 18 |
| Left BTS7960 L_EN | 21 |
| Right BTS7960 RPWM | 27 |
| Right BTS7960 LPWM | 14 |
| Right BTS7960 R_EN | 13 |
| Right BTS7960 L_EN | 12 |
| Tray servo A signal | 22 |
| Tray servo B signal | 23 |

PWM channels: 0 to 3 are used by the motors (1 kHz), 4 and 5 by the servos (50 Hz).

### Power

```
 12 V battery --[fuse]--[switch]--+--> BTS7960 left  (B+ / B-)  -> left motors
                                  +--> BTS7960 right (B+ / B-)  -> right motors
                                  +--> buck converter -> 5 V -> Raspberry Pi, ESP32 (logic)

 Separate 5-6 V supply -------------> both tray servos (red wire)

 ALL GROUNDS JOINED: battery -, 5 V rail, servo supply -, ESP32 GND, driver logic GND
```

Rules that prevent most problems:

- **Join all the grounds.** Without a common ground, commands become random.
- **Do not power the servos from the ESP32 or Pi pins.** Servo current spikes will reset the board.
- The logic boards (Pi and ESP32) must get a **steady 5 V** from the regulated rail, not directly from the 12 V battery.

### Tray servos

Servos face each other, so one must turn the opposite way to lift the tray evenly.

| Tray position | Servo A | Servo B |
|---------------|---------|---------|
| DOWN | 0 degrees | 45 degrees |
| UP | 45 degrees | 0 degrees |

Servo B always equals `90 - servo A`.

---

## Repository layout

```
smart-award-robot/
├── README.md
├── esp32/
│   └── esp32_6wd_car.ino      # ESP32 firmware (motors, tray, WiFi access point)
└── raspberry_pi/
    └── robot_server.py        # Vision, tracking, go-home, phone web page
```

Files that exist **on the Pi only** and are not in this repository:

- `enrolled_faces.pkl` (the enrolled guest's face data, private, created when you tap ENROLL)
- `run_robot.sh` and `robot.service` (start-up scripts, examples below)
- `~/robot-env` (Python virtual environment)

---

## Setup from scratch

### Part 1: Flash the ESP32

1. Install the Arduino IDE and add the ESP32 board package (core **2.x**, because the sketch uses `ledcSetup`).
2. Open `esp32/esp32_6wd_car.ino`.
3. **Change the WiFi password** at the top of the sketch (`AP_PASS`) if the repository is public. It must be at least 8 characters. If you change it, change it on the Pi too.
4. Select your ESP32 board and port, then upload.
5. Open the Serial Monitor at 115200 baud. You should see the access point start and the IP `192.168.4.1`.
6. On your phone, look for the WiFi network **RobotNet**.

If the ESP32 will not flash or boot, see [ESP32 will not boot or upload](#esp32-will-not-boot-or-upload).

### Part 2: Prepare the Raspberry Pi

1. Flash **Raspberry Pi OS Lite 64-bit** to the SD card (use Raspberry Pi Imager, enable SSH, and set the user to `admin`).
2. Boot the Pi and connect it to the internet once (home WiFi or Ethernet).
3. Install system packages and create the virtual environment. The `--system-site-packages` option lets the virtual environment see `picamera2`:

   ```bash
   sudo apt update
   sudo apt install -y python3-picamera2 python3-opencv cmake build-essential \
        libopenblas-dev liblapack-dev python3-dev
   python3 -m venv --system-site-packages ~/robot-env
   source ~/robot-env/bin/activate
   pip install numpy requests flask
   pip install dlib face_recognition
   ```

   Installing `dlib` compiles it on the Pi and can take a long time. Be patient and keep the Pi cool.

4. Check the camera works (the Pi Camera must be connected before boot):

   ```bash
   rpicam-hello --list-cameras
   ```

5. Copy `robot_server.py` into the Pi (for example `/home/admin/robot_server.py`).

### Part 3: Join the Pi to RobotNet with a fixed address

The Pi must always be at **192.168.4.50** on `RobotNet`. Example using NetworkManager (adjust names if yours differ):

```bash
sudo nmcli device wifi connect "RobotNet" password "robot1234"
sudo nmcli connection modify "RobotNet" ipv4.method manual \
     ipv4.addresses 192.168.4.50/24 ipv4.gateway 192.168.4.1
sudo nmcli connection up "RobotNet"
```

> Once the Pi is set to join RobotNet it will not be on your home WiFi. To get it back on home WiFi: switch the ESP32 off and reboot the Pi.

### Part 4: Start the server automatically on boot

Example `run_robot.sh` (adjust paths):

```bash
#!/bin/bash
source /home/admin/robot-env/bin/activate
cd /home/admin
exec python3 robot_server.py >> /home/admin/robot_server.log 2>&1
```

Make it executable: `chmod +x run_robot.sh`

Example `/etc/systemd/system/robot.service`:

```ini
[Unit]
Description=Robot control server
After=network-online.target
Wants=network-online.target

[Service]
User=admin
ExecStart=/home/admin/run_robot.sh
Restart=on-failure

[Install]
WantedBy=multi-user.target
```

Enable and start it:

```bash
sudo systemctl daemon-reload
sudo systemctl enable robot.service
sudo systemctl start robot.service
```

Useful commands:

| Task | Command |
|------|---------|
| Restart after editing the code | `sudo systemctl restart robot.service` |
| See if it is running | `sudo systemctl status robot.service` |
| Read the log | `tail -f ~/robot_server.log` |

The "Shut down Pi" button on the phone page uses `sudo -n poweroff`. It only works if the `admin` user is allowed to run `poweroff` without a password.

### Part 5: Get back into the Pi (any time)

Join your laptop to `RobotNet`, then:

```bash
ssh admin@192.168.4.50
```

---

## How to activate the robot (event-day checklist)

**Before the event (do this the day before):**

- [ ] Charge the 12 V motor battery.
- [ ] Check all grounds are joined and all wires are tight.
- [ ] Test the tray with the TRAY UP / TRAY DOWN buttons **with the tray empty**.
- [ ] Enroll the guest's face in similar lighting to the venue, or do a quick re-enroll on the day.
- [ ] Test one full run: ENROLL, START, tray up, STOP, GO HOME, tray down, robot returns.
- [ ] Mark the start spot on the floor.

**On the day, in this order:**

1. Place the robot on its **start spot**, with the tray **down** and a clear floor ahead.
2. Switch on the **5 V logic supply** (Pi and ESP32) and the **servo supply**.
3. Wait about **60 to 90 seconds** for the Pi to boot and the server to start.
4. Switch on the **motor battery** switch (keep your hand near it).
5. On your phone: turn **mobile data off**, then join the WiFi **RobotNet** (password in your sketch).
6. Open a browser and go to: **http://192.168.4.50:5000**
7. Check the **ROBOT LINK** light is **green**. If red, see [Troubleshooting](#failures-and-how-to-solve-them).
8. Enter the guest's name and tap **ENROLL FACE**. Face the camera and move your head slightly between snapshots. Wait for "Enrolled".
9. Place the robot at its starting position, with the guest standing far enough away (about 2 to 3 m in front).
10. Tap **START**. The robot scans, recognises the guest, raises the tray, and drives toward them.
11. When the guest has taken the certificate, tap **GO HOME**. The tray lowers, then the robot drives back.
12. Tap **STOP** at any time to stop immediately.
13. At the end: tap **Shut down Pi**, wait **15 seconds**, then switch off the power.

---

## Using the phone page

| Control | What it does |
|---------|--------------|
| **ENROLL FACE** | Takes up to 8 snapshots of one face using the robot's camera and saves them |
| **START** | Starts face tracking. The robot begins moving once the guest is recognised |
| **STOP** | Stops tracking and the wheels immediately. Always works |
| **GO HOME** | Lowers the tray, then replays the recorded path in reverse |
| **Set home here** | Treats the robot's current spot as the new start. Forgets the recorded path |
| **TRAY UP / TRAY DOWN** | Manual tray control for testing, or when GO HOME is not available |
| **Shut down Pi** | Safely powers off the Pi (under "Power") |

Status boxes:

- **Target:** LOCKED means the guest is recognised. SEARCH means still looking.
- **Distance:** estimated distance to the guest's face, in metres.
- **Yaw:** how far the guest's head is turned. Over 18 degrees means "turned away".
- **Action:** what the robot is doing (approaching, steer left, in position, and so on).
- **ROBOT LINK:** green means the Pi can reach the ESP32.

---

## Configuration and tuning

All settings are at the top of `robot_server.py`.

| Setting | Default | What it does |
|---------|---------|--------------|
| `FOCAL_LENGTH` | 1786.7 | Camera calibration for distance (calibrated at 1 m). Recalibrate if distances are wrong |
| `REAL_FACE_WIDTH_MM` | 150 | Assumed face width |
| `MATCH_THRESHOLD` | 0.5 | Face match strictness. Lower = stricter, higher = more forgiving (and more false matches) |
| `STOP_DIST` | 1.0 | Stop this far from the guest (metres) |
| `SLOW_DIST` | 1.6 | Start slowing here (metres) |
| `SPEED_FAST` / `SPEED_SLOW` | 100 / 85 | Driving and turning speeds |
| `YAW_THRESHOLD` | 18 | Degrees of head turn before the robot circles |
| `SWAP_STEERING` | True | Flip this if the robot turns away from the guest instead of toward them |
| `CONFIRM_FRAMES` | 3 | Matching frames needed before the robot moves |
| `MAX_MISSES` | 15 | Missed frames before the robot says "target lost" |
| `HOME_SCALE_MOVE` | 1.0 | Return distance multiplier. Over 1 drives back further, under 1 shorter |
| `HOME_SCALE_TURN` | 1.0 | Same for turns. Turns skid, so tune after a floor test |
| `LOW_LIGHT_TARGET` | 110 | Frames darker than this get brightened |
| `MAX_EXPOSURE_US` | 100000 | Camera may expose up to 1/10 s in the dark |
| `TRAY_UP_WHEN` | `"identified"` | `"identified"`: tray up as soon as the guest is recognised. `"arrived"`: tray up only when the robot has stopped in front of the guest |
| `TRAY_TRAVEL_S` | 2.0 | Seconds the Pi waits for the tray to finish lowering before driving home |

ESP32 settings (top of `esp32_6wd_car.ino`):

| Setting | Default | What it does |
|---------|---------|--------------|
| `targetSpeed` / `turnSpeed` | 100 / 85 | Default speeds if the Pi hasn't sent any |
| `RAMP_STEP` / `RAMP_TICK_MS` | 6 / 20 | Speed ramp: smooth start and stop |
| `BRAKE_PWM` / `BRAKE_MS` | 80 / 100 | Active brake strength and duration |
| `TRAY_STEP_MS` | 15 | Milliseconds per degree. Larger = slower tray |
| `SERVO_A_TRIM` / `SERVO_B_TRIM` | 0 | Degrees added to each servo, to level the tray |
| `SERVO_MIN_US` / `SERVO_MAX_US` | 500 / 2400 | Pulse range. Adjust to your servo's datasheet |

---

## HTTP commands (ESP32 API)

The ESP32 answers at `http://192.168.4.1/`.

| Command | Action |
|---------|--------|
| `/F` `/B` | Forward / backward |
| `/L` `/R` | Turn left / right |
| `/S` | Stop (active brake) |
| `/SPD?v=100` | Set forward speed (no argument = read only) |
| `/TURNSPD?v=85` | Set turning speed |
| `/TRAYUP` | Raise the tray |
| `/TRAYDOWN` | Lower the tray |
| `/TRAY` | Read the current tray angle (0 = down, 90 = up) |

You can test the robot from any browser on `RobotNet` without the Pi, for example `http://192.168.4.1/TRAYUP`.

---

## Failures and how to solve them

### Connection problems

**The phone page does not open (http://192.168.4.50:5000)**
- Check the phone is on `RobotNet`, not your home WiFi.
- Turn **mobile data off**. Phones often silently switch to mobile data because `RobotNet` has no internet.
- Wait 60 to 90 seconds after power-on for the Pi to boot.
- Check the Pi has the fixed address `192.168.4.50` and the server is running: `sudo systemctl status robot.service`.
- Check the log: `tail -f ~/robot_server.log`.

**ROBOT LINK is red**
- The Pi cannot reach the ESP32. Check the ESP32 has power and `RobotNet` appears on your phone.
- The Pi may not be on `RobotNet`. See Part 3 of the setup.
- Reboot the ESP32, wait 10 seconds, then reboot the Pi.

**RobotNet does not appear**
- ESP32 not powered, or the firmware failed to start. Open the Serial Monitor and look for the "IP: 192.168.4.1" message.
- Check the 5 V rail voltage. A weak supply can make the ESP32 reset repeatedly.

**The Pi is stuck on RobotNet and has no internet when I need to update it**
- Switch the ESP32 off and reboot the Pi. The Pi then falls back to your home WiFi.

### Camera and recognition problems

**Camera error when tracking starts**
- Most likely cause is the longer-exposure setting not being supported. In `open_camera()` in `robot_server.py`, remove the `controls={...}` argument.
- Check the camera ribbon cable is seated firmly (with the Pi powered off).
- Only one thing can use the camera at once. Tap STOP and wait for IDLE before starting something else.

**"Saw 0 faces" or "Saw 2 faces" while enrolling**
- Enrollment needs exactly **one** face in view. Make sure nobody is behind you.
- Improve the lighting and face the camera directly.
- If you get fewer than 3 good snapshots, the old enrolled face is kept. Try again.

**Robot never recognises the guest ("closest match 0.6")**
- The match must be under `MATCH_THRESHOLD` (0.5). Re-enroll in the same lighting as the venue.
- Enroll with the face slightly turned between snapshots so the robot knows more angles.
- Remove hats, sunglasses, and masks while enrolling and during the run.
- Raise `MATCH_THRESHOLD` slightly (for example 0.55). Do not go much higher, or it may match the wrong person.

**Recognition is poor in dim light**
- Add light on the guest's face if you can. This helps more than any code change.
- Raise `LOW_LIGHT_TARGET` or lower `LOW_LIGHT_MIN_GAMMA` (stronger brightening adds noise).
- In the dark the camera slows to about 10 frames per second, so the robot reacts slower.

**Robot says "target lost" often**
- Guest too far, too dark, or too turned away. Stand within about 3 m and look toward the camera.
- Increase `MAX_MISSES` for more patience.

**Distance reading is wrong**
- Recalibrate `FOCAL_LENGTH`: stand exactly 1 m from the camera, read the face width in pixels, and compute `FOCAL_LENGTH = (pixel_width x 1000) / 150` if you keep `REAL_FACE_WIDTH_MM = 150`.
- Different faces have different widths, so expect some error of a few centimetres.

**`mediapipe` crashes**
- It does not work on this Pi. The project uses `face_recognition` (dlib) instead.

### Driving problems

**Robot turns AWAY from the guest while approaching**
- Flip `SWAP_STEERING` in `robot_server.py` (True to False, or False to True).

**Robot drives in the wrong direction (forward goes backward)**
- Swap the two motor wires on that side, or swap the forward/reverse PWM pins in the sketch.

**One side does not move**
- Check that driver's B+ / B- supply and both enable pins (R_EN, L_EN).
- Test the side directly in a browser: `http://192.168.4.1/F`.

**Robot jerks, resets, or loses WiFi when starting to move**
- The motor current is dropping the voltage. Check the battery charge, the fuse, wire thickness, and that the logic boards are on the regulated 5 V rail.
- Add a large capacitor across the logic rail if resets continue.

**Robot overshoots the stop point**
- Lower `SPEED_FAST` / `SPEED_SLOW`, or start slowing earlier by raising `SLOW_DIST`.
- Increase `BRAKE_PWM` or `BRAKE_MS` a little (not too much, or the robot jerks backward).

**Robot keeps circling and never approaches**
- It thinks the guest's head is turned away (`yaw` over `YAW_THRESHOLD`). Ask the guest to face the camera, or raise `YAW_THRESHOLD`.

**Robot keeps driving when WiFi drops**
- This is a known limitation: the ESP32 keeps its last command. **Keep the motor-battery switch within reach at all times.**

### GO HOME problems

**GO HOME button is greyed out**
- No driving has been recorded yet. Use TRAY DOWN to lower the tray manually.
- Or tracking is still running. Tap STOP first.

**Robot does not return exactly to the start spot**
- It replays timed moves blindly, so small errors build up, especially from turns skidding.
- Tune `HOME_SCALE_MOVE` (forward/back legs) and `HOME_SCALE_TURN` (turns) after a floor test. Change them by 0.05 to 0.1 at a time.
- Different floor surfaces behave differently. Test on the venue floor if you can.

**"Could not lower the tray (robot link down) - not driving"**
- The Pi could not reach the ESP32. Fix the link first, then tap GO HOME again.

**Robot drives into an obstacle on the way home**
- There are no obstacle sensors, so GO HOME reverses blind. Clear the path, and keep a person near the robot.

### Tray problems

**Tray does not move**
- Check the servo supply is on, grounds are joined, and signal wires are on GPIO 22 and 23.
- Test in a browser: `http://192.168.4.1/TRAYUP` and `/TRAYDOWN`.

**Tray is not level (one side higher)**
- Adjust `SERVO_A_TRIM` and `SERVO_B_TRIM` in the sketch (in degrees), or re-seat the servo horns.

**Servos fight each other, buzz, or get hot**
- They are out of calibration. One is pushing against the other through the tray. Fix the trim values and the horn positions.

**Servos jitter, or the ESP32 resets when the tray moves**
- The servos are drawing too much from the wrong supply. Use a separate 5 to 6 V supply with enough current, with grounds joined.

**Tray cannot lift the certificate**
- The servos are too weak for the load and linkage. Use stronger servos, shorten the lever arm, or lighten the tray.

**Tray jumps when powered on**
- Power the robot on with the tray **down**. The firmware starts at the down position.

**Tray goes up too early (while the robot is still driving)**
- Set `TRAY_UP_WHEN = "arrived"` in `robot_server.py` so it rises only after the robot stops.

### ESP32 will not boot or upload

- GPIO 12 is a boot "strapping" pin. If the board will not flash or boots strangely, disconnect the wire on GPIO 12 while uploading, then reconnect it.
- Use a data-capable USB cable, and hold the BOOT button while uploading if needed.
- If you see errors about `ledcSetup` not found, you are using Arduino core 3.x. Install core 2.x, or update the PWM code to the 3.x functions.

### Pi and software problems

**`dlib` installation takes very long or fails**
- Compiling takes a long time on the Pi. Make sure `cmake` and `build-essential` are installed and the Pi has enough free storage and cooling.

**`picamera2` not found inside the virtual environment**
- Create the environment with `--system-site-packages`, as in the setup steps.

**Server does not start on boot**
- Check `sudo systemctl status robot.service` and `~/robot_server.log`.
- Check the paths in `run_robot.sh` and `robot.service` match your files.

**Shut down Pi button does nothing**
- The `admin` user needs passwordless permission to run `poweroff`.

**I lost the enrolled face after re-flashing the Pi**
- `enrolled_faces.pkl` lives only on the Pi. Re-enroll from the phone page.

---

## Safety notes

- **Keep the motor-battery switch within reach at all times.** Treat it as the real emergency stop.
- Keep people clear of the wheels while the robot is moving.
- Stop distance is about 1 m. Do not reduce it much without testing carefully around people.
- Test the tray with nothing on it first, then with a certificate.
- Fuse the battery line.
- Do not leave the robot powered and unattended.
- Charge and store LiPo/Li-ion batteries following the manufacturer's safety instructions.
- The face data is personal. Keep `enrolled_faces.pkl` out of this repository and delete it when the event is over if the guest asks.

---

## Known limitations

- No safety timer on the ESP32: if WiFi drops while moving, the robot keeps its last command.
- No obstacle sensing. GO HOME reverses blind.
- GO HOME replays timed moves, so accuracy depends on the floor surface and battery level.
- Distance comes from the camera only. There is no laser or ultrasonic sensor.
- Only one guest can be enrolled at a time.
- The tray moves only up and down. It does not extend toward the guest, so the guest must reach the tray at the 1 m stop distance, or you must reduce `STOP_DIST` carefully.
- The WiFi password is stored in the source code.

---

## Future improvements

- Add a watchdog on the ESP32 that stops the motors if no command arrives for a short time
- Add ultrasonic or time-of-flight sensors for obstacle detection and a safer stop distance
- Add wheel encoders so GO HOME is accurate
- Add an extending tray or a short arm so the guest does not need to step forward
- Support several enrolled guests
- Add a "tray down" step automatically after the certificate is taken (for example with a weight or IR sensor)

---



## Author

Navindu Subasinghe, Computer Science undergraduate at General Sir John Kotelawala Defence University.
