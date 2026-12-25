# TEKNOFEST Autonomous Forklift

**Embedded software of an autonomous forklift, TEKNOFEST Digital Technologies in Industry Competition**

Miras Team (Miras Takımı), Sakarya · February 2025 – September 2025

🏆 **4th place in Türkiye** and the **Most Original Design Award**

[![The vehicle with its roller conveyor frame; click to watch the video](docs/vehicle.jpg)](https://www.youtube.com/watch?v=EvTOmKzTlBM)

▶ [Watch the video](https://www.youtube.com/watch?v=EvTOmKzTlBM)

## My role

I developed the embedded software and these algorithms:

- **Docking:** approaching the station by following a line with the camera
- **Sensors and peripherals:** the software for the sensors and the peripheral units

I also worked with **ROS** to a limited extent. Mechanical design, power electronics and the other software were the work of the team.

**Tools:** Raspberry Pi, Arduino, camera, LiDAR, RFID, UART, PWM

## Arduino code

[`arduino/vehicle_controller/vehicle_controller.ino`](arduino/vehicle_controller/vehicle_controller.ino) drives the motors, reads the sensors and handles the safety functions. It receives commands from the Raspberry Pi over serial (9600 baud). Code comments are in Turkish.

- **Motor control:** PWM from -255 to 255 for each wheel, with a 1.5 ms dead time when the direction changes
- **Emergency stop:** the button stops both motors and turns the buzzer on
- **Connection loss:** the motors stop if no message arrives for 2 seconds
- **Reverse warning:** the buzzer turns on and off every 500 ms while both wheels run backwards
- **IMU:** acceleration from the ADXL345 and angular rate from the ITG3200 over I2C

### Serial messages

| Direction | Message | Meaning |
| --- | --- | --- |
| To Arduino | `<1>` | Request the sensor data |
| To Arduino | `<2,right,left,buzzer>` | Set the PWM of the two wheels and the buzzer |
| From Arduino | `1,voltage,crashed,emergency,ax,ay,az,gx,gy,gz` | Reply to both messages. `voltage` is the raw ADC reading, and `emergency` is 0 while the button is pressed |

### Pins

| Pin | Connection |
| --- | --- |
| 11, 10 | Right motor, forward and reverse PWM |
| 6, 5 | Left motor, forward and reverse PWM |
| 2 | Buzzer |
| 3, 4 | Emergency stop and reset buttons |
| 7 | Crash sensor (reading disabled in this version) |
| 8, 9 | Warning LEDs |
| A0 | Battery voltage |

The encoder, QTR line sensor and MPU6050 parts are commented out in this version.

**Build:** open the sketch in the Arduino IDE, select **Arduino Mega 2560** and install the **Adafruit ADXL345** library with its dependencies.

## System design

The sections below come from the team's Project Detail Report of June 2025, before the vehicle was built, so some parts differ from the final vehicle. For example, the report gives the motor PWM signals to an STM32, while in the code above the Arduino generates them. The report describes it as an AGV (automated guided vehicle) that moves crates between stations on a roller frame, based on the karakuri principle: the load slides by its own weight, without an extra actuator.

![System block diagram](docs/system-block-diagram.png)

| Unit | Task |
| --- | --- |
| Raspberry Pi 5 | Image processing, route planning, network communication and user interface |
| Arduino Mega | Reads the encoders, RFID, IMU, GPS, IR line sensor, edge sensors and battery voltage |
| STM32 | Turns the duty cycle values from the Raspberry Pi into PWM signals for the motor drivers |

### Sensors

| Sensor | Use |
| --- | --- |
| Camera | Line following and task verification |
| RPLIDAR A1M8 | Mapping and obstacle detection |
| RFID and QR readers | Station identification and task data |
| Encoders | Wheel speed and distance |
| IMU | Balance and heading |
| IR line sensor | Position over the line |
| Edge sensors | Stop the vehicle on contact |

## Task algorithm

![Task algorithm](docs/task-algorithm.png)

- **Line following:** the camera image is processed with OpenCV, and PID control keeps the vehicle on the line.
- **Motor control:** target direction and speed become PWM duty cycles, which are sent over UART.
- **Obstacles:** when the LiDAR sees an obstacle closer than the threshold, the vehicle stops. Avoidance commands have priority over navigation commands.

## ROS 2 structure

Each sensor and algorithm is planned as a separate node:

| Node | Task | Type |
| --- | --- | --- |
| `lidar_sensor_node` | Publishes LiDAR data | Publisher |
| `imu_sensor_node` | Publishes IMU data | Publisher |
| `gps_sensor_node` | Publishes GPS position | Publisher |
| `ir_sensor_node` | Publishes IR sensor data | Publisher |
| `camera_sensor_node` | Publishes camera data | Publisher |
| `qr_reader_node` | Processes the QR code image | Publisher |
| `battery_monitor_node` | Monitors and publishes the battery state | Publisher |
| `avoidance_node` | Obstacle avoidance | Publisher and subscriber |
| `task_manager_node` | Task management and commands | Publisher and subscriber |
| `karakuri_controller_node` | Sends mechanism commands to the STM32 | Subscriber |
| `motor_controller_node` | Sends PWM values to the motors | Subscriber |
