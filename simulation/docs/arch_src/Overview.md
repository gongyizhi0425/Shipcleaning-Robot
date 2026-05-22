```mermaid
flowchart LR;

    %% ==== Hardware & Drivers ====
    subgraph HW[STM32 Hardware]
        STM[STM32 Motor-Servo-Controller<br>no micro-ROS]
        MotorDrv[Motor/Steering Driver ESC PWM]
    end

    subgraph SDK[Python SDK Serial Protocol]
        SDKBoard[Board SDK<br>devrrc 1Mbaud<br>Framing + CRC8]
    end

    SDKBoard -->|UART 1Mbaud| STM

    %% ==== External Sources ====
    subgraph EXT[External Sources]
        CMD[cmd_vel]
        CAMERA[ascamera camera_publisher rgb0 image]
        SCAN[scan_raw]
    end

    %% ==== ROS 2 on Raspberry Pi ====
    subgraph RPI[ROS 2 on Raspberry Pi]
        %% Bridge-Node
        subgraph RC[ros_robot_controller Bridge-Node]
            RCnode[ros_robot_controller<br>Serial-Bridge STM]
            RCpub[Publishes: imu_raw, joy, sbus, battery, button]
            RCcmd[Subscribes: set_led, set_buzzer, set_rgb, set_oled<br>set_motor, bus_servo_set_state<br>bus_servo_set_position, pwm_servo_set_state<br>enable_reception]
            RCsrv[Services: bus_servo_get_state<br>pwm_servo_get_state<br>init_finish]
        end

        RCnode -->|Subscribes| SDKBoard

        %% Driving & Odom-Node
        subgraph CTRL[controller odom_publisher Driving & Odom-Node]
            OP[odom_publisher<br>integrates cmd_vel to odom_raw<br>calculates Wheel/Steering Setpoints]
        end

        %% RF2O
        subgraph LIDAR[RF2O Laser Odometry]
            RF2O[rf2o_laser_odometry<br>Scan-Matching to Pose]
        end

        %% IMU-Filter
        subgraph IMUF[IMU Filter Node]
            IMUFnode[imu_filter<br>smoothes IMU to imu]
        end

        %% EKF
        subgraph EKF[robot_localization EKF]
            EKFnode[ekf_filter_node<br>world_frame: odom<br>Fusion: odom_raw + odom_rf2o + imu]
        end
    end

    %% ==== Data Sources to ROS ====
    CAMERA -->|image| YOLO[YoloV5 Detect]
    CAMERA -->|image| MED[MediaPipe Detect]
    YOLO -->|detections| OBJ[ObjTrack Object Tracking]
    MED -->|features| OBJ

    %% Lidar scan flow
    SCAN -->|scan_raw| LID[LidarCtrl Lidar]

    %% Command flows to controller topic
    OBJ -->|controller_cmd_vel| OP
    HANDG[HandGesture App] -->|controller_cmd_vel| OP
    LID -->|controller_cmd_vel| OP
    LINE[LineFollow App] -->|controller_cmd_vel| OP
    HT[HandTrack Node] -->|controller_cmd_vel| OP
    CMD -->|teleop cmd_vel| OP

    %% Controller uses two cmd_vel inputs: app-level cmd_vel and planner-level controller_cmd_vel
    Teleop[Teleop/App<br>Joystick/Keyboard] -->|cmd_vel| OP
    Planner[Nav2 Planner/Controller<br>Autonomy] -->|controller_cmd_vel| OP

    %% Bridge-Node I O
    RCnode -->|publishes| RCpub
    RCnode -->|offers| RCsrv
    RCcmd -->|subscribes| RCnode

    %% IMU-Path
    RCpub -->|imu_raw| IMUFnode
    IMUFnode -->|imu| EKFnode

    %% Lidar-Odom
    RF2O -->|odom_rf2o| EKFnode

    %% Kinematic Odom from Setpoint Velocities
    OP -->|odom_raw| EKFnode

    %% Motor/Steering Commands complete Signal Path
    OP -->|ros_robot_controller_set_motor<br>ros_robot_controller_pwm_servo_set_state| RCcmd
    RCcmd -->|Serial Commands| SDKBoard

    %% EKF Output
    EKFnode -->|odometry_filtered remap: odom<br>TF: odom to base_footprint| EKFnode

    %% Nav2
    EKFnode -->|odometry filtered odom topic| Planner
    
    classDef rednode fill:#ffecec,stroke:#ff0000,stroke-width:2px,color:#800000;
    class EKFnode,RCnode,Planner,RCpub,RCcmd,RCsrv,SDKBoard,STM,MotorDrv,OP,IMUFnode rednode

```