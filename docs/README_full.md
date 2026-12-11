# Smart Cart Follow-Me Robot — ROS 2 Jazzy

> **ฉบับละเอียด** — README หลักที่อ่านง่ายกว่าอยู่ที่ [../README.md](../README.md) ไฟล์นี้เก็บรายละเอียดทุกการทดลอง ตารางผลทุกรอบ ประวัติการแก้ และ FAQ

<p align="center">
  <img src="https://img.shields.io/badge/ROS_2-Jazzy-22314E?logo=ros&logoColor=white" alt="ROS 2 Jazzy">
  <img src="https://img.shields.io/badge/Gazebo-Harmonic-FF6600" alt="Gazebo Harmonic">
  <img src="https://img.shields.io/badge/Sensor-UWB_%2B_LiDAR-2E7D32" alt="UWB + LiDAR">
  <img src="https://img.shields.io/badge/Python-3.12-3776AB?logo=python&logoColor=white" alt="Python 3.12">
</p>

ระบบจำลองรถเข็นซื้อของที่เดินตามผู้ใช้เองในซูเปอร์มาร์เก็ต ผู้ใช้ถือ **UWB tag** ส่วนรถติด UWB anchor 4 ตัวที่มุมรถ รถหาตำแหน่งผู้ใช้ด้วย trilateration แล้วกรองด้วย **Kalman filter** จากนั้น**วิ่งตามรอยทางที่ผู้ใช้เดินผ่าน (breadcrumb)** ให้ห่าง 1.0 m ตามรอยทาง (หยุดเมื่อระยะตรงต่ำกว่า 1.2 m) เลี้ยวอ้อมหัวชั้นวางตามทางเดียวกับผู้ใช้ การตามรอยทางมีให้เลือก 3 แบบ คือ P-control (ค่าเริ่มต้น), **LQR** ที่ใช้ gain จาก Riccati equation และ **MPC** ที่วางแผนความเร็วล่วงหน้า 2 วินาทีโดยใส่ constraint ของล้อและระยะห่างจากชั้นวางไว้ใน QP (มีแบบเดิมที่วิ่งตรงเข้าหาผู้ใช้ `follower:=direct` ไว้เทียบด้วย) โดยมี **LiDAR และ ultrasonic** คอยชะลอเมื่อมีคนอยู่ข้างหน้า หยุดรอ หลบ หรือหยุดเมื่อเจอสิ่งกีดขวาง ทั้งระบบรันใน Gazebo Harmonic เปิดได้ด้วย launch file เดียว และสั่งงานผ่านปุ่มรีโมตใน terminal นอกจากนี้มีส่วนทดลอง 2 ส่วน คือ **โหมดเรียกรถ (SUMMON)** ที่ให้รถวิ่งมาหาผู้ใช้เองแล้วอ้อมชั้นวางด้วย Bug algorithm โดยไม่ต้องมีแผนที่ ([ข้อ 5.9](#59-โหมดเรียกรถ-summon)) และ **IMU + EKF** ที่รวม gyro กับ wheel odometry ให้ตำแหน่งรถไม่ drift ([ข้อ 4.6](#46-imu--ekf-localizationekf))

> **ขอบเขต:** โปรเจกต์นี้ทำใน simulation เท่านั้น (Gazebo Harmonic) ไม่มี hardware จริง ผลทั้งหมดวัดจาก ground truth ของ Gazebo และการจำลอง offline ส่วน micro-ROS / STM32 เป็นงานต่อ

<p align="center">
  <a href="docs/media/demo.mp4"><img src="media/demo.webp" width="720" alt="Demo (6x speed)"></a>
</p>

> 🎬 **[วิดีโอสาธิตความเร็วจริง (docs/media/demo.mp4, ประมาณ 5 นาที)](media/demo.mp4)** — ภาพด้านบนเร่งความเร็ว 6 เท่า
>
> วิดีโอมี 6 ตอน แต่ละตอนเปิด sim ใหม่ กล้องมองจากด้านบน
> 1. **MANUAL** ขับรถด้วย `cart_teleop_node` แล้วขับเข้าหาผู้ใช้ safety layer ลดความเร็วแล้วหยุดรถเอง จากนั้นถอยออกได้
> 2. **FOLLOW และปุ่มรีโมต** IDLE รถไม่ขยับ → FOLLOW รถตามรอยทาง → STOP รถหยุดทันที → FOLLOW อีกครั้ง รถตามทัน
> 3. **เลี้ยวกลับรถชิดหัวชั้นวาง** รถวิ่งตามรอยทาง ไม่ตัดมุมเข้าชั้นวาง
> 4. **คนเดินตัดหน้า** รถชะลอเหลือ 0.3 m/s แล้วตามต่อ
> 5. **คนยืนขวางหน้ารถ** รถหยุดรอ แล้วกลับไปตามรอยทางเมื่อทางโล่ง
> 6. **มีคนเดินสุ่มในร้าน** เลี้ยวกลับรถรอบชั้นวางโดยไม่ชนใคร
>
> บนจอ: จุดสีส้มคือรอยทาง (breadcrumb) ที่รถกำลังตาม แถบสีแดงคือสิ่งที่รถกำลังทำ (จาก log ของ node) แถบล่างแสดงโหมด ระยะถึงผู้ใช้ (จาก Gazebo) ความเร็วที่ส่งให้ล้อ และสัดส่วนความเร็วที่ safety layer ปล่อยผ่าน

<p align="center">
  <a href="docs/media/demo_controllers.mp4"><img src="media/demo_controllers.webp" width="720" alt="P, LQR and MPC on the tight U-turn (6x speed)"></a>
</p>

> 🎬 **[วิดีโอเทียบ controller (docs/media/demo_controllers.mp4, ประมาณ 3 นาที)](media/demo_controllers.mp4)** — ฉากเลี้ยวกลับรถชิดหัวชั้นวาง (`tight`) ฉากเดียวกัน 3 รอบ เปลี่ยนแค่ controller
> 1. **P-control** (ค่าเริ่มต้น, `follower:=breadcrumb`) เล็ง carrot ข้างหน้า 0.8 m
> 2. **LQR** (`follower:=lqr`) ใช้ gain จาก Riccati equation และวัด error ที่จุดใกล้สุดของรอยทาง ([ข้อ 5.8](#58-lqr-ตรวจ-gain-ของ-p-control))
> 3. **MPC** (`follower:=mpc`) วางแผน 2 วินาทีล่วงหน้าเป็น QP ([ข้อ 5.7](#57-mpc-ตามรอยทาง-followermpc))
>
> กล่องสีน้ำเงินมุมขวาล่างบอกว่ากำลังใช้ controller ไหน แถบสีแดงขึ้นว่า "sharp turn" ตอนรอยทางหักแรงจน LQR หรือ MPC ส่งให้ P หันรถก่อน สร้างด้วย `scripts/demo/record_demo.py --controllers` วิดีโอเดิมด้านบนยังเป็นของ P-control เหมือนเดิม


## รถทำอะไรได้บ้าง

| ความสามารถ | ทำอย่างไร | อ่านต่อ |
|---|---|---|
| **ตามผู้ใช้ (FOLLOW, ปุ่ม 2)** | หาตำแหน่งผู้ใช้จาก UWB 4 anchor (trilateration + Kalman filter) แล้ววิ่งตามรอยทางที่ผู้ใช้เดิน (breadcrumb) ห่าง 1 m เลี้ยวอ้อมหัวชั้นวางตามทางเดียวกับผู้ใช้ ไม่ตัดมุม | [5.1](#51-หาตำแหน่งผู้ใช้-trilateration--kalman-filter), [5.2](#52-ตามรอยทางของผู้ใช้-20-hz) |
| **เลือก controller ได้ 3 แบบ** | P-control (ค่าเริ่มต้น), LQR, MPC (QP มี constraint ของล้อและระยะชั้นวาง) และแบบวิ่งตรงเข้าหาผู้ใช้ไว้เทียบ (`follower:=`) | [5.6–5.8](#57-mpc-ตามรอยทาง-followermpc) |
| **เรียกรถมาหา (SUMMON, ปุ่ม 4)** | วิ่งไปหาผู้ใช้เองจนห่าง 1 m แล้วหยุด อ้อมชั้นวางด้วย Bug algorithm (เดินเลียบขอบ, เลือกข้างแบบ TangentBug) โดยไม่ต้องมีแผนที่ | [5.9](#59-โหมดเรียกรถ-summon) |
| **แยกคนกับชั้นวาง** | กลุ่มจุด LiDAR ที่เล็กกว่า 0.7 m หรือขยับ คือคน: ชะลอเหลือ 0.3 m/s หรือหยุดรอ ส่วนชั้นวางคือสิ่งกีดขวาง: หลบหรืออ้อม | [5.3](#53-หลบสิ่งกีดขวางด้วย-lidar) |
| **Safety layer** | `obstacle_stop_node` เป็นชั้นสุดท้ายก่อนถึงล้อ ลดความเร็วตามระยะของที่ใกล้สุดจาก LiDAR และ ultrasonic หยุดเมื่อเซนเซอร์เงียบ ใช้กับทุกโหมด | [5.4](#54-safety-layer-obstacle_stop_node) |
| **ปุ่มรีโมตและโหมด** | STOP (1), FOLLOW (2), IDLE (3), SUMMON (4) ผ่าน service `/nav/set_mode` และขับเองได้ (MANUAL) โดยยังผ่าน safety | [3](#3-การควบคุมผู้ใช้และรถ) |
| **Watchdog** | UWB หาย 1 s รถหยุด หาย 5 s กลับเป็น IDLE เอง `navigation_node` ล่มแล้วรถหยุดเอง (heartbeat) ปฏิเสธ FOLLOW/SUMMON ถ้าไม่ได้ยิน UWB | [5.5](#55-โหมดและ-watchdog-navigation_node) |
| **IMU + EKF (ทางเลือก)** | `localization:=ekf` รวม gyro กับ wheel odometry ด้วย `robot_localization` error ตำแหน่งหลังวิ่ง 19 m ลดจาก 1.8 m เหลือ 0.02 m | [4.6](#46-imu--ekf-localizationekf) |
| **เลือกชั้นขับล้อและตำแหน่งเซนเซอร์** | `drive:=gz` หรือ `ros2_control`, `sensor_layout:=basket` หรือ `bumper` | [4.1](#41-รถ-smart_carturdfxacro), [4.2](#42-kinematics-ของรถ) |
| **วางรถและผู้ใช้ที่ไหนก็ได้** | `cart_x/cart_y/cart_yaw`, `person_x/person_y/person_yaw` ระบบไม่ผูกกับจุดเกิด | [6.13](#613-วางรถและผู้ใช้ที่จุดเริ่มอื่น) |
| **ทดสอบและวัดผล** | สคริปต์ใน sim วัดจาก ground truth (follow, summon, drift ของ odom, UWB หาย/ถูกบัง) และ unit test 65 ข้อ | [6](#6-ผลการทดสอบ) |

## เงื่อนไขการทำงาน

ระบบออกแบบและทดสอบภายใต้เงื่อนไขเหล่านี้ นอกเงื่อนไขยังไม่ได้ทดสอบ หรือรู้แล้วว่าใช้ไม่ได้

| เรื่อง | เงื่อนไข | ถ้าไม่เป็นตามนี้ | อ่านต่อ |
|---|---|---|---|
| สภาพแวดล้อม | simulation (Gazebo Harmonic) เท่านั้น ร้านปิด พื้นเรียบแนวราบ | ทางลาดหรือพื้นต่างระดับใช้ไม่ได้ LiDAR สแกนระนาบเดียว (2D) และ odometry กับ EKF คิดแบบ 2D (`two_d_mode`) | [4.4](#44-ห้อง-supermarketsdf), [4.6](#46-imu--ekf-localizationekf) |
| ผู้ใช้ | 1 คนถือ UWB tag 1 ตัว | คนอื่นที่ไม่มี tag ถูกมองเป็นสิ่งกีดขวาง ไม่ใช่ผู้ใช้ | [4.5](#45-model-ของการวัด-uwb), [9](#9-เหตุผลของการออกแบบ-faq) |
| ระยะ UWB | tag ห่างรถไม่เกิน 10 m | เกิน 10 m ไม่มีข้อมูล รถหยุด และสั่ง FOLLOW / SUMMON ไม่ได้ | [4.5](#45-model-ของการวัด-uwb), [6.12](#612-โหมดเรียกรถ-summon) |
| ก่อนเข้าโหมด | FOLLOW และ SUMMON ต้องได้ยิน UWB ภายใน 1 s ล่าสุด | `/nav/set_mode` ตอบปฏิเสธ รถอยู่โหมดเดิม | [3](#3-การควบคุมผู้ใช้และรถ), [5.5](#55-โหมดและ-watchdog-navigation_node) |
| การตาม | รถตามห่าง 1 m ตามรอยทาง หยุดเมื่อระยะตรงต่ำกว่า 1.2 m และออกตัวอีกครั้งที่ 1.6 m ผู้ใช้เดินได้ถึงประมาณ 0.6 m/s (ความเร็วที่ทดสอบ) รถเร็วสุด 0.8 m/s, 1.2 rad/s | ผู้ใช้เดินเร็วกว่ารถนาน ๆ จะห่างขึ้นเรื่อย ๆ และถ้าเกิน 10 m สัญญาณหาย | [5.2](#52-ตามรอยทางของผู้ใช้-20-hz), [4.2](#42-kinematics-ของรถ) |
| ล้อ | ล้อขับไม่ไถล (ความเร่งข้างสูงสุด 0.96 m/s² ต่ำกว่า μg ≈ 5.9 m/s²) | ล้อลื่นแล้ว wheel odom คลาด ใช้ `localization:=ekf` ช่วยแก้มุมได้ | [4.2](#42-kinematics-ของรถ), [6.11](#611-imu--ekf-เทียบกับ-wheel-odometry) |
| LiDAR | วัดได้ 0.12–12 m, follow node ใช้ทุกจุดที่เห็น (`basket` 360°, `bumper` 270°), safety ใช้กรวยหน้า ±45° | ของที่ใกล้กว่า 0.12 m (เช่นสินค้าในตะกร้า) ถูกอ่านเป็นทางโล่ง ของเตี้ยกว่าระนาบ LiDAR (0.425 m แบบ `basket`) มีแค่ ultrasonic หน้ารถเห็น | [4.1](#41-รถ-smart_carturdfxacro), [5.4](#54-safety-layer-obstacle_stop_node) |
| คนกับชั้นวาง | คน = ก้อนจุดเล็กกว่า 0.7 m หรือขยับเกิน 0.15 m ใน 1 s · จุดในวง 0.45 m รอบผู้ใช้ถูกตัดทิ้ง | ปลายชั้นวางหรือกล่องเล็กถูกนับเป็นคน (รถชะลอหรือรอ ไม่หลบ) | [5.3](#53-หลบสิ่งกีดขวางด้วย-lidar) |
| Safety | ของใกล้สุด < 1.5 m เหลือ 80 %, < 0.8 m เหลือ 50 %, < 0.4 m ห้ามเดินหน้า (หมุนและถอยได้) | — | [5.4](#54-safety-layer-obstacle_stop_node) |
| สัญญาณหาย | UWB หาย 1 s รถหยุด, 5 s กลับ IDLE · LiDAR เงียบ 0.5 s หยุดนิ่งสนิท · `/nav/current_mode` เงียบ 1.5 s follower หยุด · TF เก่ากว่า 0.5 s รถหยุด | — | [5.5](#55-โหมดและ-watchdog-navigation_node), [5.4](#54-safety-layer-obstacle_stop_node) |
| SUMMON | ผู้ใช้อยู่ในระยะ UWB และยืนรอ (ทดสอบกับผู้ใช้ยืนนิ่ง) หยุดห่าง 1 m | อ้อมครบ 2 ข้างแล้วไม่ถึง หรือเกิน 180 s → FAILED แล้ว IDLE · ผู้ใช้เดินไปมาระหว่างรถมายังไม่ได้ทดสอบ · ทางแบบเขาวงกตอาจอ้อมยาวมาก | [5.9](#59-โหมดเรียกรถ-summon), [6.12](#612-โหมดเรียกรถ-summon) |
| ถอยหลัง | แบบ `basket` ไม่มีเซนเซอร์ด้านหลัง safety ปล่อยให้ถอยเสมอ · แบบ `bumper` ถอยได้เมื่อ ultrasonic หลังทั้ง 2 ตัวโล่งเกิน 0.30 m | ผู้ขับ MANUAL ต้องดูด้านหลังเองในแบบ `basket` | [5.4](#54-safety-layer-obstacle_stop_node) |

## ผู้จัดทำ

| ชื่อ - นามสกุล | รหัสนักศึกษา |
|---|---|
| นายวัฒนชัย ผาคำ | 68340700401 |

### ที่มาของโค้ดตั้งต้น

โปรเจกต์นี้ต่อยอดจาก **Smart Cart With ROS** งาน Coursework 2 ของรายวิชา PDE4435 Robotic System Integration (Middlesex University) ทีมผู้ทำงานต้นฉบับ: Ashwin Murali Thanalapati, Mohammed Shalaby, Jayashanka Anushan และ Vignesh Lakshmanasamy

| ส่วนที่นำมาใช้ | ไฟล์ | แก้อะไรไป |
|---|---|---|
| Model รถ (URDF/Xacro) | [`smart_cart.urdf.xacro`](../packages/smart_cart_description/urdf/smart_cart.urdf.xacro) | แรงเสียดทานล้อ และ plugin ground truth ([ข้อ 4.2](#42-kinematics-ของรถ)) |
| แผนที่ซูเปอร์มาร์เก็ต | [`supermarket.sdf`](../packages/smart_cart_gazebo/worlds/supermarket.sdf) | ไม่ได้แก้ |
| Model ผู้ใช้และคนเดินสุ่ม | [`person_actor.sdf`](../packages/smart_cart_gazebo/models/person_actor.sdf), [`random_person.sdf`](../packages/smart_cart_gazebo/models/random_person.sdf) | เพิ่ม plugin ground truth |
| โครง node, launch, bridge | `packages/*` | แก้บั๊ก และเขียน controller ใหม่ ([ข้อ 8](#8-สิ่งที่ปรับปรุงจากโค้ดตั้งต้น)) |

ไฟล์ model และแผนที่มีหมายเหตุที่มาไว้ที่หัวไฟล์ด้วย ส่วน controller แบบ breadcrumb ชุดทดสอบ วิดีโอ ผัง และเอกสารชุดนี้ทำใหม่ทั้งหมด

## สารบัญ

- [รถทำอะไรได้บ้าง](#รถทำอะไรได้บ้าง)
- [เงื่อนไขการทำงาน](#เงื่อนไขการทำงาน)
- [คำย่อและสัญลักษณ์](#คำย่อและสัญลักษณ์)
- [1. การติดตั้ง](#1-การติดตั้ง)
- [2. การเปิดระบบ](#2-การเปิดระบบ)
- [3. การควบคุมผู้ใช้และรถ](#3-การควบคุมผู้ใช้และรถ)
- [4. Model ของระบบ](#4-model-ของระบบ)
- [5. Controller](#5-controller)
- [6. ผลการทดสอบ](#6-ผลการทดสอบ)
- [7. System Architecture](#7-system-architecture)
- [8. สิ่งที่ปรับปรุงจากโค้ดตั้งต้น](#8-สิ่งที่ปรับปรุงจากโค้ดตั้งต้น)
- [9. เหตุผลของการออกแบบ (FAQ)](#9-เหตุผลของการออกแบบ-faq)
- [10. เอกสารอื่น ๆ](#10-เอกสารอื่น-ๆ)

---

## คำย่อและสัญลักษณ์

### คำย่อ

| คำย่อ | คำเต็ม | ในงานนี้คือ |
|---|---|---|
| UWB | Ultra-Wideband | วิทยุระยะสั้นที่วัดระยะได้แม่น ผู้ใช้ถือ tag 1 ตัว รถมี anchor 4 ตัว |
| LiDAR | Light Detection and Ranging | เซนเซอร์ยิงแสงเลเซอร์รอบตัว วัดระยะถึงสิ่งกีดขวาง |
| ROS 2 | Robot Operating System 2 | framework ของ node, topic, service ที่ระบบนี้ใช้ |
| URDF / xacro | Unified Robot Description Format / XML Macros | ไฟล์บรรยายรูปร่าง ข้อต่อ และเซนเซอร์ของรถ |
| SDF | Simulation Description Format | ไฟล์บรรยายโลกและ model ใน Gazebo |
| TF, TF2 | Transform (library ของ ROS 2) | ตำแหน่งของ frame ต่าง ๆ เทียบกัน เช่น `odom → base_link` |
| odom | odometry | ตำแหน่งรถที่ได้จากการนับรอบล้อ และชื่อ frame ของพิกัดนั้น |
| RViz | ROS Visualization | โปรแกรมแสดงข้อมูลของ ROS เป็นภาพ |
| P, PI, PD, PID | Proportional, Integral, Derivative control | controller ที่สั่งตาม error (P), ผลรวมของ error (I) และอัตราเปลี่ยนของ error (D) |
| LQR | Linear Quadratic Regulator | หา gain ของ state feedback ที่ทำให้ cost กำลังสองต่ำที่สุด |
| MPC | Model Predictive Control | วางแผนคำสั่งล่วงหน้าหลายก้าวด้วย optimization ทุกรอบ แล้วใช้แค่คำสั่งแรก |
| QP | Quadratic Programming | optimization ที่ cost เป็นกำลังสองและ constraint เป็นเชิงเส้น |
| OSQP | Operator Splitting Quadratic Program | solver ที่ใช้แก้ QP ของ MPC |
| LTV | Linear Time-Varying | model เชิงเส้นที่ matrix เปลี่ยนไปในแต่ละก้าว |
| SQP | Sequential Quadratic Programming | แก้ปัญหา nonlinear ด้วย QP ซ้ำหลายรอบ (ยังไม่ได้ทำ) |
| NLOS | Non-Line-of-Sight | สัญญาณ UWB ถูกของบัง ระยะที่วัดได้จึงยาวเกินจริง |
| rw, cv | random walk, constant velocity | model ของ Kalman filter: ผู้ใช้อยู่นิ่ง หรือเดินด้วยความเร็วคงที่ |
| rms | root mean square | รากที่สองของค่าเฉลี่ยของกำลังสอง ใช้บอกขนาดของ error |
| CLO | Course Learning Outcome | ผลการเรียนรู้ของรายวิชา FRA502 |
| IMU | Inertial Measurement Unit | เซนเซอร์วัดความเร่งและความเร็วเชิงมุม (ใช้แค่ gyro ใน `localization:=ekf`, ข้อ 4.6) |

### สัญลักษณ์ในสมการ

ตัวอักษรบางตัวมีหลายความหมาย ให้ดูตามข้อที่ใช้

| สัญลักษณ์ | ความหมาย | หน่วย | ใช้ในข้อ |
|---|---|---|---|
| `x, y` | ตำแหน่งรถ (กึ่งกลางเพลาล้อหน้า) | m | 4.2 |
| `ψ` | มุมที่รถหัน (0 = แกน x) | rad | 4.2, 5.1 |
| `v` | ความเร็วเดินหน้าของรถ | m/s | ทุกข้อ |
| `ω` | ความเร็วเลี้ยวของรถ (บวก = ซ้าย) | rad/s | ทุกข้อ |
| `ω_left, ω_right` | ความเร็วหมุนของล้อขับซ้าย, ขวา | rad/s | 4.2 |
| `b` | ระยะห่างล้อซ้ายถึงล้อขวา (track) 0.54 m | m | 4.2 |
| `r` | รัศมีล้อ 0.075 m (ข้อ 4.2) · ระยะสิ่งกีดขวางที่ใกล้ที่สุด (ข้อ 5.4) · weight ของ steering effort ใน LQR (ข้อ 5.8) | — | 4.2, 5.4, 5.8 |
| `μ` | สัมประสิทธิ์แรงเสียดทาน | — | 4.1, 4.2 |
| `a_i` | ตำแหน่ง anchor ตัวที่ i บนรถ | m | 4.5, 5.1 |
| `d_i` | ระยะที่ anchor ตัวที่ i วัดได้ถึง tag | m | 4.5, 5.1 |
| `n_i` | noise ของการวัดระยะ (Gaussian, ส่วนเบี่ยงเบน 0.08 m) | m | 4.5 |
| `p = (p_x, p_y)` | ตำแหน่งจริงของผู้ใช้ในพิกัดรถ | m | 4.5, 5.1 |
| `A·p = b` | ระบบสมการเชิงเส้นของ trilateration (b ตรงนี้คือ vector ด้านขวา ไม่ใช่ track) | — | 5.1 |
| `z` | ตำแหน่งผู้ใช้จาก trilateration รอบนี้ | m | 5.1 |
| `c, R(ψ)` | ตำแหน่งรถ และ matrix หมุนตามมุมรถ ใช้แปลงพิกัดรถเป็นพิกัด odom | m, — | 5.1 |
| `p̂` | ตำแหน่งผู้ใช้ที่ Kalman filter ประมาณได้ | m | 5.1 |
| `P, P⁻` | ความไม่แน่นอนของ p̂ หลัง update และหลังทำนาย (Kalman) · คำตอบของ Riccati equation (LQR) | m² | 5.1, 5.8 |
| `Q, R` | noise ของการเคลื่อนที่และของการวัด (Kalman, ข้อ 5.1) · weight ของ error และของ steering effort (LQR, ข้อ 5.8) | — | 5.1, 5.8 |
| `K` | Kalman gain (ข้อ 5.1) · gain ของ state feedback (ข้อ 5.8) | — | 5.1, 5.8 |
| `L` | ความยาวเส้นทาง รถ → crumb → ผู้ใช้ (ข้อ 5.2) · ระยะ carrot 0.8 m (ข้อ 5.8) | m | 5.2, 5.8 |
| `d` | ระยะตรงจากรถถึงผู้ใช้ | m | 5.2 |
| `t = (t_x, t_y)` | จุด carrot บนรอยทาง ห่างจากรถ 0.8 m | m | 5.2 |
| `α` | มุมของ carrot เทียบกับหน้ารถ | rad | 5.2, 5.8 |
| `κ` | curvature ของรอยทาง = 1 / รัศมีโค้ง | 1/m | 5.2, 5.7, 5.8 |
| `kp` | gain ของ P (`kp_heading` = 1.5) | 1/s | 5.2, 5.8 |
| `r_front` | ระยะถึงสิ่งกีดขวางที่ใกล้ที่สุดใน corridor หน้ารถ | m | 5.3 |
| `λ` | weight ของการหลบ (0 = ไม่หลบ, 1 = หลบเต็มที่) | — | 5.3 |
| `s` | ฝั่งที่จะหลบ +1 ซ้าย, −1 ขวา (ข้อ 5.3) · ส่วนที่ล้ำเกิน corridor (ข้อ 5.7) · ระยะตามรอยทาง (ข้อ 5.7) | — | 5.3, 5.7 |
| `v', ω'` | คำสั่งหลังผสมการหลบ | m/s, rad/s | 5.3, 5.4 |
| `k` | factor ที่ safety layer คูณความเร็ว (0.5, 0.8, 1) | — | 5.4 |
| `v_out, ω_out` | คำสั่งที่ส่งให้ล้อจริง | m/s, rad/s | 5.4 |
| `e_lateral` | ระยะที่รถเยื้องออกจากรอยทาง (ซ้าย +) | m | 5.7, 5.8 |
| `e_heading` | มุมของรถลบมุมของรอยทาง | rad | 5.7, 5.8 |
| `θ[k]` | มุมของรอยทางที่ reference point ก้าวที่ k | rad | 5.7 |
| `v_reference, ω_reference` | ความเร็วและความเร็วเลี้ยวที่ต้องการในแต่ละก้าว | m/s, rad/s | 5.7 |
| `v_limit[k]` | speed limit ที่ก้าว k | m/s | 5.7 |
| `Δt, N` | เวลาต่อก้าว และจำนวนก้าวที่วางแผน | s, — | 5.7, 5.8 |
| `J` | cost ที่ MPC และ LQR ทำให้ต่ำที่สุด | — | 5.7, 5.8 |
| `A(v), B` | matrix ของ model error แบบ discrete | — | 5.8 |
| `u` | ความเร็วเลี้ยวส่วนที่ต่างจากที่รอยทางเลี้ยวเอง (ω − v·κ) | rad/s | 5.8 |
| `q_lateral, q_heading` | weight ของ e_lateral และ e_heading ใน Q | — | 5.8 |
| `ζ` | damping ratio ของ closed loop (≥ 0.707 ไม่ค่อยแกว่ง) | — | 5.8 |

---

## 1. การติดตั้ง

ทดสอบกับ **Ubuntu 24.04, ROS 2 Jazzy, Gazebo Harmonic (gz-sim 8) และ Python 3.12**

### 1.1 Package ของ ROS 2

```bash
sudo apt update
sudo apt install -y \
  ros-jazzy-ros-gz ros-jazzy-xacro \
  ros-jazzy-robot-state-publisher ros-jazzy-rviz2 \
  ros-jazzy-ros2-control ros-jazzy-ros2-controllers ros-jazzy-gz-ros2-control \
  python3-numpy python3-scipy
pip3 install --break-system-packages osqp    # QP solver ของ MPC follower
```

ใช้ numpy ที่มากับ apt (เวอร์ชัน 1.x) เพราะ numpy 2.x ใช้กับ ROS 2 Jazzy ไม่ได้ osqp ไม่มีใน apt จึงติดตั้งด้วย pip (ใช้เฉพาะ `follower:=mpc`) ส่วน package ของ ros2_control ใช้เฉพาะ `drive:=ros2_control`

### 1.2 Repository นี้

ROS package ทั้งหมดอยู่ในโฟลเดอร์ `packages/` สั่ง build จาก root ของ repository ได้เลย

```bash
git clone git@github.com:babyshark42/follow-me-robot.git
cd follow-me-robot
source /opt/ros/jazzy/setup.bash
colcon build --base-paths packages --symlink-install
source install/setup.bash
```

ทุกครั้งที่เปิด terminal ใหม่ต้อง source 2 ไฟล์นี้ก่อน: `/opt/ros/jazzy/setup.bash` และ `install/setup.bash`

---

## 2. การเปิดระบบ

```bash
ros2 launch smart_cart_behaviour start_all.launch.py
```

คำสั่งเดียวจะเปิด Gazebo (world ซูเปอร์มาร์เก็ต), spawn รถ, ผู้ใช้ และคนเดินสุ่ม 3 คน, เปิด `ros_gz_bridge`, node ทั้งหมดของระบบ และ RViz **รถจะเริ่มในโหมด IDLE และยังไม่ขยับจนกว่าจะกดปุ่ม 2** รอประมาณ 12 วินาทีจน log ขึ้นข้อความ `READY`

| Argument | ค่าเริ่มต้น | ความหมาย |
|---|---|---|
| `gui` | `true` | ใส่ `false` เพื่อเปิด Gazebo แบบไม่มีหน้าต่างและไม่เปิด RViz |
| `follower` | `breadcrumb` | `breadcrumb` = วิ่งตามรอยทางผู้ใช้ด้วย P-control ([ข้อ 5.2](#52-ตามรอยทางของผู้ใช้-20-hz)) · `lqr` = เลี้ยวด้วย LQR (ทดลอง, [ข้อ 5.8](#58-lqr-ตรวจ-gain-ของ-p-control)) · `mpc` = ตามรอยทางเดียวกันด้วย MPC ([ข้อ 5.7](#57-mpc-ตามรอยทาง-followermpc)) · `direct` = วิ่งตรงเข้าหาผู้ใช้ (`follow_me_node` แบบเดิม ไว้เทียบผล) |
| `drive` | `gz` | ชั้นขับล้อ: `gz` = plugin DiffDrive ของ Gazebo · `ros2_control` = `diff_drive_controller` ผ่าน `gz_ros2_control` ([ข้อ 4.2](#42-kinematics-ของรถ)) |
| `sensor_layout` | `basket` | ตำแหน่งเซนเซอร์: `basket` = LiDAR ในตะกร้า (ผลทั้งหมดถึงข้อ 6.9 ใช้แบบนี้) · `bumper` = LiDAR ที่กันชนหน้า ultrasonic ย้ายไปท้ายรถ ([ข้อ 4.1](#41-รถ-smart_carturdfxacro), [6.10](#610-ตำแหน่งเซนเซอร์)) |
| `basket_load` | `false` | `true` = มีกล่องสินค้าในตะกร้า ใช้ดูว่าบังอะไร |
| `nlos` | `0.0` | ระยะ UWB ที่ยาวขึ้น (m) เมื่อชั้นวางบังเส้นตรงระหว่าง anchor กับ tag ใช้จำลองสัญญาณสะท้อน ([ข้อ 4.5](#45-model-ของการวัด-uwb)) 0 = ปิด |
| `random_people` | `true` | ใส่ `false` เพื่อไม่ spawn คนเดินสุ่ม |
| `person_filter` | `rw` | Kalman ของ breadcrumb: `rw` = random walk, `cv` = มีความเร็วใน state (ทดลอง, [ข้อ 5.1](#51-หาตำแหน่งผู้ใช้-trilateration--kalman-filter)) |
| `localization` | `wheel` | ตำแหน่งรถ (`odom → base_link`): `wheel` = นับรอบล้ออย่างเดียว · `ekf` = รวม wheel odom กับ IMU ด้วย EKF ของ `robot_localization` (ทดลอง, [ข้อ 4.6](#46-imu--ekf-localizationekf)) |
| `drive_mu` | `1.0` | แรงเสียดทานของล้อขับ ลดลง (เช่น 0.3) เพื่อจำลองพื้นลื่นตอนทดสอบ EKF |
| `cart_x`, `cart_y`, `cart_yaw` | `-8`, `0`, `0` | ตำแหน่งและมุมที่ spawn รถ (m, rad ในพิกัด world) ([ข้อ 6.13](#613-วางรถและผู้ใช้ที่จุดเริ่มอื่น)) |
| `person_x`, `person_y`, `person_yaw` | `-6`, `0`, `0` | ตำแหน่งและมุมที่ spawn ผู้ใช้ |

ค่าที่ใช้จูน controller (ระยะตาม ความเร็วสูงสุด gain ระยะชะลอ weight ของ MPC ฯลฯ) เป็น ROS parameter อ่านจาก [`config/follower.yaml`](../packages/smart_cart_behaviour/config/follower.yaml) แก้ไฟล์แล้วเปิดใหม่ หรือปรับตอนรันได้เลย เช่น `ros2 param set /follow_me_breadcrumb_node caution_speed 0.25`

| เวลา | สิ่งที่เปิด |
|---|---|
| 0 s | Gazebo, `robot_state_publisher` |
| 6 s | spawn รถ `smart_cart` ที่ (`cart_x`, `cart_y`) ค่าเริ่มต้น (−8, 0) ด้านนอกประตูร้าน |
| 7 s | spawn ผู้ใช้ `person` ที่ (`person_x`, `person_y`) ค่าเริ่มต้น (−6, 0) ห่างหน้ารถ 2 m |
| 8 s | spawn คนเดินสุ่ม 3 คน (ถ้า `random_people:=true`) |
| 9 s | `ros_gz_bridge` (และ spawner ของ `joint_state_broadcaster`, `diff_drive_controller` ถ้า `drive:=ros2_control`) และ `sensor_covariance_node` + `ekf_filter_node` ถ้า `localization:=ekf` |
| 10 s | node ของระบบทั้งหมด (รวม `summon_node` ซึ่งรอเฉย ๆ จนกว่าจะสั่งโหมด SUMMON) |
| 11 s | RViz (เฉพาะ `gui:=true`) |

---

## 3. การควบคุมผู้ใช้และรถ

เปิด terminal ใหม่ (source ตาม [ข้อ 1.2](#12-repository-นี้)) แล้วรัน

```bash
ros2 run smart_cart_behaviour teleop_person_node
```

| ปุ่ม | การทำงาน |
|---|---|
| `W` / `S` | ผู้ใช้เดินหน้า / ถอยหลัง |
| `A` / `D` | ผู้ใช้หมุนซ้าย / ขวา |
| `SPACE` | ผู้ใช้หยุด |
| `+` / `-` / `R` | เพิ่ม / ลด / รีเซ็ตความเร็วของผู้ใช้ |
| `1` | **STOP** รถหยุดทันที |
| `2` | **FOLLOW** รถเริ่มตามผู้ใช้ |
| `3` | **IDLE** รถหยุดรอ |
| `4` | **SUMMON** เรียกรถมาหา (ทดลอง, [ข้อ 5.9](#59-โหมดเรียกรถ-summon)) |
| `ESC` | ออก |

| โหมด | รถทำอะไร |
|---|---|
| `IDLE` | หยุดนิ่ง `navigation_node` ส่งความเร็ว 0 ทุก 0.5 s |
| `FOLLOW` | follow node (ค่าเริ่มต้น `follow_me_breadcrumb_node` หรือตัวที่เลือกด้วย `follower:=`) ขับรถตามผู้ใช้ ถ้าไม่ได้รับสัญญาณ UWB นานกว่า 1 s รถจะหยุด และถ้านานกว่า 5 s จะกลับไปโหมด IDLE เอง ถ้า `navigation_node` หยุดทำงาน (ไม่มี `/nav/current_mode` นานกว่า 1.5 s) follower ก็หยุดรถเองเช่นกัน ปุ่ม STOP จึงไม่มีทางหายเงียบ |
| `STOP` | หยุดนิ่งจนกว่าจะกดปุ่ม 2 อีกครั้ง |
| `MANUAL` | ขับรถเองด้วย `cart_teleop_node` (ดูด้านล่าง) |
| `SUMMON` | `summon_node` ขับรถไปหาผู้ใช้จนห่าง 1 m แล้วสั่ง IDLE เอง อ้อมชั้นวางด้วยการเดินตามขอบ (Bug algorithm) ใช้ watchdog ของ UWB เหมือน FOLLOW ([ข้อ 5.9](#59-โหมดเรียกรถ-summon)) |

ปุ่มรีโมตเรียก ROS service `/nav/set_mode` ของ `navigation_node` (type `smart_cart_interfaces/srv/SetMode` ที่เขียนเอง) ส่งชื่อโหมดไปใน request (`IDLE`, `FOLLOW`, `STOP`, `MANUAL`, `SUMMON`) คำตอบบอกว่าเปลี่ยนโหมดได้หรือไม่ (`success`, `message`) และตอนนี้อยู่โหมดไหน (`current_mode`) เช่น FOLLOW และ SUMMON จะถูกปฏิเสธถ้ายังไม่ได้ยินสัญญาณ UWB และชื่อโหมดที่ไม่รู้จักก็ถูกปฏิเสธ สั่งเองจาก terminal ก็ได้

```bash
ros2 service call /nav/set_mode smart_cart_interfaces/srv/SetMode "{mode: FOLLOW}"
# response: success=True, message='mode=FOLLOW', current_mode='FOLLOW'
```

ดูสถานะ

```bash
ros2 topic echo /nav/status       # smart_cart_interfaces/NavStatus: โหมด, เห็นผู้ใช้ไหม, ตำแหน่งรถ, ระยะที่วิ่งไป
ros2 topic echo /uwb/distances    # smart_cart_interfaces/UwbRanges: ระยะจาก anchor ทั้ง 4 ตัวถึง tag พร้อมเวลาที่วัด
ros2 topic echo /summon/state     # std_msgs/String: GO, WAIT, WALL_LEFT, WALL_RIGHT, DONE, FAILED (เฉพาะโหมด SUMMON)
```

**ขับรถเอง (MANUAL)** — เปิดอีก terminal แล้วรัน `ros2 run smart_cart_behaviour cart_teleop_node` node นี้สั่งโหมด MANUAL ให้เองตอนเริ่ม และสั่ง IDLE ตอนออก คำสั่งขับส่งไปที่ `/cmd_vel_raw` จึง**ผ่าน safety layer** เหมือนตอน FOLLOW ระหว่างขับเองถ้ากดปุ่ม 1 (STOP) จากรีโมต รถจะหยุดทันที

---

## 4. Model ของระบบ

ค่าทุกตัวในข้อนี้อ่านมาจาก URDF และ SDF โดยตรง (รูปสร้างด้วย [`docs/figures/make_figures.py`](figures/make_figures.py))

### 4.1 รถ (`smart_cart.urdf.xacro`)

Model รถมาจากโปรเจกต์ต้นฉบับ ([ที่มา](#ที่มาของโค้ดตั้งต้น)) ที่แก้คือแรงเสียดทานล้อ (ข้อ 4.2) และเพิ่ม plugin ground truth

<p align="center"><img src="media/view_cart.png" width="640" alt="Cart in Gazebo"></p>

*รูป: รถใน Gazebo มองจากด้านหน้าเยื้องซ้าย ทรงกระบอกสีเทาบนตัวรถคือ LiDAR ลูกสีฟ้า 4 มุมคือ UWB anchor แถบสีเทาด้านหน้าคือช่อง ultrasonic 2 ตัว ตะกร้าเป็นโครงลวด ด้านหลังเป็นมือจับและจอ ล้อหน้าเป็นล้อขับ*

<p align="center">
  <img src="media/view_cart_bumper.png" width="400" alt="Cart with sensor_layout:=bumper, front">
  <img src="media/view_cart_bumper_rear.png" width="400" alt="Cart with sensor_layout:=bumper, rear">
</p>

*รูป: รถแบบ `sensor_layout:=bumper basket_load:=true` (รายละเอียดด้านล่าง) ซ้าย: LiDAR ย้ายลงมาอยู่ในกันชนหน้า สูง 0.25 m ใต้ระดับตะกร้า ขวา: ด้านหลังมี ultrasonic 2 ตัวไว้ดูตอนถอย กล่องสีส้มในตะกร้าคือสินค้า กล้องเห็นกล่องนี้ แต่ LiDAR แบบ basket มองไม่เห็นเพราะอยู่ใกล้กว่าระยะต่ำสุด สร้างรูปด้วย [`make_3d_views.py --bumper`](figures/make_3d_views.py)*

**มุมบอดของ LiDAR** — LiDAR ยิงแสงในระนาบสูง 0.425 m ซึ่งตัดผ่านลูก anchor (สูง 0.415 m) และเสาตะกร้า จึงมองไม่เห็นบางมุม ประมาณ ±73° (anchor หน้า ~14° ต่อข้าง), ±88° (เสาตะกร้าหน้า ~5°), ±158° (anchor หลัง ~6°) และ ±162° (เสาตะกร้าหลัง ~2°) จุดที่ยิงโดนตัวรถเองถูกตัดทิ้งก่อนใช้ แต่ของที่อยู่หลังมุมเหล่านี้จะถูกเห็นไม่ครบ ([ข้อ 5.3](#53-หลบสิ่งกีดขวางด้วย-lidar))

**ถ้ามีของในตะกร้า** — LiDAR อยู่ชิดผนังหน้าตะกร้าด้านใน (x = 0.25 m) และสูงกว่าพื้นตะกร้าแค่ 2.5 cm แสงที่ยิงไปด้านหลังและด้านข้างครึ่งหลังต้องผ่านตะกร้าทั้งหมด ใน sim ตะกร้าเป็นโครงลวดเปล่า แสงจึงลอดได้ แต่รถจริงที่มีสินค้าจะเห็นแค่ครึ่งหน้า

ที่แย่กว่านั้นคือสินค้าอยู่ห่าง LiDAR แค่ 4.5 cm ใกล้กว่าระยะต่ำสุด (0.12 m) LiDAR จึงไม่ได้รายงานว่า "มีของ" แต่ให้ค่าที่ไม่ valid ซึ่งโค้ดอ่านว่า "ทางโล่ง"

Gazebo ก็เป็นแบบเดียวกัน (กล่องสินค้าที่ใส่ด้วย `basket_load:=true` ไม่ถูก render เลย) จึงวัดส่วนนี้ด้วยเรขาคณิตแทน ([`scan_coverage.py`](../scripts/experiments/scan_coverage.py)): ยิงแสงในระนาบ LiDAR ใส่ชิ้นส่วนของรถเอง แล้วดูว่าเห็นจุดที่ห่างจากตัวรถ 0.3 m รอบคันได้กี่เปอร์เซ็นต์

| ตำแหน่ง LiDAR | มุมที่มองไม่เห็น | หน้ารถ | ข้างรถ | ท้ายรถ |
|---|---|---|---|---|
| ในตะกร้า (`basket`) ตะกร้าเปล่า | 48° | 89 % | 93 % | 82 % |
| ในตะกร้า มีสินค้า 0.45 × 0.30 × 0.20 m | 182° | 89 % | 29 % | 0 % |
| กันชนหน้า (`bumper`) สูง 0.25 m มุม 270° | 157° | 100 % | 7 % | 0 % |

**แบบ `bumper`** (`sensor_layout:=bumper`) ย้าย LiDAR ไปหน้ากันชน (x = 0.40 m สูง 0.25 m มุม 270°) ไม่มีอะไรในตะกร้าบังได้ เห็นด้านหน้าครบ และเห็นของเตี้ยถึง 0.25 m แต่ตัวรถเองบังด้านข้างและด้านหลัง จึง**ไม่ได้แก้เรื่องด้านข้างและด้านหลัง** ส่วนนั้นต้องใช้เซนเซอร์อื่น แบบนี้จึงย้าย ultrasonic 2 ตัวไปไว้มุมท้ายรถ หันไปด้านหลัง (x = −0.36 m, y = ±0.15 m) ให้ safety layer ยอมให้ถอยได้เฉพาะเมื่อด้านหลังโล่งเกิน 0.30 m ส่วนแบบเดิมไม่มีเซนเซอร์ด้านหลังเลย

**ultrasonic ทำอะไร** — แบบเดิม (`basket`) มี 2 ตัวที่กันชนหน้า สูง 0.275 m ลำแสงแคบ ±7.4° ใช้ใน safety layer อย่างเดียว (follower ไม่ใช้) มีประโยชน์กับของที่เตี้ยกว่าระนาบ LiDAR (0.425 m) เท่านั้น ซึ่งเจอได้ในฉาก `lowbox` (ข้อ 6.10): ultrasonic เห็นกล่องสูง 0.3 m แล้ว safety หยุดรถ แต่ follower ไม่รู้ว่ามีกล่อง จึงสั่งเดินหน้าค้างอยู่อย่างนั้น ลำแสง 2 เส้นที่ห่างกัน 0.2 m ยังมองไม่เห็นของเตี้ยหน้ามุมรถด้วย ในแบบ `bumper` LiDAR เห็นของเตี้ยเองแล้ว ultrasonic จึงย้ายไปทำหน้าที่ที่ยังไม่มีใครทำ คือมองด้านหลัง

<p align="center"><img src="media/cart_dimensions.png" width="900" alt="Cart dimensions from URDF"></p>

*รูป: ขนาดรถจาก URDF ซ้ายคือมองจากด้านบนในพิกัด `base_link` (จุด (0, 0) คือกลางรถ หน้ารถคือ +x) ล้อสีดำคือล้อขับ ล้อสีเทาคือล้อหลังที่หมุนตาม จุดสีฟ้า A0–A3 คือ UWB anchor วงกลมดำคือ LiDAR แบบเดิมที่อยู่เหนือเพลาล้อหน้า และสี่เหลี่ยมสีฟ้าเล็ก 2 อันที่กันชนหน้าคือ ultrasonic เส้นประสีม่วงคือตำแหน่งเซนเซอร์แบบ `sensor_layout:=bumper` (LiDAR หน้ากันชน, ultrasonic 2 ตัวที่ท้ายรถ) ขวาคือมองจากด้านข้าง บอกความสูงของเซนเซอร์แต่ละตัว กล่องสีส้มในตะกร้าคือสินค้า (`basket_load:=true`) ที่อยู่ในระนาบแสงของ LiDAR แบบเดิม (เส้นจุด) จึงบังด้านหลัง มีผู้ใช้ยืนไว้ให้เห็นสัดส่วน และลูกศรบอกระยะที่รถตาม สร้างด้วย [`make_figures.py`](figures/make_figures.py)*

| ส่วน | ค่า |
|---|---|
| ตัวรถ (`base_link`) | กล่อง 0.70 × 0.50 × 0.35 m มวล 15 kg ศูนย์กลางสูงจากพื้น 0.225 m |
| ตะกร้า + มือจับ | ตะกร้า 0.55 × 0.35 × 0.40 m มือจับอยู่ด้านหลัง สูงสุด 0.87 m จากพื้น |
| ล้อ | 4 ล้อ รัศมี 0.075 m กว้าง 0.04 m wheelbase 0.50 m track 0.54 m |
| ระบบขับ | ขับด้วย**ล้อหน้า 2 ล้อ** ล้อหลังหมุนตามอิสระ เลือกได้ 2 แบบ: plugin `DiffDrive` ของ Gazebo (ค่าเริ่มต้น) หรือ `diff_drive_controller` ของ ros2_control (`drive:=ros2_control`) |
| แรงเสียดทาน | ล้อหน้า μ = 1.0 ทุกทิศ (ยึดพื้น ไม่ไถล) ล้อหลัง μ = 0.02 ทุกทิศ (ไถลได้เหมือน caster) พื้น μ = 0.6 |
| ขีดจำกัดของ plugin | v ≤ 1.2 m/s, \|a\| ≤ 1.0 m/s², \|α\| ≤ 2.0 rad/s² |
| UWB anchor | 4 ตัวที่ (±0.32, ±0.23) m สูง 0.41 m |
| LiDAR | `gpu_lidar` 360 จุด รอบตัว 360° ระยะ 0.12–12 m 10 Hz ติดที่ (0.25, 0) สูง 0.42 m (`bumper`: 271 จุด 270° ที่ (0.40, 0) สูง 0.25 m) |
| Ultrasonic | 2 ตัวด้านหน้า (y = ±0.10 m) สูง 0.27 m จำลองด้วย `gpu_lidar` 5 จุด กว้าง ±0.13 rad ระยะ 0.02–4 m (`bumper`: ย้ายไปมุมท้าย หันหลัง) |

### 4.2 Kinematics ของรถ

รถเป็นแบบ differential drive ไม่มีการคำนวณ dynamics ในฝั่ง controller ใช้ kinematic model อย่างเดียว ส่วนแรงและแรงเสียดทานให้ Gazebo จำลอง

```
ẋ = v·cos ψ        ẏ = v·sin ψ        ψ̇ = ω          (x, y คือกึ่งกลางเพลาล้อหน้า)

ความเร็วล้อ:  ω_left = (v − ω·b/2) / r ,   ω_right = (v + ω·b/2) / r     (b = 0.54 m, r = 0.075 m)
```

| ตัวแปร | ความหมาย | หน่วย |
|---|---|---|
| `x, y` | ตำแหน่งกึ่งกลางเพลาล้อหน้าในพิกัด odom | m |
| `ψ` | มุมหันของรถ (0 = หันไปทางแกน x) | rad |
| `v` | ความเร็วเดินหน้า (ลบ = ถอยหลัง) | m/s |
| `ω` | ความเร็วเลี้ยว (บวก = เลี้ยวซ้าย) | rad/s |
| `ω_left, ω_right` | ความเร็วหมุนของล้อขับซ้ายและขวา | rad/s |
| `b` | ระยะห่างระหว่างล้อซ้ายกับขวา (track) | 0.54 m |
| `r` | รัศมีล้อ | 0.075 m |

**ตัวอย่าง** — สั่ง v = 0.6 m/s, ω = 0.8 rad/s (เลี้ยวซ้าย): ω_left = (0.6 − 0.8 × 0.27) / 0.075 = 5.12 rad/s และ ω_right = (0.6 + 0.216) / 0.075 = 10.88 rad/s ล้อขวาหมุนเร็วกว่าเกือบเท่าตัว รถจึงวิ่งโค้งไปทางซ้าย รัศมีโค้ง v/ω = 0.75 m

รถ**ไม่ใช่ล้อ omni** ล้อขับยึดพื้นทุกทิศ จึงเลื่อนไปด้านข้างตรง ๆ ไม่ได้ (ไม่มี v_y ในสมการ) ล้อหลังไม่มีมอเตอร์ และตั้ง μ ต่ำให้ไถลได้เหมือนล้อ caster ของรถเข็น

controller ส่ง `(v, ω)` ผ่าน `/cmd_vel` แล้ว plugin `DiffDrive` แปลงเป็นความเร็วล้อเอง odometry (`odom → base_link`) ได้จากการนับรอบล้อ จึงคลาดได้เมื่อล้อลื่นหรือชน

**ros2_control (`drive:=ros2_control`)** — แทน plugin `DiffDrive` ด้วยสายของ ros2_control: `gz_ros2_control` (hardware interface `GazeboSimSystem`, สั่ง velocity ให้ล้อหน้า 2 ล้อ ล้อหลังมีแค่ state) → `controller_manager` (50 Hz) → `diff_drive_controller` ซึ่งทำสมการด้านบนและ publish `/odom` กับ TF `odom → base_link` ส่วน `joint_state_broadcaster` ส่ง `/joint_states` ของทั้ง 4 ล้อ

ขีดจำกัดความเร็วและความเร่งตั้งเท่ากับ plugin เดิม ([`controllers.yaml`](../packages/smart_cart_gazebo/config/controllers.yaml), [`smart_cart.ros2_control.xacro`](../packages/smart_cart_description/urdf/smart_cart.ros2_control.xacro))

`diff_drive_controller` ของ Jazzy รับ `TwistStamped` ที่ `/diff_drive_controller/cmd_vel` safety layer จึงส่งแบบนี้เมื่อเลือก ros2_control (parameter `stamped_output`) node อื่นไม่ต้องแก้ เพราะอ่านตำแหน่งรถจาก TF

**ทำไม kinematic model พอ** — สมการข้างบนใช้ได้เมื่อล้อขับไม่ไถล ซึ่งเป็นจริงเมื่อแรงที่ต้องใช้ต่ำกว่าแรงเสียดทานมาก รถวิ่ง ≤ 0.8 m/s เร่งเต็มที่ใน 0.8 s และตอนเลี้ยวแรงสุดมีความเร่งด้านข้าง v·ω = 0.8 × 1.2 ≈ 0.96 m/s² ต่ำกว่า μg ≈ 5.9 m/s² (μ ของพื้น 0.6) จึงไม่ต้องใช้ dynamic model

ข้อควรระวัง 2 ข้อ
- จุดที่วิ่งตรงตามสมการคือ**กึ่งกลางเพลาล้อหน้า** (x = 0.25 m) ไม่ใช่กลางรถ เวลาเลี้ยว กลางรถจะมีความเร็วด้านข้าง −0.25·ω ตามปกติ odometry ของ `DiffDrive` คิดเหมือน `base_link` อยู่บนเพลา จึงคลาดได้สูงสุดประมาณ 0.5 m (หมุนครึ่งรอบ) แต่ไม่สะสม
- ข้อสมมติว่าล้อไม่ไถลต้องเป็นจริงใน sim ด้วย ผลวัดก่อนและหลังแก้แรงเสียดทานของล้อ ([`scripts/experiments/measure_slip.py`](../scripts/experiments/measure_slip.py) สั่ง `/cmd_vel` ตรง ๆ แล้วเทียบกับ pose จริงจาก Gazebo):

| ช่วงทดสอบ | สั่ง ω (rad/s) | หมุนได้จริง: เดิม → แก้แล้ว | ไถลข้างที่เพลาล้อหน้า (m/s): เดิม → แก้แล้ว |
|---|---|---|---|
| หมุนอยู่กับที่ | 1.2 | 0.66 → 1.23 | 0.09 → 0.001 |
| วิ่งโค้ง v = 0.6 | 0.8 | ≈ 0 → 0.80 | 0.09 → 0.011 |
| วิ่งโค้ง v = 0.8 | 1.2 | ≈ 0 → 1.20 | 0.21 → 0.022 |

เดิมล้อตั้ง μ1 = 0.5, μ2 = 0.05 โดยไม่ได้บอกทิศ (`fdir1`) Gazebo จึงเลือกทิศให้เอง ล้อขับเลยยึดพื้นในทิศวิ่งได้น้อยแต่ยึดด้านข้างแน่น รถจึงเลี้ยวตอนวิ่งไม่ได้ ส่วน odometry ยังนับรอบล้อตามปกติ ผ่านไป 17 s odometry คลาดจากจริง 4.5 m และ 167° พอตั้ง μ เท่ากันทุกทิศ ผลออกมาตรงกับ kinematic model

### 4.3 ผู้ใช้และคนเดินสุ่ม

| Model | รายละเอียด |
|---|---|
| `person` (ผู้ใช้) | สูง 1.56 m ลำตัว Ø 0.40 m ถือ UWB tag และรีโมต เคลื่อนที่ด้วย `DiffDrive` ซ่อนอยู่ในตัว (v ≤ 1.5 m/s) บังคับจาก `teleop_person_node` |
| `random_person` ×3 | สูง 1.44 m เดินสุ่มด้วย `random_person_node` หลบผนังและชั้นวาง (0.8 m) คนอื่น (0.85 m จากกลางตัว) และรถ (0.6 m จากขอบตัวรถ ตามทิศของรถ) นับว่าถูกบังเฉพาะตอนเดินเข้าหา ถ้าเข้าใกล้รถเกินจะหมุนหันหนีรถแล้วเดินออก ใช้ทดสอบว่ารถไม่ชนคนอื่น |

ผู้ใช้ รถ และคนเดินสุ่มทุกคนมี plugin `OdometryPublisher` ส่ง pose จริงในพิกัด world (`/<ชื่อ model>/ground_truth`) ใช้จำลอง UWB ใช้ให้คนเดินสุ่มรู้ว่าคนอื่นอยู่ตรงไหน และใช้วัดผล

### 4.4 ห้อง (`supermarket.sdf`)

แผนที่นี้มาจากโปรเจกต์ต้นฉบับ ([ที่มา](#ที่มาของโค้ดตั้งต้น)) ใช้ตามเดิมโดยไม่ได้แก้

<p align="center"><img src="media/view_store.png" width="440" alt="Store in Gazebo"> <img src="media/view_aisle.png" width="440" alt="Cart and user at the entrance"></p>

*รูป: ร้านใน Gazebo ซ้ายคือมองทั้งร้านจากมุมสูงด้านหน้า เห็นชั้นวางกลาง 4 ชั้น ชั้นวางริมผนัง ตู้แช่ด้านหลัง เคาน์เตอร์คิดเงิน และคนเดินสุ่ม (เสื้อส้ม) ขวาคือมองจากหลังรถตอนเริ่ม รถอยู่นอกประตู ผู้ใช้ (เสื้อน้ำเงิน ถือ UWB tag สีฟ้า) ยืนอยู่หน้ารถ 2 m*

<p align="center"><img src="media/world_map.png" width="900" alt="Supermarket world map"></p>

*รูป: แผนที่ร้านมองจากด้านบน (พิกัด world) วาดจาก collision box ใน `supermarket.sdf` สีส้มเข้มทางซ้ายคือจุดเกิดของรถนอกประตู วงกลมเขียวคือผู้ใช้ วงกลมส้มคือคนเดินสุ่ม 3 คน ตัวเลขบอกขนาดชั้นวางและความกว้างทางเดิน การทดสอบส่วนใหญ่ในข้อ 6 ใช้ทางเดินกลางกับช่อง 1.5 m ระหว่างชั้นวาง A กับ B*

ร้านขนาด 21 × 10 m (x −7 ถึง 14, y −5 ถึง 5) ประตูกว้าง 4 m อยู่ด้าน x = −7 รถเริ่มนอกประตู ข้างในมีชั้นวางกลาง 4 ชั้น (4 × 0.45 × 1.6 m) ทางเดินกลางกว้าง 2.55 m ทางเดินข้างกว้าง 2.57 m ช่องระหว่างชั้น A กับ B กว้าง 1.5 m มีกล่อง 0.3 m วางขวางไว้ที่ (2, 0.6) สำหรับทดสอบการหลบ

### 4.5 Model ของการวัด UWB

`uwb_simulator_node` จำลองระยะจาก anchor แต่ละตัวถึง tag ของผู้ใช้ที่ 20 Hz

```
d_i = ‖p − a_i‖ + 0.02 + n_i ,   n_i ~ N(0, 0.08²)   [m]      i = 0..3
```

| ตัวแปร | ความหมาย |
|---|---|
| `d_i` | ระยะที่ anchor ตัวที่ i วัดได้ [m] |
| `p` | ตำแหน่งจริงของ tag ผู้ใช้ในพิกัดรถ คำนวณจาก pose จริงของ Gazebo ถ้าไม่มี topic ground truth จะใช้ wheel odometry แทน |
| `a_i` | ตำแหน่ง anchor ตัวที่ i บนรถ: a0 = (0.32, 0.23), a1 = (0.32, −0.23), a2 = (−0.32, 0.23), a3 = (−0.32, −0.23) m |
| `0.02` | bias คงที่ (UWB จริงมักวัดเกินเล็กน้อย) [m] |
| `n_i` | noise สุ่มแบบ Gaussian ค่าเฉลี่ย 0 ส่วนเบี่ยงเบน 0.08 m สุ่มใหม่ทุกครั้งที่วัด |

**ตัวอย่าง** — ผู้ใช้อยู่ที่ p = (2.0, 0.5) m จากกลางรถ ระยะจริงถึง a0 คือ √((2.0 − 0.32)² + (0.5 − 0.23)²) = 1.702 m ถ้ารอบนี้สุ่ม n_0 ได้ −0.05 ค่าที่ส่งออกไปคือ 1.702 + 0.02 − 0.05 = 1.672 m

ถ้า ‖p‖ > 10 m จะไม่ส่งข้อมูลเลย เหมือน tag อยู่นอกระยะ และทดสอบสัญญาณหายได้ด้วยการส่งจำนวนวินาทีไปที่ `/uwb/sim_dropout`

ข้อมูลออกเป็น message ของเราเอง `smart_cart_interfaces/msg/UwbRanges` (header ที่บอกเวลาวัด + ระยะ 4 ค่า) ไม่ใช้ `Float32MultiArray` เพราะ follower ต้องรู้ว่าค่าไหนเป็นค่าใหม่ (ข้อ 5.1) และ array ไม่มีเวลา

**สัญญาณถูกบัง (NLOS)** — UWB จริงที่ถูกชั้นวางบังจะวัดได้ยาวเกินจริง เพราะคลื่นต้องอ้อมหรือทะลุ ใส่ `nlos:=0.3` ใน launch แล้ว ระยะของ anchor ที่เส้นตรงไปถึง tag ผ่านกล่องชั้นวางใน `supermarket.sdf` จะยาวขึ้น 0.3 m + |N(0, 0.1²)| ค่าเริ่มต้นคือ 0 (ปิด) ผลทดสอบอยู่ใน[ข้อ 6.6](#66-สัญญาณ-uwb-ถูกชั้นวางบัง-nlos)

### 4.6 IMU + EKF (`localization:=ekf`)

ทดลองเพิ่ม เปิดด้วย `localization:=ekf` ค่าเริ่มต้นยังเป็น wheel odometry อย่างเดียว เพราะผลในข้อ 6.1–6.10 วัดด้วยแบบนั้น

**ปัญหาที่แก้** — wheel odometry นับรอบล้อแล้ว integrate (dead reckoning) จุดอ่อนคือ**มุม** ล้อลื่นตอนหมุนนิดเดียว มุมก็ผิดไปตลอด แล้วทุกเมตรที่วิ่งต่อจะไปผิดทิศ error ตำแหน่งจึงโตตามระยะทาง gyro ของ IMU วัด ω ตรง ๆ ไม่ขึ้นกับล้อ จึงแก้มุมได้ ส่วนความเร็วเดินหน้ายังต้องมาจากล้อ (integrate accelerometer สองครั้งจะ drift เร็วกว่ามาก)

**สิ่งที่ต่อเพิ่ม**

```
Gazebo ─/odom (DiffDrive, TF ไปที่ /wheel_tf ไม่ได้ bridge)─► sensor_covariance_node ─/odom/wheel─┐
Gazebo ─/imu (100 Hz, gyro noise 0.005 rad/s)─────────────► sensor_covariance_node ─/imu/data──┤
                                                                                                ▼
                                                    ekf_filter_node (robot_localization, 30 Hz, 2D)
                                                      ├─► /odometry/filtered
                                                      └─► TF odom → base_link  (ตัวเดียวที่ส่ง)
```

| ส่วน | ทำอะไร | ทำไม |
|---|---|---|
| `imu_link` + sensor `imu` ใน URDF | gyro + accelerometer 100 Hz ติดบน `base_link` (gyro noise σ 0.005 rad/s, bias 0.0005 rad/s) | ให้ EKF มี ω ที่ไม่ขึ้นกับล้อ |
| EKF รวมเฉพาะ**ความเร็ว** | จาก wheel ใช้ `vx, vy, ωz` จาก IMU ใช้ `ωz` อย่างเดียว ([`ekf.yaml`](../packages/smart_cart_gazebo/config/ekf.yaml)) | ทั้งสองแหล่งเป็นการวัดแบบสัมพัทธ์ ถ้าป้อน pose ของ wheel odom เข้าไปตรง ๆ EKF จะเชื่อ pose ที่ drift แล้ว ส่วน orientation ของ IMU ไม่มี magnetometer จึงไม่มีมุมสัมบูรณ์ |
| `sensor_covariance_node` | ใส่ covariance ให้ `/odom` และ `/imu` (Gazebo ส่ง 0 มา ซึ่ง EKF จะอ่านว่าแม่นไม่มีที่ติ) σ ของ ω จากล้อ = 0.15 rad/s และโตขึ้นตาม \|ω\| (`slip_gain`) σ ของ gyro = 0.01 rad/s | ตอนเลี้ยวล้อลื่นมากกว่าตอนวิ่งตรง EKF จึงเชื่อ gyro มากขึ้นเองตอนเลี้ยว |
| lever arm | ใส่ `vy = −0.25·ω` ให้ wheel odom | จุดที่ไม่ไถลคือเพลาล้อหน้า (x = 0.25 m) ไม่ใช่ `base_link` (ข้อ 4.2) ถ้าไม่ใส่ ตำแหน่งจะคลาดประมาณ 0.5 m ทุกครั้งที่หมุนครึ่งรอบ ทั้ง wheel odom และ EKF |
| TF ตัวเดียว | เมื่อ `ekf` plugin `DiffDrive` ส่ง TF ไป `/wheel_tf` (ไม่มีใครฟัง) ส่วน `diff_drive_controller` ตั้ง `enable_odom_tf: false` | ถ้ามี 2 node ส่ง `odom → base_link` TF จะกระโดดไปมาระหว่าง 2 ค่า |

follow node, summon และ safety **ไม่ต้องแก้อะไร** เพราะทุกตัวอ่านตำแหน่งรถจาก TF `odom → base_link` อยู่แล้ว เปลี่ยนแค่ว่าใครเป็นคนส่ง TF เส้นนั้น ผลวัดอยู่ใน[ข้อ 6.11](#611-imu--ekf-เทียบกับ-wheel-odometry)

---

## 5. Controller

ค่าเริ่มต้นใช้ **P-control บน kinematic model** และให้รถ**วิ่งตามรอยทางที่ผู้ใช้เดินผ่าน** (breadcrumb / carrot following) และมี **MPC** ที่ตามรอยทางเดียวกันให้เลือก (`follower:=mpc`, [ข้อ 5.7](#57-mpc-ตามรอยทาง-followermpc)) และใช้ LQR ตรวจว่า gain ของ P มาจากไหน ([ข้อ 5.8](#58-lqr-ตรวจ-gain-ของ-p-control)) เหตุผลที่เลือกแบบไหนอยู่ใน[หัวข้อด้านล่าง](#ทำไมใช้-p-control-ไม่ใช้-pi-pd-pid-lqr-หรือ-mpc) สิ่งที่ยากกว่าคือการได้ตำแหน่งคนที่นิ่งพอจาก UWB ที่มี noise และการไม่ชนชั้นวางกับคนอื่น

> **ไม่มีแผนที่และไม่มี path planner** — รถไม่รู้ว่าชั้นวางอยู่ตรงไหนล่วงหน้า แต่ใช้ทางที่ผู้ใช้เพิ่งเดินผ่านเป็นเส้นทาง เพราะทางที่คนเดินผ่านได้ รถที่ตามห่างแค่ 1–2 m ก็มักผ่านได้ ถ้าวิ่งตรงเข้าหาผู้ใช้ (`follower:=direct`) รถจะตัดมุมเข้าหัวชั้นวางตอนผู้ใช้เลี้ยว ([ผลเทียบในข้อ 6](#6-ผลการทดสอบ)) ส่วนสิ่งที่ไม่ได้อยู่บนรอยทาง เช่น คนเดินตัดหน้า ใช้ LiDAR ตัดสินทุกรอบ

### ภาพรวม: จากการออกแบบถึงคำสั่งล้อ

<p align="center"><img src="media/design_flow.png" width="900" alt="Design → model → control flow"></p>

*รูป: ขั้นตอนทั้งหมดจากบนลงล่าง ตั้งแต่ขนาดรถ (1) model ของรถและ UWB (2) หาตำแหน่งผู้ใช้ (3) ตามรอยทาง (4) หลบสิ่งกีดขวาง (5) จนถึง safety ก่อนส่งให้ล้อ (6) กล่องสีด้านซ้ายบอกชื่อไฟล์หรือ node ที่ทำขั้นนั้น ข้อความระหว่างกล่องคือข้อมูลที่ส่งต่อ ลูกศรด้านขวาคือคำสั่งล้อที่ทำให้รถขยับแล้ววนกลับไปวัดใหม่ทุก 0.05 s*

| ขั้น | ทำอะไร | สมการหลัก |
|---|---|---|
| 1. Design | กำหนดขนาดรถ ล้อ ตำแหน่ง sensor และขนาดคนกับห้อง (ข้อ 4) | — |
| 2. Model | รถเป็น differential drive (unicycle) ส่วน UWB วัดระยะจากคนถึง anchor แต่ละตัว มี bias และ noise | $\dot x = v\cos\psi,\ \dot y = v\sin\psi,\ \dot\psi = \omega$ และ $d_i = \lVert \mathbf p - \mathbf a_i \rVert + 0.02 + n_i$ |
| 3. Estimation | ได้ระยะ 4 ค่า แก้หาตำแหน่งคนด้วย least squares แปลงเข้าพิกัด odom แล้วกรองด้วย Kalman | $\mathbf z = (A^TA)^{-1}A^T\mathbf b$, $K = P^-(P^-+R)^{-1}$ |
| 4. Follow | เก็บรอยทาง เล็งจุดบนรอยทางที่ห่างออกไป 0.8 m แล้วใช้ P-control | $v = \min(0.8,\ 0.6(L-1))\max(0,\cos\alpha)$, $\omega = 1.5\alpha$ |
| 5. Avoid | ชะลอเมื่อมีคนหรือของอยู่ข้างหน้า หยุดรอ แล้วค่อยหลบ | $v' = (1-\lambda)v$, $\omega' = (1-\lambda)\omega + 1.8\lambda s$ |
| 6. Safety | ลดความเร็วตามระยะที่ใกล้ที่สุดจากทุกเซนเซอร์ | $v_{out} = k(r_{min})\,v'$ |

คำสั่ง `/cmd_vel` ออกไปหมุนล้อใน Gazebo ตำแหน่งรถกับคนจึงเปลี่ยน แล้ววนกลับไปขั้น 2 ใหม่ทุก 0.05 s ขั้น 3–5 อยู่ใน [`follow_me_breadcrumb_node.py`](../packages/smart_cart_behaviour/smart_cart_behaviour/follow_me_breadcrumb_node.py) ขั้น 6 อยู่ใน [`obstacle_stop_node.py`](../packages/smart_cart_behaviour/smart_cart_behaviour/obstacle_stop_node.py)

### ทำไมใช้ P-control ไม่ใช้ PI, PD, PID, LQR หรือ MPC

ระบบที่คุมคือ kinematic model ในข้อ 4.2 controller สั่ง**ความเร็ว**ตรง ๆ (`v`, `ω`) แล้ว `DiffDrive` ทำความเร็วนั้นให้เอง ตำแหน่งและมุมจึงเป็นแค่ integrator ของคำสั่ง (ẋ = v cos ψ, ψ̇ = ω) ไม่มีมวลหรือสปริงที่ทำให้แกว่ง P-control บน integrator ได้ระบบอันดับหนึ่งที่ไม่ overshoot เช่น มุม: ψ̇ = 1.5·α error ลดลงแบบ exponential time constant 1/1.5 ≈ 0.67 s

| แบบ | จะได้อะไรเพิ่ม | ทำไมไม่ใช้ในงานนี้ |
|---|---|---|
| **P** (ที่ใช้) | — | ง่าย ปรับง่าย ไม่ overshoot บน integrator ข้อเสียคือเมื่อผู้ใช้เดินต่อเนื่อง ระยะจะค้างห่างกว่าเป้า เช่น ผู้ใช้เดิน 0.6 m/s ต้องมี 0.6·(L − 1) = 0.6 → รถตามห่าง L = 2.0 m ซึ่งเป็นผลดีด้วย รถเผื่อระยะเบรกไว้ตอนผู้ใช้เดินเร็ว |
| **PI / PID** | พจน์ I ลบระยะค้างนั้นจนห่าง 1.0 m พอดีขณะเดิน | ตอนผู้ใช้หยุดกะทันหัน ค่า I ที่สะสมไว้จะดันรถเลยเข้าไปหาผู้ใช้ (overshoot) และค่าจะสะสมค้าง (windup) ทุกครั้งที่รถหยุดรอ ชะลอให้คน หรือติด safety ซึ่งเกิดบ่อยมากในระบบนี้ สำหรับรถที่ตามคน การเข้าใกล้เกินอันตรายกว่าการตามห่าง |
| **PD** | พจน์ D หน่วงการแกว่ง | ระบบไม่แกว่งอยู่แล้ว (สั่งความเร็วตรง) และตำแหน่งผู้ใช้จาก UWB มี noise ประมาณ 0.17 m ต่อแกน อนุพันธ์ของ noise ที่ 20 Hz คือหลาย m/s ใหญ่กว่าความเร็วเดินจริง (0.6 m/s) หลายเท่า ถ้าใส่ D รถจะกระตุกตาม noise |
| **LQR** (ใช้ตรวจ gain, [ข้อ 5.8](#58-lqr-ตรวจ-gain-ของ-p-control)) | gain ที่เหมาะสุดตาม cost ที่ตั้ง | P ที่เล็ง carrot **เป็น** state feedback `ω = −K·[e_lateral, e_heading]` อยู่แล้ว แก้ Riccati ด้วย Q = diag(4, 1), R = 1 ได้ K ใกล้กับของ P จึงใช้ LQR ยืนยันที่มาของ gain ลองเอา LQR ไปขับตรง ๆ (`follower:=lqr`, วัด error ที่จุดใกล้สุดของรอยทาง) แบบ offline เลี้ยวแรงกว่า P 2–4 เท่า ใน Gazebo ตามทันทุกรอบแต่ชิดหัวชั้นวางกว่า P เพราะไม่ได้มองล่วงหน้าแบบ carrot |
| **MPC** (ทำแล้ว, `follower:=mpc`) | ใส่ constraint ได้ตรง ๆ และวางแผนล่วงหน้าหลายก้าว | ทำจริงแล้วเทียบผลใน [ข้อ 5.7](#57-mpc-ตามรอยทาง-followermpc) และ [ข้อ 6.8](#68-mpc-และ-lqr-เทียบกับ-p-control) ไม่ต้องเดาว่าผู้ใช้จะไปไหน เพราะรอยทาง 1–2 m ข้างหน้ารถคือทางที่ผู้ใช้เดินผ่านไปแล้ว และไม่ต้องมีแผนที่ เพราะใช้จุด LiDAR รอบรถเป็น constraint ผลใน Gazebo ตามทันทุกฉากเท่ากับ P แต่ที่มุมแคบหัวชั้นวางไม่สม่ำเสมอเท่า P จึงยังใช้ P เป็นค่าเริ่มต้น |

ใน P-control constraint เหล่านี้ใส่เป็น speed limit แยกทีละข้อ (ข้อ 5.2–5.3) ส่วน MPC ใช้ speed limit ชุดเดียวกันเป็น constraint ของ QP ทุกก้าวในแผน
- curvature: v ≤ 0.8/κ
- ระยะเบรก: v ≤ √(2·0.5·(d − 1.1))
- caution zone: v ≤ 0.3 m/s
- จำกัด v ≤ 0.8 m/s และ ω ≤ 1.2 rad/s

### 5.1 หาตำแหน่งผู้ใช้: trilateration + Kalman filter

**Trilateration** — เอาสมการวงกลมของ anchor 0 ไปลบกับ anchor 1–3 จะได้สมการเชิงเส้น 3 สมการ แล้วแก้ด้วย least squares ได้ตำแหน่งผู้ใช้ `z` ในพิกัดรถ

```
2(x_i − x_0)·p_x + 2(y_i − y_0)·p_y = d_0² − d_i² − x_0² + x_i² − y_0² + y_i²     i = 1, 2, 3
```

`(x_i, y_i)` คือตำแหน่ง anchor ตัวที่ i, `d_i` คือระยะที่วัดได้ และ `(p_x, p_y)` คือตำแหน่งผู้ใช้ที่ต้องการหา เขียนเป็นเมทริกซ์ได้ `A·p = b` (A มี 3 แถว 2 คอลัมน์) แล้วแก้ด้วย least squares `p = (AᵀA)⁻¹Aᵀb` ซึ่งเลือกจุดที่ผิดจากทั้ง 3 สมการน้อยที่สุดเมื่อมี noise

<p align="center"><img src="media/eq_trilateration.png" width="720" alt="Trilateration example"></p>

*รูป: anchor 4 ตัว (สี่เหลี่ยมดำ a0–a3) ที่มุมรถแต่ละตัวรู้แค่ระยะถึงผู้ใช้ จึงได้วงกลม (เส้นประ) ที่ผู้ใช้อยู่ที่ไหนก็ได้บนเส้น จุดที่วงกลมทั้ง 4 วงตัดกันคือตำแหน่งผู้ใช้ (จุดฟ้า) กล่องขวาล่างคือระยะที่ใช้ในตัวอย่าง*

**ตัวอย่าง** (ไม่มี noise) — ผู้ใช้อยู่ที่ (2.0, 0.5) m anchor วัดได้ d = (1.702, 1.832, 2.336, 2.432) m แทนค่าได้

```
แถว 1 (a1):   0.00·p_x − 0.92·p_y = −0.46
แถว 2 (a2):  −1.28·p_x + 0.00·p_y = −2.56
แถว 3 (a3):  −1.28·p_x − 0.92·p_y = −3.02     →   p = (2.00, 0.50)  ตรงกับตำแหน่งจริง
```

**แปลงเข้าพิกัด odom** — `z_odom = c + R(ψ)·z` โดย `c, ψ` คือตำแหน่งและมุมของรถจาก TF `odom → base_link` (อ่านด้วย `tf2_ros` ตอนที่ได้ค่า UWB นั้น ถ้า TF เก่ากว่า 0.5 s รถจะหยุด) ในพิกัดนี้ผู้ใช้ขยับแค่ประมาณ 0.03 m ต่อรอบ ส่วนในพิกัดรถ ผู้ใช้จะเหวี่ยงไปทั้งตัวทุกครั้งที่รถเลี้ยว ตำแหน่ง LiDAR บนรถ (`base_link → lidar_link`) ก็อ่านจาก TF ที่ `robot_state_publisher` ส่งมาจาก URDF ไม่ได้เขียนตายในโค้ด

**กรองครั้งเดียวต่อค่าที่วัดได้** — UWB กับ control loop ต่างก็ทำงานที่ 20 Hz แต่คนละ timer รอบหนึ่งของ control loop จึงอาจเจอค่าเดิมซ้ำ หรือข้ามค่าไป ถ้าป้อนค่าเดิมเข้า Kalman ซ้ำ filter จะมั่นใจเกินจริง จึงย้ายการกรองไปทำใน callback ของ `/uwb/distances` ค่าที่เวลาใน header ซ้ำกับค่าก่อนจะถูกข้าม และ `KalmanCV` ใช้ dt จากเวลาจริงระหว่าง 2 ค่า

**Kalman filter 2 มิติ** — state คือ `[p_x, p_y]` ในพิกัด odom ใช้ model แบบ random walk (คาดว่าตำแหน่งคงเดิม บวก noise)

| ค่า | ใช้ | ความหมาย |
|---|---|---|
| Q | 0.005·I | ยอมให้ตำแหน่งเปลี่ยนได้มากแค่ไหนในแต่ละรอบ (ในพิกัดรถต้องใช้ 0.05 เพราะผู้ใช้เหวี่ยงตามการเลี้ยว) |
| R | 0.3·I | noise ของตำแหน่งที่ได้จาก trilateration |
| P₀ | 1000·I | เริ่มต้นแบบไม่รู้ตำแหน่ง |

| ตัวแปร | ความหมาย |
|---|---|
| `z` | ตำแหน่งจาก trilateration รอบนี้ (แปลงเข้าพิกัด odom แล้ว) |
| `p̂` | ตำแหน่งผู้ใช้ที่ประมาณได้ (ผลของ filter) |
| `P` | ความไม่แน่นอนของ `p̂` ยิ่งมากยิ่งเชื่อ `z` ใหม่มาก |
| `P⁻` | ความไม่แน่นอนหลังทำนายรอบใหม่ `P⁻ = P + Q` (ผู้ใช้อาจขยับไปแล้ว) |
| `K` | Kalman gain `K = P⁻/(P⁻ + R)` เป็นสัดส่วนที่ขยับ `p̂` เข้าหา `z` (0 = ไม่เชื่อเลย, 1 = เชื่อทั้งหมด) |

```
p̂ ← p̂ + K·(z − p̂)        P ← (1 − K)·P⁻
```

**ตัวอย่าง** — เมื่อ filter นิ่งแล้ว P ≈ 0.036 ได้ P⁻ = 0.036 + 0.005 = 0.041 และ K = 0.041 / (0.041 + 0.3) = 0.12 ถ้า p̂ = 3.00 m แล้ว z รอบนี้ได้ 3.20 m (noise ดีดขึ้น 0.2 m) ค่าใหม่คือ p̂ = 3.00 + 0.12 × 0.20 = 3.024 m ขยับแค่ 2.4 cm ทำให้ noise เกือบไม่มีผล ข้อเสียคือเมื่อผู้ใช้เดินจริง ค่าก็ตามหลังเล็กน้อย (รูปด้านล่าง ตามหลังประมาณ 0.2 m ที่ 0.6 m/s)

<p align="center"><img src="media/eq_kalman.png" width="720" alt="Kalman filter example"></p>

*รูป: จำลองผู้ใช้ยืน 2 s แล้วเดิน 0.6 m/s จุดสีฟ้าคือตำแหน่งที่ได้จาก trilateration แต่ละรอบ (กระโดดไปมาเพราะ noise) เส้นประเทาคือตำแหน่งจริง เส้นส้มคือค่าหลัง Kalman ซึ่งเรียบกว่ามาก แต่ตามหลังเล็กน้อยตอนผู้ใช้เดิน*

ทดสอบ offline ที่ระยะ 3 m error ลดจาก 0.30 m (กรองในพิกัดรถ, Q = 0.05) เหลือ 0.17 m (rms) ช่วง 20 รอบแรก (1 s) รถจะหยุดนิ่งรอให้ filter นิ่งก่อน

**ทดลอง: Kalman ที่มีความเร็วใน state** (`person_filter:=cv`, class `KalmanCV`) state เป็น `[x, y, v_x, v_y]` และให้ความเร็วเปลี่ยนได้ด้วย accel noise 1.0 m/s² จำลอง offline ผู้ใช้เดิน 0.6 m/s ค่าที่กรองแล้วตามหลังลดจาก 0.23 เหลือ 0.08 m ใน sim (ฉากละ 1–2 รอบ) หยุดใกล้เป้า 1.2 m มากขึ้น และฉาก UWB หาย 3 s ตามทัน (แบบเดิมไม่ทัน) แต่ขอบรถเข้าใกล้ผู้ใช้มากขึ้น (0.35–0.41 m เทียบกับ 0.54–0.65 m) จึงยังไม่ใช้เป็นค่าเริ่มต้น ถ้าจะใช้ควรปรับระยะหยุดและทดสอบเพิ่ม

### 5.2 ตามรอยทางของผู้ใช้ (20 Hz)

**เก็บรอยทาง** — วางจุด (crumb) ที่ตำแหน่งผู้ใช้ทุกครั้งที่ห่างจาก 5 จุดล่าสุดเกิน 0.4 m ข้อนี้กันไม่ให้ noise ตอนผู้ใช้ยืนนิ่งกองจุดซ้อนกันเป็นซิกแซก จุดที่รถผ่านไปแล้ว (เข้าใกล้กว่า 0.35 m หรือเลยไปตามแนวรอยทาง) จะถูกลบ เส้นทางที่ใช้คือ รถ → crumb ที่เหลือ → ผู้ใช้ ยาว `L`

**กฎการขับ** — ให้ `t` เป็นจุดบนเส้นทางที่ห่างจากรถ 0.8 m (carrot) และ `α = atan2(t_y, t_x)` เป็นมุมของจุดนั้นเทียบกับหน้ารถ

```
v = min(0.8, 0.6·(L − 1.0)) · max(0, cos α)        ถ้า L − 1.0 > 0.15  ไม่อย่างนั้น v = 0
ω = 1.5·α                                           (จำกัด ±1.2 rad/s)
v ≤ 0.8 / κ ,   κ = 2|p_y| / d²                    curvature ไปยังจุดที่ 0.8 m และ 1.6 m บนเส้นทาง
v ≤ √(2·0.5·(d − 1.1))                              d = ระยะตรงถึงผู้ใช้
```

| ตัวแปร | ความหมาย |
|---|---|
| `L` | ความยาวเส้นทาง รถ → crumb → ผู้ใช้ [m] |
| `d` | ระยะตรงจากรถถึงผู้ใช้ [m] |
| `t = (t_x, t_y)` | จุด carrot บนเส้นทาง ห่างจากรถ 0.8 m (วัดตามเส้นทาง) ในพิกัดรถ |
| `α` | มุมของ carrot เทียบกับหน้ารถ [rad] |
| `κ` | curvature ของเส้นทางไปยังจุดข้างหน้า = 1/รัศมีโค้ง [1/m] `p_y` คือระยะด้านข้างของจุดนั้น |
| `0.6`, `1.5` | gain ของความเร็วเดินหน้าและความเร็วเลี้ยว |
| `1.0` | ระยะเป้าหมาย [m] ถ้า `L − 1.0` ไม่เกิน 0.15 m ถือว่าถึงแล้ว (deadband) |

<p align="center"><img src="media/eq_carrot.png" width="720" alt="Carrot on the trail example"></p>

*รูป: มองจากด้านบนในพิกัดรถ (กากบาทส้มคือกลางรถ หน้ารถคือ +x) ผู้ใช้เดินเลี้ยวซ้ายอ้อมชั้นวาง (สี่เหลี่ยมเทา) วงกลมโปร่งสีฟ้าคือ crumb ที่วางตามทางที่ผู้ใช้เดิน เส้นประเทาคือทางตรงถึงผู้ใช้ซึ่งชนชั้นวาง ข้าวหลามตัดส้มทึบคือ carrot ที่รถเล็ง ข้าวหลามตัดโปร่งคือจุดที่ใช้ดู curvature ข้างหน้า กล่องขวาล่างคือการคำนวณความเร็วของตัวอย่างนี้*

**ตัวอย่าง** (รูปด้านบน) — ผู้ใช้เลี้ยวซ้ายอ้อมหัวชั้นวาง เส้นตรงจากรถถึงผู้ใช้จะชนชั้นวาง แต่ carrot อยู่บนรอยทางที่ผู้ใช้เดินจริง
1. L = 2.40 m และ α = 0.38 rad (22°)
2. ตามกฎ P: min(0.8, 0.6 × 1.40) × cos 22° = 0.8 × 0.93 = 0.74 m/s
3. จำกัดตาม curvature: κ = 0.93 1/m → v ≤ 0.8 / 0.93 = 0.86 m/s (ยังไม่บังคับ)
4. จำกัดตามระยะเบรก: d = 2.21 m → v ≤ √(2 × 0.5 × 1.11) = 1.05 m/s (ยังไม่บังคับ)
5. ได้ v = 0.74 m/s (ค่าที่น้อยที่สุด) และ ω = 1.5 × 0.38 = 0.57 rad/s

<p align="center"><img src="media/eq_speed.png" width="720" alt="Speed against distance"></p>

*รูป: ความเร็วเดินหน้าเทียบกับระยะถึงผู้ใช้ เส้นประเทาคือกฎ P เส้นจุดฟ้าคือขีดจำกัดระยะเบรก เส้นส้มคือความเร็วที่ใช้จริง (ค่าที่ต่ำกว่า) แถบเทาเข้มคือช่วงที่รถหยุด แถบเทาอ่อนคือช่วง hysteresis ที่ถ้ารถหยุดแล้วจะยังหยุดต่อจนผู้ใช้ห่างเกิน 1.6 m*

รูปบนเป็นความเร็วเดินหน้าเมื่อเดินทางตรง (L = d) ไกลกว่า 2.33 m วิ่งเต็ม 0.8 m/s ที่ 2.0 m ได้ 0.6 m/s ที่ 1.6 m ได้ 0.36 m/s และหยุดเมื่อต่ำกว่า 1.2 m ถ้ารอยทางยาวกว่าระยะตรงมาก (เช่น หลังเลี้ยวโค้ง) กฎ P จะขอความเร็วสูงขึ้น แต่เส้นจำกัดระยะเบรก (เส้นประสีฟ้า) จะยังคุมไว้

**ค่า gain ทั้งหมด** — ตัวพิมพ์เล็กเป็น ROS parameter อ่านจาก [`config/follower.yaml`](../packages/smart_cart_behaviour/config/follower.yaml) (ค่าเริ่มต้นอยู่ใน `TUNING` ของ [`follow_me_breadcrumb_node.py`](../packages/smart_cart_behaviour/smart_cart_behaviour/follow_me_breadcrumb_node.py)) ตัวพิมพ์ใหญ่เป็นค่าคงที่ในโค้ด

| Gain | ค่า | ใช้ใน | หมายความว่า |
|---|---|---|---|
| `kp_linear` | 0.6 1/s | v = 0.6·(L − 1.0) | ห่างเกินเป้า 1 m สั่งเร็วขึ้น 0.6 m/s (สูงสุด 0.8 m/s) |
| `kp_heading` | 1.5 1/s | ω = 1.5·α | carrot เยื้อง 0.38 rad (22°) สั่งเลี้ยว 0.57 rad/s (สูงสุด 1.2 rad/s) หันตรงใน time constant 1/1.5 ≈ 0.67 s |
| `curve_rate` | 0.8 rad/s | v ≤ 0.8/κ | ความเร็วเลี้ยวที่ใช้ตาม curvature ได้สูงสุด เหลือ 0.4 จาก 1.2 rad/s ไว้แก้ความคลาด |
| `stop_decel` | 0.5 m/s² | v ≤ √(2·0.5·(d − 1.1)) | deceleration ที่ยอมให้ตอนเบรก ครึ่งหนึ่งของที่ `DiffDrive` ทำได้ (1.0 m/s²) |
| `AVOID_ANG_GAIN` | 1.8 rad/s | ω′ = (1 − λ)ω + 1.8λs | ความเร็วเลี้ยวหลบเมื่อของอยู่ห่าง 0.6 m (λ = 1) |
| `SIDE_PUSH_RATE` | 0.8 rad/s | ω += 0.8·push | ความเร็วเลี้ยวออกจากชั้นวางเมื่อชิดข้างรถ (push = 1) |
| `follow_me_node` (direct) | 0.6 1/s | ω = 0.6·θ | gain เลี้ยวของแบบวิ่งตรงเข้าหาผู้ใช้ ([ข้อ 5.6](#56-แบบเดิม-วิ่งตรงเข้าหาผู้ใช้-followerdirect)) |

ค่า gain เลือกให้ไวพอที่จะตามคนเดิน 0.6 m/s ทัน แต่ไม่ชน speed limit ตลอดเวลา และทดสอบใน sim (ข้อ 6) ไม่ได้ผ่านการ optimize

- **พจน์ `cos α`**: รถเดินหน้าเต็มที่เมื่อ carrot อยู่ตรงหน้า และหมุนอยู่กับที่เมื่อ carrot อยู่ด้านข้างหรือด้านหลัง
- **จำกัดตาม curvature**: ชะลอก่อนเข้าโค้ง ให้ v·κ ไม่เกิน 0.8 rad/s เหลือ ω อีก 0.4 rad/s ไว้แก้ความคลาด
- **จำกัดตามระยะเบรก**: รอยทางอาจยาวกว่าระยะตรงหลังผ่านโค้ง ถ้าใช้ `L` อย่างเดียวรถจะวิ่งเร็วเข้าหาผู้ใช้ เงื่อนไขนี้ทำให้รถเบรกที่ 0.5 m/s² ไปหยุดที่ 1.1 m ได้เสมอ (`DiffDrive` เบรกได้ 1.0 m/s²)
- **หยุดรอแบบ hysteresis**: ถ้า d < 1.2 m รถจะหยุด และออกตัวใหม่เมื่อ d > 1.6 m กันรถกระตุกตรงขอบเพราะ noise

### 5.3 หลบสิ่งกีดขวางด้วย LiDAR

ก่อนใช้ข้อมูล LiDAR จะตัดจุดที่อยู่ในกรอบตัวรถ (0.80 × 0.60 m) ออก เพราะ LiDAR ยิงโดนโครงรถและเสา anchor ของตัวเอง และตัดจุดในรัศมี 0.45 m รอบผู้ใช้ออก ผู้ใช้จะได้ไม่ถูกนับเป็นสิ่งกีดขวาง

"ด้านหน้า" (`r_front`) คือระยะที่ใกล้ที่สุดในช่องกว้างเท่ารถบวก 10 cm (|y| < 0.35 m) ไม่ใช่กรวยองศา หัวชั้นวางที่อยู่ข้างช่องแคบจะได้ไม่ถูกนับว่าขวางหน้า

| เงื่อนไข | การทำงาน |
|---|---|
| ภายใน 1.5 m หน้ากันชน กว้าง ±0.8 m มีของใน corridor หน้ารถ, object ขนาดคน (< 0.7 m) หรือของที่ขยับไปจาก 1 s ก่อน | จำกัด v ≤ 0.3 m/s ชั้นวางยาวที่อยู่นิ่งข้างทางเดินไม่นับ รถจึงไม่ช้าตลอดทางเดินแคบ |
| `r_front` ≥ 1.0 m | ขับตาม 5.2 |
| 0.6 ≤ `r_front` < 1.0 m | λ = 1 − (r_front − 0.6)/0.4 ยิ่งใกล้ยิ่งลด v และเลี้ยวไปฝั่งรอยทาง (`s`) มากขึ้น แต่เดินหน้าอย่างน้อย 0.1 m/s (ถ้าน้อยกว่านี้ รถจะหมุนอยู่กับที่โดยไม่ถึงช่วงหยุดรอ) |
| `r_front` < 0.6 m | **หยุดรอ 2 s** ก่อน (คนเดินผ่านมักพ้นไปเอง และการหมุนอยู่กับที่จะเหวี่ยงมุมรถเข้าหาคน) ถ้ายังขวางอยู่ หมุนไปฝั่งรอยทางจนช่องหน้าโล่งถึง 1.0 m แต่ไม่เกิน 90° ต่อครั้ง (หมุนอยู่กับที่ท้ายรถจะเหวี่ยงออก และรถที่หันกลับหลังจะหลุดจากรอยทาง) ถ้าครบ 90° แล้วยังขวาง ให้หยุดรอใหม่ แล้วครั้งต่อไปหมุนไปอีกฝั่ง |
| ด้านข้างครึ่งหน้าของรถห่าง**ชั้นวาง**น้อยกว่า 0.12 m | เลี้ยวออกและลดความเร็ว (รถหมุนรอบเพลาหน้า ครึ่งหน้าจึงเป็นส่วนที่เฉี่ยว) |
| ข้างรถ (ตลอดความยาวรถ) มี**คน** (object เล็กหรือของที่ขยับ) | ใกล้กว่า 0.30 m ชะลอเหลือ 0.3 m/s ใกล้กว่า 0.12 m หยุด ไม่เลี้ยวหนี เพราะรถเลื่อนข้างไม่ได้ เลี้ยวไปก็แค่เหวี่ยงหน้ารถไปหาคนอื่น |

<p align="center"><img src="media/eq_lidar_zones.png" width="900" alt="LiDAR zones of the follow node and the safety layer"></p>

*รูป: ซ้ายคือสิ่งที่ follow node ทำกับจุด LiDAR (สามเหลี่ยมดำคือตำแหน่ง LiDAR) กรอบจุดรอบรถและวงกลมฟ้ารอบผู้ใช้คือจุดที่ตัดทิ้ง กรอบเส้นประส้มคือ corridor หน้ารถ ที่ใช้หา r_front เส้นส้มตั้งสองเส้นคือระยะ 0.6 และ 1.0 m พื้นเหลืองคือ caution zone และแถบส้มอ่อนข้างรถคือระยะห่างด้านข้างที่ต้องเว้น ขวาคือ safety layer แบ่งตามระยะเป็น 3 วง แต่ละวงบอกว่าปล่อยความเร็วผ่านกี่เปอร์เซ็นต์*

| ตัวแปร | ความหมาย |
|---|---|
| `r_front` | ระยะจากจุด x = 0.25 m ของ `base_link` (ตำแหน่ง LiDAR แบบเดิม) ถึงจุดที่ใกล้ที่สุดใน corridor หน้ารถ [m] ใช้จุดเดียวกันทุกตำแหน่งเซนเซอร์ |
| `λ` | weight ของการหลบ 0 ที่ r_front = 1.0 m ถึง 1 ที่ r_front = 0.6 m |
| `s` | ทิศที่จะหลบ +1 = ซ้าย, −1 = ขวา ตามฝั่งที่รอยทางไป (ถ้ารอยทางตรง ใช้ฝั่งที่โล่งกว่า) |
| `v, ω` | คำสั่งจากข้อ 5.2 / `v', ω'` คำสั่งหลังผสมการหลบ |

```
λ  = 1 − (r_front − 0.6) / 0.4
v' = (1 − λ)·v
ω' = (1 − λ)·ω + 1.8·λ·s
```

**ตัวอย่าง** — ของอยู่ห่าง r_front = 0.8 m ได้ λ = 1 − 0.2/0.4 = 0.5 ถ้าข้อ 5.2 สั่ง v = 0.74, ω = 0.57 และรอยทางไปทางซ้าย (s = +1) จะได้ v' = 0.37 m/s และ ω' = 0.29 + 0.90 = 1.19 rad/s รถช้าลงครึ่งหนึ่งและเลี้ยวซ้ายแรงขึ้น

**ตัวอย่างด้านข้าง** — ชั้นวางอยู่ห่างข้างรถด้านขวา 0.06 m (น้อยกว่า 0.12 m) ได้ push = (0.12 − 0.06)/0.12 = 0.5 รถจะเลี้ยวออกเพิ่ม 0.8 × 0.5 = 0.4 rad/s และลดความเร็วเหลือ (1 − 0.5 × 0.5) = 75 %

ช่วงที่หยุดรอผู้ใช้ (d < 1.2 m) ไม่ใช้ส่วนนี้ เพราะสิ่งที่อยู่ข้างหน้าคือตัวผู้ใช้เอง log `[CAUTION]`, `[BLOCKED]`, `[AVOID]`, `[SIDE]` บอกว่ารถทำอะไรและเพราะอะไร และดูรอยทางใน RViz ได้ที่ `/follow/breadcrumbs`

### 5.4 Safety layer (`obstacle_stop_node`)

อยู่ระหว่าง `/cmd_vel_raw` กับ `/cmd_vel` ทำได้แค่ลดความเร็ว ไม่เลี้ยวเอง ใช้ระยะที่ใกล้ที่สุดจาก LiDAR (±45°) และ ultrasonic ซ้าย/ขวา

| ระยะ | ความเร็วที่ปล่อยผ่าน |
|---|---|
| < 0.40 m | ห้ามเดินหน้า แต่ยังหมุนและถอยหลังได้ (เซนเซอร์มองแค่ด้านหน้า) |
| < 0.80 m | 50 % |
| < 1.50 m | 80 % |
| ≥ 1.50 m | 100 % |

ให้ `r` เป็นระยะที่ใกล้ที่สุด และ `k` เป็น factor จากตาราง: `v_out = k·v'`, `ω_out = k·ω'` (ยกเว้นใกล้กว่า 0.40 m ที่ ω ผ่านเต็ม และถอยหลังได้)

ระยะทั้งหมดวัดจากจุด x = 0.25 m ของ `base_link` (ตำแหน่ง LiDAR แบบเดิม) ไม่ว่า LiDAR จะติดตรงไหน ถ้าย้าย LiDAR ไปกันชน (`sensor_layout:=bumper`, parameter `lidar_x`) รถก็ยังหยุดห่างกันชนเท่าเดิม follower ก็วัด `r_front` จากจุดเดียวกัน แบบ `bumper` มี ultrasonic ด้านหลัง (parameter `rear_sensors`) การถอยหลังจะผ่านเฉพาะเมื่อทั้ง 2 ตัวรายงานว่าโล่งเกิน 0.30 m ถ้าตัวใดเงียบหรือใกล้กว่านั้นจะไม่ให้ถอย

**ตัวอย่าง** — follow node สั่ง 0.60 m/s แต่ ultrasonic เห็นของที่ 0.70 m (LiDAR เห็นโล่ง) ใช้ค่าที่ใกล้กว่าคือ 0.70 m ได้ k = 0.5 ล้อจึงได้รับ 0.30 m/s

แต่ละเซนเซอร์เก็บค่าของตัวเองแยกกัน ถ้า LiDAR เงียบนานกว่า 0.5 s รถจะ**หยุดนิ่งสนิท ทั้งเดินหน้า ถอยหลัง และหมุน** (เดิมเข้ากรณี "ใกล้กว่า 0.40 m" ซึ่งยังปล่อยให้หมุนและถอยได้ ทั้งที่ไม่มี LiDAR ก็ไม่รู้ว่ารอบตัวมีอะไร) ส่วน ultrasonic ที่ข้อมูลเก่าจะไม่ถูกนำมาใช้ เวลาทั้งหมดในชั้นนี้และใน follower ใช้นาฬิกาของ node (sim time ใน Gazebo) ระยะรอและ timeout จึงไม่เพี้ยนเมื่อ Gazebo รันช้ากว่าเวลาจริง คำสั่งจากโหมด FOLLOW และ MANUAL ผ่านชั้นนี้ทั้งคู่

คำสั่งล่าสุดจะถูกตรวจซ้ำทุก 0.05 s ไม่ใช่แค่ตอนมีคำสั่งใหม่ เพราะ `DiffDrive` ใช้คำสั่งล่าสุดไปเรื่อย ๆ คำสั่งที่ส่งมาครั้งเดียว (เช่น กดปุ่มเดินหน้า) จึงต้องถูกตัดได้เมื่อมีของเข้าใกล้ภายหลัง ถ้าไม่มีคำสั่งใหม่เกิน 1 s รถจะหยุด

### 5.5 โหมดและ watchdog (`navigation_node`)

State machine 5 สถานะ `IDLE / FOLLOW / STOP / MANUAL / SUMMON` เปลี่ยนผ่าน service `/nav/set_mode` ที่ปุ่มรีโมตเรียก (MANUAL เรียกจาก `cart_teleop_node` ตอนเริ่ม และ IDLE ตอนออก) FOLLOW และ SUMMON จะถูกปฏิเสธถ้าไม่ได้ยิน UWB ในช่วง 1 s ล่าสุด ส่งโหมดออกทาง `/nav/current_mode` ทันทีที่เปลี่ยนและซ้ำทุก 0.5 s ใน IDLE และ STOP จะส่งความเร็ว 0 ใน FOLLOW และ SUMMON ถ้าไม่ได้ยิน UWB นานกว่า 5 s จะกลับเป็น IDLE เอง

`/nav/current_mode` ที่ส่งซ้ำทุก 0.5 s ใช้เป็น heartbeat ด้วย ถ้า follower ไม่ได้รับนานกว่า 1.5 s (`navigation_node` ล่ม) follower จะถือว่าเป็น IDLE และหยุดรถเอง เดิม follower จะค้างโหมด FOLLOW ตลอด ปุ่ม STOP กดแล้วไม่มีผล ส่วน `/nav/status` เป็น message `smart_cart_interfaces/msg/NavStatus` (โหมด, เห็นผู้ใช้ไหม, ตำแหน่งรถ, ระยะที่วิ่งไป) แทน String ที่ต้องแยกข้อความเอง

### 5.6 แบบเดิม: วิ่งตรงเข้าหาผู้ใช้ (`follower:=direct`)

[`follow_me_node.py`](../packages/smart_cart_behaviour/smart_cart_behaviour/follow_me_node.py) คือ controller ของโค้ดตั้งต้น (แก้บั๊กแล้ว) เก็บไว้เทียบผล ใช้ Kalman ในพิกัดรถ (Q = 0.05) และขับเข้าหาผู้ใช้โดยตรง

```
v = min(0.8, 0.6·(d − 1.0)) · max(0, cos θ)      θ = atan2(p_y, p_x)   ถ้า d − 1.0 > 0.15 ไม่อย่างนั้น v = 0
ω = clamp(0.6·θ, ±1.2)                           ถ้า |θ| ≥ 0.25 rad
```

LiDAR ใช้กรวยด้านหน้า ±40° ตัดจุดที่ชนตัวรถและตัวผู้ใช้ออกแล้ว แต่ไม่มี caution zone และไม่รอก่อนหมุน ในทางตรงทำงานได้ดีพอ ๆ กัน แต่ตอนผู้ใช้เลี้ยวอ้อมหัวชั้นวาง รถจะตัดมุมเข้าหาชั้นวาง

### 5.7 MPC ตามรอยทาง (`follower:=mpc`)

[`follow_me_mpc_node.py`](../packages/smart_cart_behaviour/smart_cart_behaviour/follow_me_mpc_node.py) เป็น subclass ของ `follow_me_breadcrumb_node` ทุกอย่างเหมือนเดิม (Kalman, รอยทาง, caution zone, หยุดรอแล้วหลบ, ระยะด้านข้าง, safety layer) ยกเว้นขั้น "ตามรอยทาง" (method `_trail_command`) ที่เปลี่ยนจากเล็ง carrot จุดเดียวด้วย gain P เป็นการวางแผน `v, ω` ล่วงหน้า 2 s ตามรอยทาง แล้วใช้แค่คำสั่งแรก ทำใหม่ทุก 0.05 s

ตัว QP อยู่ใน [`mpc_tracker.py`](../packages/smart_cart_behaviour/smart_cart_behaviour/mpc_tracker.py) ซึ่งไม่ขึ้นกับ ROS จึงทดสอบแยกได้ ([`test_mpc.py`](../packages/smart_cart_behaviour/test/test_mpc.py)) แก้ด้วย OSQP

**Model** — ใช้ unicycle จากข้อ 4.2 เขียนเป็น error เทียบกับ reference point บนรอยทาง แล้ว linearize รอบรอยทาง (linear time-varying)

```
e_lateral[k+1] = e_lateral[k] + Δt·v_reference[k]·e_heading[k]      (sin e ≈ e)
e_heading[k+1] = e_heading[k] + Δt·ω[k] − (θ[k+1] − θ[k])
```

| ตัวแปร | ความหมาย |
|---|---|
| `e_lateral` | ระยะที่รถเยื้องออกจากรอยทาง (ซ้าย +) [m] |
| `e_heading` | มุมของรถลบมุมของรอยทาง [rad] |
| `θ[k]` | มุมของรอยทางที่ reference point ก้าวที่ k (reference point เดินไปตามรอยทางด้วยความเร็ว `v_reference`) |
| `v_reference[k]` | reference speed = speed limit ที่ก้าวนั้น (ด้านล่าง) |
| `Δt`, `N` | 0.1 s, 20 ก้าว (มองล่วงหน้า 2 s ≈ 1.6 m) |

**Cost**

```
J = Σ  6·e_lateral² + 1·e_heading²                       (ก้าวสุดท้าย ×3)
  + Σ  2·(v − v_reference)² + 0.5·(ω − ω_reference)²     ω_reference = ความเร็วเลี้ยวของรอยทางเอง
  + Σ  0.5·Δv² + 20·Δω²                                  ความต่างของคำสั่งระหว่างก้าว (รวมจากคำสั่งล่าสุด)
  + Σ  2000·s² + 4000·s                                  s = ส่วนที่ล้ำเกิน corridor (≥ 0)
```

**Constraint ทุกก้าว k**

| Constraint | มาจากไหน |
|---|---|
| 0 ≤ v[k] ≤ v_limit[k] | speed limit ชุดเดียวกับ P (ระยะตาม, curvature, ระยะเบรก, caution) แต่**คิดที่ตำแหน่งที่รถจะไปถึงในก้าวนั้น** รถจึงชะลอก่อนเข้าโค้งที่เห็นอยู่ข้างหน้า |
| \|ω[k]\| ≤ 1.2 rad/s | ขีดจำกัดของ follower |
| v[k] − v[k−1] ≤ 1.0·Δt, \|ω[k] − ω[k−1]\| ≤ 2.0·Δt | ความเร่งที่ `DiffDrive` ทำได้ (การเบรกไม่จำกัด) |
| right[k] − s ≤ e_lateral[k] ≤ left[k] + s, s ≥ 0 | corridor: จุด LiDAR ที่เป็นชั้นวาง (ไม่ใช่คน) ข้าง reference point แต่ละก้าว ตัวรถ (ครึ่งกว้าง 0.29 m) ต้องห่างอย่างน้อย 0.12 m เป็น soft constraint ให้ QP มีคำตอบเสมอ |

**จูน** — [`scripts/experiments/mpc_offline.py`](../scripts/experiments/mpc_offline.py) รัน node จริงทั้ง 2 ตัวโดยไม่ใช้ Gazebo (LiDAR ยิง ray ใส่กล่องชั้นวาง ตัวผู้ใช้ และเสาของรถเอง, UWB ใส่ noise แบบ simulator, รถเป็น unicycle ที่มีขีดจำกัดความเร่ง) รอบละไม่กี่วินาที weight แรกที่ลองทำให้เลี้ยวกระตุกกว่า P 3 เท่า (|dω/dt| 0.8–0.9 เทียบกับ 0.22–0.25 rad/s²) เพิ่ม weight Δω จาก 0.3 เป็น 20 จนเรียบเท่า P (0.24–0.31) แก้ QP ใช้เวลา median 1.4 ms สูงสุดประมาณ 19 ms ต่อรอบ (control loop มี 50 ms)

| offline (ไม่มี Gazebo) | ตามทัน | ใกล้ชั้นวางสุด P → MPC (m) | \|dω/dt\| P → MPC |
|---|---|---|---|
| uturn | ทั้งคู่ | 0.42 → 0.36 | 0.23 → 0.27 |
| tight | ทั้งคู่ | 0.06 → 0.21 | 0.25 → 0.37 |
| walkback | ทั้งคู่ | 0.69 → 0.65 | 0.22 → 0.23 |

**ปัญหาที่เจอใน Gazebo และการแก้** — รอบแรกใน Gazebo ฉาก `tight` MPC เฉียดชั้นวาง 0.02 m (แตะ 0.5 s และ 1.4 s) 2 ใน 3 รอบ และ 1 รอบตามไม่ทัน log บอกว่าตรงหัวชั้นวาง MPC สั่งเลี้ยว**ผิดทาง** (ω = −1.18 rad/s ขณะที่รอยทางไปทางซ้าย และ P สั่ง +1.79) สาเหตุมี 2 ข้อรวมกัน
1. model ใช้ sin e ≈ e ซึ่งผิดมากเมื่อรอยทางหักออกจากหน้ารถ 70–120° (มุมหัวชั้นวาง 90°)
2. ฉาก `tight` รอยทางห่างหัวชั้นวางแค่ 0.35 m แต่รถต้องการ 0.29 + 0.12 = 0.41 m corridor จึงบังคับให้รถออกไปด้านนอกโค้ง และ model ที่ linearize ผิดเลือกทำแบบนั้นด้วยการหมุนผิดทาง

แก้โดยใช้ MPC เฉพาะตอนที่รอยทางอยู่ข้างหน้ารถ (carrot ไม่เกิน ±0.5 rad, parameter `mpc_max_heading`) ถ้าหักมากกว่านั้นให้รถหันด้วยคำสั่ง P ก่อน แล้ว MPC ค่อยรับช่วงต่อ หลังแก้ตามทันครบทุกฉาก แต่ฉาก `tight` ยังเฉียด 0.01 m ได้ 1 ใน 3 รอบ ตรงจังหวะที่ส่งต่อระหว่าง P กับ MPC หลังพ้นหัวชั้นวาง ผลเทียบทั้งหมดอยู่ใน[ข้อ 6.8](#68-mpc-และ-lqr-เทียบกับ-p-control)

**สิ่งที่ได้เรียนรู้** — MPC แบบ linear ใช้ได้ดีในทางตรงและโค้งกว้าง (มองเห็นโค้งข้างหน้าแล้วชะลอก่อน และมี constraint ของล้อครบ) แต่รอยทางของคนเดินมีมุมหักแคบ ซึ่งเกินช่วงที่ model เชิงเส้นใช้ได้ ถ้าจะทำต่อควร linearize รอบแผนรอบก่อน (ใช้ sin และ cos ของมุมจริง แบบ SQP) แทนการสมมติว่ามุมเล็ก และให้ corridor รู้ว่ารถเลื่อนข้างไม่ได้

### 5.8 LQR: ตรวจ gain ของ P-control

**P ที่เล็ง carrot คือ state feedback** — ให้รอยทางตรงช่วงสั้น ๆ และ error เล็ก รถเยื้องจากรอยทาง `e_lateral` (ซ้าย +) และหันเอียง `e_heading` carrot ที่อยู่ข้างหน้า L = 0.8 m บนรอยทางจะอยู่ที่มุม

```
α ≈ −e_lateral / L − e_heading
ω = kp·α = −(kp/L)·e_lateral − kp·e_heading = −K_P·[e_lateral, e_heading]
K_P = [kp/L, kp] = [1.5/0.8, 1.5] = [1.88, 1.50]
```

**LQR ของปัญหาเดียวกัน** — model ของ error (ข้อ 4.2 เขียนเทียบกับรอยทาง แล้ว sin e ≈ e) แบบ discrete ที่ Δt = 0.05 s (control loop 20 Hz)

```
e_lateral[k+1] = e_lateral[k] + Δt·v·e_heading[k]          A(v) = [[1, Δt·v], [0, 1]]
e_heading[k+1] = e_heading[k] + Δt·u[k],  u = ω − v·κ      B    = [[0], [Δt]]

J = Σ ( q_lateral·e_lateral² + q_heading·e_heading² + r·u² )      Q = diag(4, 1),  R = 1
P = AᵀPA − AᵀPB (R + BᵀPB)⁻¹ BᵀPA        (discrete Riccati equation, scipy solve_discrete_are)
K = (R + BᵀPB)⁻¹ BᵀPA                    ω = v·κ − K(v)·[e_lateral, e_heading]
```

| ตัวแปร | ความหมาย |
|---|---|
| `e_lateral` | ระยะที่รถเยื้องออกจากรอยทาง ซ้าย + [m] |
| `e_heading` | มุมของรถลบมุมของรอยทาง [rad] |
| `κ` | curvature ของรอยทาง [1/m] `v·κ` คือความเร็วเลี้ยวที่รอยทางเลี้ยวเอง (feedforward) |
| `Q`, `R` | weight ของ error และของ steering effort: q_lateral = 4 คือยอมเยื้อง 0.5 m เท่ากับหันเอียง 1 rad ส่วน r = 1 คือไม่อยากให้เลี้ยวแรงเกินจำเป็น |
| `K(v)` | gain ที่ได้ เปลี่ยนตามความเร็ว เพราะ A มี v อยู่ข้างใน (ที่ v = 0 คุมการเยื้องไม่ได้เลย จึงคิดตั้งแต่ 0.1 m/s) |

| v (m/s) | K_LQR = [K_lateral, K_heading] | K_P |
|---|---|---|
| 0.2 | [1.93, 1.32] | [1.88, 1.50] |
| 0.4 | [1.92, 1.59] | [1.88, 1.50] |
| 0.6 | [1.91, 1.82] | [1.88, 1.50] |
| 0.8 | [1.90, 2.02] | [1.88, 1.50] |

<p align="center"><img src="media/lqr_vs_p.png" width="900" alt="P gain against LQR gain"></p>

*รูป: ซ้ายคือ gain ของ LQR (น้ำเงิน) เทียบกับ gain ที่ P ใช้อยู่ (ส้ม) ตามความเร็ว เส้นทึบคือ gain ของการเยื้อง เส้นประคือ gain ของการหันเอียง ขวาคือ damping ratio ของ closed loop (สมการ s² + K_heading·s + K_lateral·v = 0 ของ model แบบต่อเนื่อง) เส้นจุดคือ ζ = 0.707 สร้างด้วย [`make_lqr_figure.py`](figures/make_lqr_figure.py)*

**อ่านผลยังไง**
- **K_lateral** ของ LQR (1.90–1.93) แทบเท่ากับของ P (1.88) ทุกความเร็ว
- **K_heading** ของ LQR เพิ่มตามความเร็ว (1.32 → 2.02) ส่วน P คงที่ 1.5 ค่าตรงกันที่ประมาณ 0.3 m/s
- **damping ratio:** closed loop ของ P ที่ 0.6 m/s คือ s² + 1.5s + 1.13 = 0 ได้ ζ = 0.71 ที่ 0.8 m/s ลดเหลือ 0.61 (แกว่งเล็กน้อยตอนวิ่งเร็วสุด) ส่วน LQR รักษา ζ ≥ 0.82 ไว้ด้วยการเพิ่ม K_heading ตามความเร็ว
- **สรุป:** gain ที่จูนไว้ใกล้กับ gain ที่เหมาะที่สุดของ cost ที่สมเหตุสมผล ถ้าจะปรับต่อ LQR บอกว่าควรเพิ่ม `kp_heading` ตามความเร็ว

**ลองใช้ LQR ขับจริง** ([`follow_me_lqr_node.py`](../packages/smart_cart_behaviour/smart_cart_behaviour/follow_me_lqr_node.py) + [`lqr_steering.py`](../packages/smart_cart_behaviour/smart_cart_behaviour/lqr_steering.py), `follower:=lqr`) ความเร็วใช้ speed limit เดิมของ P ส่วนการเลี้ยวใช้ LQR โดยวัด `e_lateral, e_heading` ที่จุดบนรอยทางที่ใกล้รถที่สุด แล้วเทียบแบบ offline ([`mpc_offline.py`](../scripts/experiments/mpc_offline.py)) ในฉาก `tight`

| ตั้งค่า | ตามทัน | ใกล้ชั้นวางสุด (m) | \|dω/dt\| (rad/s², น้อย = เลี้ยวนุ่ม) |
|---|---|---|---|
| P (ใช้อยู่) | ✓ | 0.06 | 0.25 |
| LQR q_heading = 0.25 (q_lateral = 1, 4, 16) | ✓ ✓ ✓ | 0.04–0.05 | 0.53–0.92 |
| LQR q_heading = 1 (q_lateral 0.5–32, 7 ค่า) | 2/7 | 0.00–0.05 | 0.36–1.04 |
| LQR q_heading = 4, 16 (q_lateral = 1, 4, 16) | 0/6 | 0.00–0.05 | 0.48–0.88 |

LQR ขับเองแย่กว่า P ทุกค่าที่ลอง ทั้งที่ gain เกือบเท่ากัน ความต่างอยู่ที่**วัด error ที่ไหน**
- **P วัดที่ carrot ข้างหน้า 0.8 m:** noise ของตำแหน่ง crumb (ประมาณ 0.1–0.2 m) ถูกเฉลี่ยไปตามระยะ และเริ่มเลี้ยวก่อนถึงโค้ง
- **LQR วัดที่จุดใกล้สุด:** รับ noise ของ crumb และของ curvature ที่คิดจาก crumb เข้าไปตรง ๆ จึงเลี้ยวแรงกว่า 2–4 เท่า และพยายามทับรอยผู้ใช้พอดี ตรงหัวชั้นวางในฉาก `tight` รอยผู้ใช้ห่างชั้นวางแค่ 0.35 m แต่รถกว้างครึ่งละ 0.29 m รถเลยเข้าไปชิดชั้นวาง 0–0.05 m แล้วหัวชั้นวางที่เห็นเป็น object สั้นถูกนับเป็นคนข้างรถ (ปัญหาข้อ 2) รถจึงหยุดค้าง

ใช้ q_heading สูงยิ่งแย่ เพราะรถหันตามรอยทางที่มี noise แรงขึ้น LQR follower จึงตั้งค่าเริ่มต้นเป็น q_heading = 0.25 (ค่าเดียวที่ผ่านฉาก `tight` ทุกรอบแบบ offline) ส่วน Q = diag(4, 1) ในตารางด้านบนใช้เทียบ gain กับ P

**ผลใน Gazebo** (q_lateral = 4, q_heading = 0.25, r = 1): ฉาก `tight` ตามทัน 3/3 รอบ ใกล้ชั้นวางสุด 0.15, 0.19, 0.11 m ไม่แตะเลย ฉาก `uturn` ตามทัน ใกล้ชั้นวางสุด 0.30 m ดีกว่าที่ offline บอก แต่ยังเข้าใกล้ชั้นวางมากกว่า P (0.20–0.23 m ในฉาก `tight`) จึงยังใช้ P เป็นค่าเริ่มต้น และใช้ LQR เป็นหลักฐานว่า gain ของ P มีที่มา ดูการวิ่งของทั้ง 3 แบบได้ใน[วิดีโอเทียบ controller](media/demo_controllers.mp4)

<p align="center"><img src="media/follower_compare_tight_norandom_lqr.png" width="560" alt="LQR follower on the tight route in Gazebo"></p>

*รูป: LQR follower ในฉาก `tight` (รอบที่ชิดชั้นวางที่สุด 0.11 m) เส้นประสีน้ำเงินคือผู้ใช้ เส้นสีส้มคือรถ ตอนเลี้ยวรอบหัวชั้นวาง (x ≈ 6 m) รถตามรอยทางชิดกว่า P เพราะ LQR ดูแค่จุดที่ใกล้ที่สุดบนรอยทาง ไม่ได้มองไปข้างหน้าแบบ carrot*

### 5.9 โหมดเรียกรถ (SUMMON)

ทดลองเพิ่ม ([`summon_node.py`](../packages/smart_cart_behaviour/smart_cart_behaviour/summon_node.py)) ผู้ใช้อยู่อีกที่หนึ่งของร้านแล้วกดปุ่ม 4 รถต้องวิ่งมาหาเองจนห่าง 1 m แล้วหยุด (สั่ง IDLE ให้ตัวเอง) ต่างจาก FOLLOW ตรงที่**ไม่มีรอยทาง** ผู้ใช้ไม่ได้เดินนำมาก่อน และระบบ**ไม่มีแผนที่** รถรู้แค่ตำแหน่งผู้ใช้เทียบกับตัวเอง (UWB + Kalman ใน `odom` แบบเดียวกับ FOLLOW) กับ LiDAR

**ทำไมใช้ Bug algorithm** — ถ้าไม่มีแผนที่ ก็วางเส้นทางล่วงหน้าแบบ A* ไม่ได้ ตระกูล Bug ใช้แค่ "ทิศไปเป้าหมาย" กับ "เซนเซอร์ระยะใกล้" ซึ่งมีครบ และพิสูจน์ได้ว่าถึงเป้าเสมอถ้าเป้าไปถึงได้ (complete) เมื่อเป้าไม่ขยับและรู้ตำแหน่งตัวเองแม่น หลักคือ วิ่งตรงไปหาเป้า เจอสิ่งกีดขวางก็เดินเลียบขอบมันไปจนกว่าจะ "ออกได้" แล้ววิ่งตรงต่อ

`summon_node` สืบทอดจาก `follow_me_breadcrumb_node` จึงได้ trilateration, Kalman, การอ่าน TF, การตัดจุด LiDAR ที่โดนตัวรถและตัวผู้ใช้ การแยกคนกับชั้นวาง และการชะลอเมื่อมีคนข้างหน้ามาเหมือนกันทุกอย่าง และ safety layer ยังอยู่ระหว่าง node กับล้อเหมือนทุกโหมด

**State machine** (ประกาศทาง `/summon/state`)

| State | รถทำอะไร | ออกจาก state เมื่อ |
|---|---|---|
| `GO` | หันหาผู้ใช้ (หมุนอยู่กับที่ถ้าผิดทิศเกิน 60°) แล้ววิ่งตรงเข้าหา ด้วย P-control แบบเดียวกับ FOLLOW เร็วสุด 0.6 m/s ชะลอตามระยะเบรก | ชั้นวางใน corridor ข้างหน้าใกล้กว่า 0.7 m → `WALL` · ห่างผู้ใช้ไม่เกิน 1 m → `DONE` |
| `WAIT` | มีคนอยู่ข้างหน้า หยุดรอ | คนเดินออกไป → state เดิม · ยังอยู่เกิน 4 s → นับจุดนั้นเป็นสิ่งกีดขวางนิ่ง แล้วเข้า `WALL` |
| `WALL_LEFT` / `WALL_RIGHT` | เดินเลียบขอบสิ่งกีดขวางห่าง 0.40 m ที่ 0.35 m/s โดยให้ขอบอยู่ซ้าย / ขวา | เข้าเงื่อนไขออก (ด้านล่าง) → `GO` · วนกลับมาจุดเริ่ม → ลองอีกข้าง |
| `DONE` | หยุด แล้วสั่ง `/nav/set_mode IDLE` | — |
| `FAILED` | หยุด แล้วสั่ง IDLE (อ้อมครบทั้ง 2 ข้างแล้วไม่ถึง หรือเกิน 180 s) | — |

**1. เลือกอ้อมทางไหน (TangentBug)** — ตอนชนชั้นวาง ไล่หาทิศที่โล่ง (corridor กว้าง 0.7 m ยาว 1.5 m ไม่มีจุดของชั้นวาง) โดยเริ่มจากทิศไปหาผู้ใช้แล้วกวาดออกไปทั้งซ้ายและขวาทีละ 5° ข้างไหนเจอทิศโล่ง**ก่อน** คือปลายชั้นวางข้างที่ใกล้ทิศผู้ใช้กว่า ก็อ้อมทางนั้น (`choose_side`) เดิมใช้กฎตายตัว (เลี้ยวไปทางที่ผู้ใช้อยู่) ซึ่งผิดเมื่อชนชั้นวางตรง ๆ: ผู้ใช้อยู่เยื้องซ้ายนิดเดียว แต่ปลายชั้นวางด้านขวาใกล้กว่ามาก

**2. เดินเลียบขอบ (`wall_follow_command`)** — เลือกจุดของสิ่งกีดขวางที่ใกล้กลางรถที่สุด ทิศของจุดนั้นคือ φ เส้นสัมผัสขอบคือ φ − side·π/2 แล้วบวกแก้ระยะ

```
heading = (φ − side·π/2) + side · k_gap · (gap − gap_want)        k_gap = 1.5, gap_want = 0.40 m
ω = k_heading · heading                                           k_heading = 1.5
v = wall_speed · max(0, cos heading)
```

ห่างเกินก็เลี้ยวเข้า ใกล้เกินก็เลี้ยวออก พอถึงปลายชั้นวาง จุดที่ใกล้สุดจะค่อย ๆ หมุนไปอยู่ที่มุม เส้นสัมผัสจึงพารถเลี้ยวอ้อมหัวชั้นวางเองโดยไม่ต้องมี state "เลี้ยวมุม" แยก ถ้าข้างหน้ามีของใกล้กว่า 0.45 m (มุมด้านใน) ให้หมุนออกอยู่กับที่ ถ้ามองไม่เห็นขอบแล้ว ให้วิ่งโค้งเข้าหาข้างนั้น

**3. ตามขอบเดิม** — จำตำแหน่งของจุดขอบที่ใช้ในรอบก่อน (ในพิกัด `odom`) รอบถัดไปเลือกเฉพาะจุดที่ห่างจากเดิมไม่เกิน 0.5 m ไม่อย่างนั้น ตอนถึงปลายชั้นวาง ชั้นวางถัดไปที่อยู่อีกฝั่งช่อง 1.5 m จะกลายเป็น "จุดที่ใกล้สุด" แล้วรถจะวิ่งเลยปลายไปเกาะชั้นวางผิดอัน ตอนเริ่ม `WALL` ก็ตั้งจุดนี้เป็นชั้นวางที่เพิ่งชน (ก่อนแก้ รถเกาะชั้นวางอีกอันที่มุมแล้ววนอยู่รอบเดิม)

**4. เงื่อนไขออกจากขอบ** — ต้องครบ 3 ข้อ และเดินเลียบขอบมาแล้วอย่างน้อย 1.5 s
- ใกล้ผู้ใช้กว่าตอนชน (hit point H) อย่างน้อย 0.3 m: กันการออกแล้วกลับมาชนจุดเดิมวนไม่จบ (หลักของ Bug2)
- ทางไปผู้ใช้โล่ง (corridor กว้าง 0.9 m ยาว 2 m หรือถึงตัวผู้ใช้): ตามหลัก DistBug ทำให้ออกได้ทันทีที่อ้อมพ้นปลายชั้นวาง ไม่ต้องรอกลับถึง m-line (เส้นตรงจากจุดเริ่มถึงผู้ใช้) แบบ Bug2 ซึ่งบางทีต้องเดินรอบชั้นวางทั้งอัน
- ผู้ใช้อยู่ฝั่งที่เปิด (มุมไปผู้ใช้เทียบกับข้างของขอบไม่เกิน 100°): ไม่ออกถ้าผู้ใช้ยังอยู่หลังชั้นวาง

ถ้าวนกลับมาที่ H หลังเดินขอบไปแล้ว 3 m แปลว่าอ้อมข้างนี้ไม่ได้ ให้ลองอีกข้างหนึ่งครั้ง แล้วค่อย `FAILED`

**5. คนกับของนิ่ง** — คน (กลุ่มจุดเล็กกว่า 0.7 m หรือขยับเกิน 0.15 m ใน 1 s) ข้างหน้าทำให้หยุดรอ ไม่อ้อม เพราะคนมักเดินออกไปเอง แต่ปลายชั้นวางที่มองตรง ๆ หรือกล่องเล็ก ก็เล็กกว่า 0.7 m เหมือนกัน ถ้ายังอยู่เกิน 4 s จึงนับจุดเหล่านั้นเป็นของนิ่ง แล้วอ้อม และระหว่างเดินเลียบขอบ ของขนาดคนที่ไม่ขยับและอยู่ใกล้ข้างรถก็นับเป็นส่วนของขอบด้วย (เดิมรถเฉี่ยวกล่องที่ (2, 0.6) เพราะ safety layer ดูแค่ข้างหน้า)

**6. ท้ายรถไม่กวาดชั้นวางอีกฝั่ง** — รถหมุนรอบเพลาล้อหน้า (x = 0.25 m) ไม่ใช่กลางรถ ตอนเลี้ยวอ้อมปลายชั้นวางในช่องแคบ ถ้าอีกฝั่งมีของใกล้กว่า 0.25 m:
- ของอยู่ข้าง**หน้า**รถ: หันหัวเข้าหาขอบที่ตามอยู่ (หัวรถจึงออกห่างของ)
- ของอยู่ข้าง**ท้าย**รถ: หันหัว**ออก**จากขอบ ซึ่งทำให้ท้ายเหวี่ยงไปอีกทาง ออกห่างของ

พร้อมลดความเร็วลงตามระยะ เดิมหันหัวเข้าขอบเสมอ ท้ายรถจึงเหวี่ยงเข้าหาชั้นวาง B จนเหลือ 0.04 m

<p align="center"><img src="media/summon_other_aisle.png" width="720" alt="Summon from the other aisle"></p>

*รูป: ฉาก `other_aisle` (`localization:=ekf`) รถเริ่มที่จุดส้ม (3.5, 3) ผู้ใช้อยู่อีกช่องทางเดินที่ (3.5, −3) วงกลมประคือระยะ 1 m สีส้มคือ `GO` สีเขียวคือ `WALL_RIGHT` สีม่วงคือ `WALL_LEFT` รถเลียบชั้นวางบนไปทางขวา ลงช่องระหว่างชั้นวางมาที่ทางเดินกลาง แล้วเลียบชั้นวางล่างไปอ้อมปลายด้านซ้าย ก่อนวิ่งตรงเข้าหาผู้ใช้ ทางยาว 16 m (เส้นตรง 6 m)*

ค่าจูนทั้งหมดอยู่ใน `SUMMON_TUNING` (ประกาศเป็น ROS parameter) ผลวัดอยู่ใน[ข้อ 6.12](#612-โหมดเรียกรถ-summon)

---

## 6. ผลการทดสอบ

ทดสอบบน Gazebo แบบ headless ด้วยสคริปต์ใน [`scripts/experiments/`](../scripts/experiments/) แต่ละรอบเปิด sim ใหม่ ให้ผู้ใช้เดินตาม waypoint แล้ววัดทุกค่าจาก ground truth ของ Gazebo (ไม่ใช่ odom ของรถ) ผลทั้งหมดในข้อนี้มาจากโค้ดเวอร์ชันปัจจุบัน

| ฉาก | ผู้ใช้เดินอย่างไร |
|---|---|
| `uturn` | เดินตามทางเดินกลาง เลี้ยวซ้ายเข้าช่องกว้าง 1.5 m ระหว่างชั้นวาง A กับ B แล้วย้อนกลับมาทางเดินด้านบน (เลี้ยวห่างหัวชั้นวาง A 0.75 m) |
| `tight` | เหมือน `uturn` แต่เลี้ยวชิดหัวชั้นวาง A (ห่าง 0.35 m) และเดินกลับห่างชั้นวางแค่ 0.47 m |
| `crossing` | เดินตรงตามทางเดินกลาง พอผู้ใช้เดินผ่าน x = 3.2 m ไป คนเดินสุ่มคนหนึ่งจะเดินตัดทางระหว่างผู้ใช้กับรถ |
| `walkback` | เดินออกไปข้างหน้า 4 m แล้วหันกลับเดินสวนผ่านข้างรถ (ห่างลำตัว 0.5 m) ไปจนเลยจุดเริ่มของรถ รถต้องหมุนกลับแล้วตามไปอีกทาง |

สั่งรันได้ด้วย `python3 scripts/experiments/compare_followers.py <follower...> --route <ฉาก> [--no-random] [--dropout s] [--nlos m] [--drive ros2_control]`

**ตรวจซ้ำหลังแก้โค้ด** — หลังเปลี่ยน follower มาใช้ sim time, TF, parameter, message ใหม่ และกรอง UWB ทีละค่า ได้รัน breadcrumb ซ้ำทุกฉากเทียบกับก่อนแก้ (โค้ด commit ก่อนหน้า) ตามทันครบทุกฉากเหมือนเดิม ใกล้ชั้นวางสุด crossing 0.35 → 0.32 m, tight 0.17 → 0.20 / 0.23 m, tight + UWB หาย 3 s 0.28 → 0.28 m, uturn 0.30 → 0.14 / 0.30 / 0.33 m (รอบ 0.14 m เป็นรอบเดียวที่ต่ำ อีก 2 รอบเท่าเดิม) จึงถือว่าไม่ได้ทำให้แย่ลง ตารางในข้อ 6.1–6.4 เป็นผลชุดก่อนหน้าซึ่งยังใช้ได้

### 6.1 ตามรอยทาง (breadcrumb) กับวิ่งตรงเข้าหาผู้ใช้ (direct)

<p align="center"><img src="media/follower_compare_tight_norandom.png" width="900" alt="direct vs breadcrumb, tight corner"></p>

*รูป: เส้นทางจริงจาก Gazebo มองจากด้านบน (พิกัด world) เส้นประฟ้าคือผู้ใช้ เส้นส้มคือรถ สี่เหลี่ยมเทาคือชั้นวาง ซ้ายคือแบบวิ่งตรงเข้าหาผู้ใช้ ขวาคือแบบตามรอยทาง หัวรูปบอกระยะใกล้ชั้นวางที่สุด เวลาที่ติดอยู่กับที่ และระยะที่หยุดห่างผู้ใช้*

ฉาก `tight` ไม่มีคนเดินสุ่ม: แบบ direct (ซ้าย) ตัดมุมเข้าหาผู้ใช้จนชนหัวชั้นวาง A ฝั่งขวา (ระยะห่าง 0 m นาน 1.1 s) ส่วน breadcrumb (ขวา) เลี้ยวตามทางที่ผู้ใช้เดิน ห่างชั้นวางอย่างน้อย 0.28 m ในฉาก `uturn` ที่มุมกว้างกว่า ทั้งสองแบบผ่านได้โดยไม่ชน ([รูป](media/follower_compare_uturn_norandom.png))

### 6.2 คนเดินตัดหน้า

<p align="center"><img src="media/follower_compare_crossing.png" width="560" alt="pedestrian crossing between user and cart"></p>

*รูป: เส้นทางจริงจาก Gazebo เส้นประฟ้าคือผู้ใช้ เส้นส้มคือรถ เส้นจุดเทาคือคนเดินสุ่ม คนที่เดินจาก (3.2, −0.9) ขึ้นไป (3.2, 1.0) คือคนที่เดินตัดระหว่างผู้ใช้กับรถ รถไม่ได้หลบออกนอกแนว แค่ชะลอแล้วรอให้คนเดินพ้น*

รถเห็นคนที่เดินเข้ามาในโซนด้านหน้าแล้วชะลอเหลือ 0.3 m/s ถ้าคนเข้ามาใน corridor หน้ารถ ใกล้กว่า 0.6 m รถจะหยุดรอก่อน แล้วตามผู้ใช้ต่อเมื่อทางโล่ง ทดสอบ 5 รอบ ไม่ชนเลยสักรอบ

### 6.3 สรุปผลทุกรอบ (breadcrumb)

"ใกล้คนอื่นสุด" และ "ใกล้ผู้ใช้สุด" วัดจากขอบรถถึงขอบตัวคน (รัศมีคน 0.22 m) "หยุดห่าง" วัดจากกลางรถถึงกลางตัวผู้ใช้หลังผู้ใช้หยุด ตามทันคือหยุดห่างไม่เกิน 1.6 m

| ฉาก | คนเดินสุ่ม | รอบ | ตามทัน | หยุดห่าง (m) | ใกล้ชั้นวางสุด (m) | ใกล้คนอื่นสุด (m) | ใกล้ผู้ใช้สุด (m) |
|---|---|---|---|---|---|---|---|
| crossing | มี | 5 | 5/5 | 1.05–1.21 | 0.28–0.46 | 0.49–0.67 | 0.48–0.64 |
| tight | ไม่มี | 3 | 2/3 | 1.22–1.61 | 0.25–0.28 | — | 0.64–0.89 |
| tight | มี | 1 | 1/1 | 1.20 | 0.22 | 1.19 | 0.62 |
| uturn | ไม่มี | 2 | 2/2 | 1.11–1.13 | 0.22–0.23 | — | 0.54–0.56 |
| uturn | มี | 1 | 1/1 | 1.18 | 0.16 | 0.43 | 0.60 |

รอบ `tight` ที่ไม่ผ่านไม่ได้ชน แต่รถยังตามมาไม่ถึงตอนจบการทดสอบ (หยุดห่าง 1.61 m เกินเกณฑ์ 1 cm) น่าจะเพราะรถชะลอตอนผ่านปลายชั้นวาง ([ข้อ 8 ปัญหาที่ยังติดอยู่ ข้อ 2](#ปัญหาที่ยังติดอยู่)) ทุกรอบไม่มีการชนชั้นวาง คน หรือผู้ใช้

หลังแก้ส่วนด้านข้าง (แยกชั้นวางกับคน) ช่วงชะลอ (เดินหน้าขั้นต่ำ 0.1 m/s) จำกัดการหมุนหลบ 90° และคนเดินสุ่มหลบขอบรถ (ข้อ 4.3, 5.3) ทดสอบซ้ำ 8 รอบ: uturn มีคนเดินสุ่ม 4/4 (หยุดห่าง 1.07–1.20 m), มุมแคบ 2/2 (ใกล้ชั้นวางสุด 0.22–0.23 m), คนตัดหน้า 2/2 (ใกล้คนสุด 0.57–0.61 m) ไม่ชนทุกรอบ ใกล้คนเดินสุ่มที่สุด 0.11 m ตอนคนเดินเข้ามาชิดข้างรถที่จอดเกือบนิ่ง (0.07 m/s)

### 6.4 สัญญาณ UWB หาย

`compare_followers.py --route tight --no-random --dropout <วินาที>` ตัดสัญญาณ UWB ตอนผู้ใช้เดินถึง y = 1.0 m คือกำลังจะเลี้ยวอ้อมหัวชั้นวาง A ระหว่างที่สัญญาณหาย ผู้ใช้เดินต่อ รถหยุดหลังสัญญาณหาย 1 s และเมื่อสัญญาณกลับมา ค่าจาก Kalman จะค่อย ๆ ไหลไปหาตำแหน่งใหม่

| สัญญาณหาย | ตามทัน | หยุดห่าง (m) | ใกล้ชั้นวางสุด (m) |
|---|---|---|---|
| 3 s (2 รอบ) | 2/2 | 1.13, 1.45 | 0.17–0.22 |
| 4 s (2 รอบ) | 0/2 | 1.83, 2.16 | 0.09–0.11 |

<p align="center"><img src="media/follower_compare_tight_norandom_dropout.png" width="560" alt="UWB lost for 4 s at the corner"></p>

*รูป: เส้นทางจริงของรอบที่สัญญาณ UWB หาย 4 s ตอนผู้ใช้ (เส้นประฟ้า) เดินถึง y = 1.0 m รถ (เส้นส้ม) อ้อมหัวชั้นวาง A ได้แต่เฉียดเหลือ 0.09 m และยังตามไม่ถึงตอนจบการทดสอบ*

ไม่ชนชั้นวาง แต่ถ้าสัญญาณหาย 4 s ตรงหัวมุม รถเฉียดชั้นวางใกล้ขึ้นมาก และตามไม่ทันก่อนจบการทดสอบ เพราะช่วงที่ไม่มีสัญญาณไม่มีรอยทาง รอยทางจึงต่อเป็นเส้นตรงตัดมุมชั้นวาง

ลองแก้ด้วยการรีเซ็ต Kalman ทันทีที่สัญญาณกลับมา (ให้ตำแหน่งกระโดดไปจุดใหม่ ไม่ไหล) ผลแย่ลง ตามทัน 0/4 รอบ รอบ 4 s รถไปติดหมุนอยู่ในช่องระหว่างชั้นวาง A กับ B นาน 9 s เพราะรอยทางกลายเป็นเส้นตรงตัดหัวชั้นวางทันที จึงไม่ได้ใช้วิธีนี้

### 6.5 ปุ่มรีโมตและกรณีอื่น

| การทดสอบ | ผล |
|---|---|
| กด STOP ขณะรถวิ่ง 0.53 m/s ([`check_modes.py`](../scripts/experiments/check_modes.py)) | `/cmd_vel` เป็น 0 ภายใน 1 ms แล้วไม่ขยับเลยตลอด 4 s ที่ผู้ใช้เดินออกไป |
| กด FOLLOW อีกครั้ง | ตามทันและหยุดห่าง 1.13 m ภายใน 12 s |
| กด IDLE | รถไม่ขยับ ขณะที่ผู้ใช้เดินออกไป 2.2 m |
| ผู้ใช้อยู่ด้านหลังหรือด้านข้าง | v = 0 รถหมุนอยู่กับที่ ไม่วิ่งหนี (พจน์ `cos α` ในข้อ 5.2) |
| LiDAR เห็นของที่ 0.3 m แต่ ultrasonic เห็นโล่ง 2 m | ยังห้ามเดินหน้า (unit test) |
| LiDAR หยุดส่งข้อมูลเกิน 0.5 s | รถหยุดนิ่งสนิท ไม่หมุนและไม่ถอย (unit test) |
| `navigation_node` ล่มระหว่าง FOLLOW (kill process ใน sim) | follower ส่ง 0 ภายใน 1.3 s หลัง kill รถวิ่งต่ออีก 0.17 m ระหว่างเบรกจาก 0.64 m/s แล้วหยุด ขณะที่ผู้ใช้ยังเดินต่อ |
| `check_modes.py` กับ `follower:=mpc` | STOP → 0 ภายใน 1 ms, FOLLOW อีกครั้งหยุดห่าง 1.10 m, IDLE ไม่ขยับ (ผ่านเหมือน breadcrumb) |
| ล้อไถลข้างตอนเลี้ยวที่ 0.8 m/s, 1.2 rad/s ([`measure_slip.py`](../scripts/experiments/measure_slip.py)) | ≤ 0.022 m/s (ข้อ 4.2) |

### 6.6 สัญญาณ UWB ถูกชั้นวางบัง (NLOS)

`--nlos 0.3` (launch `nlos:=0.3`) ทำให้ระยะของ anchor ที่ชั้นวางบังยาวขึ้น 0.3 m + |N(0, 0.1²)| ([ข้อ 4.5](#45-model-ของการวัด-uwb)) ฉาก `tight` เป็นฉากที่โดนบังมากที่สุด เพราะผู้ใช้เลี้ยวอ้อมหัวชั้นวางแล้วเดินอีกฝั่ง

| follower | ตามทัน | หยุดห่าง (m) | ใกล้ชั้นวางสุด (m) |
|---|---|---|---|
| breadcrumb | ✓ | 1.08 | 0.23 |
| mpc | ✓ | 1.16 | 0.20 |

ตามทันทั้งคู่ และใกล้ชั้นวางพอ ๆ กับตอนไม่มี NLOS (0.17–0.23 m) bias ที่เข้ามาเฉพาะบาง anchor ทำให้ตำแหน่งจาก trilateration เพี้ยนไปทางเดียว แต่ Kalman กับการวาง crumb ทุก 0.4 m กรองไว้ได้ในระดับนี้ ยังไม่ได้ลองค่าที่มากกว่า 0.3 m

### 6.7 ผู้ใช้เดินกลับหลังผ่านรถ (`walkback`)

| follower | ตามทัน | หยุดห่าง (m) | ใกล้ชั้นวางสุด (m) | ขอบรถใกล้ผู้ใช้สุด (m) |
|---|---|---|---|---|
| breadcrumb | ✓ | 1.25 | 0.54 | 0.59 |
| mpc | ✓ | 1.11 | 0.72 | 0.37 |

ปิดปัญหาข้อ 6 ในข้อ 8 ที่เดิมยังไม่ได้ทดสอบ รถหมุนกลับอยู่กับที่แล้วตามไปอีกทางได้ ไม่ถอยหลัง ช่วงที่ผู้ใช้เดินสวนผ่านข้างรถ ผู้ใช้เข้าใกล้ขอบรถที่สุด 0.37–0.59 m

### 6.8 MPC และ LQR เทียบกับ P-control

รันใน Gazebo ด้วยโค้ดปัจจุบัน (MPC และ LQR ให้ P หันรถก่อนเมื่อรอยทางหักเกิน 0.5 rad, [ข้อ 5.7](#57-mpc-ตามรอยทาง-followermpc), [5.8](#58-lqr-ตรวจ-gain-ของ-p-control)) ไม่มีคนเดินสุ่ม ยกเว้น `crossing` ช่อง "—" คือไม่ได้รัน

| ฉาก | ตามทัน P · LQR · MPC | ใกล้ชั้นวางสุด P (m) | ใกล้ชั้นวางสุด LQR (m) | ใกล้ชั้นวางสุด MPC (m) | หมายเหตุ |
|---|---|---|---|---|---|
| uturn | 3/3 · 1/1 · 1/1 | 0.14, 0.30, 0.33 | 0.30 | 0.23 | |
| tight | 2/2 · 3/3 · 3/3 | 0.20, 0.23 | 0.15, 0.19, 0.11 | 0.29, 0.20, **0.01** | MPC แตะชั้นวาง 0.9 s ใน 1 รอบ |
| crossing (มีคนเดินสุ่ม) | 1/1 · — · 1/1 | 0.32 | — | 0.34 | ใกล้คนตัดหน้าสุด P 0.53 m, MPC 0.51 m |
| tight + UWB หาย 3 s | 1/1 · — · 1/1 | 0.28 | — | 0.28 | |
| tight + NLOS 0.3 m | 1/1 · — · 1/1 | 0.23 | — | 0.20 | |
| walkback | 1/1 · — · 1/1 | 0.54 | — | 0.72 | |

LQR ตามทันทุกรอบที่รันและไม่แตะชั้นวาง แต่ในฉาก `tight` เข้าใกล้ชั้นวางกว่า P ทุกรอบ ตรงกับที่ offline บอกว่า LQR พยายามทับรอยผู้ใช้พอดี ส่วน P เล็ง carrot ข้างหน้าจึงอ้อมกว้างกว่าเล็กน้อย

**สรุป** — MPC ตามทันครบทุกฉากเหมือน P ในทางตรงและโค้งกว้างผลพอ ๆ กัน แต่ที่มุมแคบหัวชั้นวาง (`tight`) ไม่สม่ำเสมอเท่า P (1 ใน 3 รอบแตะชั้นวาง) ทั้งที่ในการจำลอง offline MPC ห่างชั้นวางมากกว่า P (0.21 เทียบกับ 0.06 m) ความต่างนี้มาจากสิ่งที่ offline ไม่มี คือล้อไถลเล็กน้อย safety layer ที่ลด ω เหลือ 50–80 % เมื่อมีของใกล้ (MPC วางแผนโดยคิดว่าคำสั่งถูกทำครบ) และจังหวะส่งต่อระหว่าง P กับ MPC ตรงหัวชั้นวาง **จึงยังใช้ P (`breadcrumb`) เป็นค่าเริ่มต้น** และเก็บ MPC ไว้เป็นตัวเลือกพร้อมผลเทียบ จำนวนรอบยังน้อย (ฉากละ 1–3 รอบ) ตัวเลขจึงบอกแนวโน้มได้ แต่ยังไม่พอจะบอกความต่างเล็ก ๆ

### 6.9 ros2_control (`drive:=ros2_control`)

| ฉาก (breadcrumb) | ตามทัน | หยุดห่าง (m) | ใกล้ชั้นวางสุด (m) | เทียบกับ gz DiffDrive |
|---|---|---|---|---|
| uturn | ✓ | 1.16 | 0.21 | 0.14–0.33 m |
| tight | ✓ | 1.16 | 0.24 | 0.17–0.23 m |

`diff_drive_controller` ตั้งขีดจำกัดเท่า plugin เดิม ผลจึงอยู่ในช่วงเดียวกัน controller ทั้ง 2 ตัว (`joint_state_broadcaster`, `diff_drive_controller`) ขึ้นเป็น active ตอนเปิด sim และ follower ไม่ต้องแก้อะไร เพราะอ่านตำแหน่งรถจาก TF ซึ่ง `diff_drive_controller` ส่งให้เอง ยังใช้ gz DiffDrive เป็นค่าเริ่มต้น เพราะผลวัดทั้งหมดในข้อ 6.1–6.4 วัดด้วยแบบนั้น

### 6.10 ตำแหน่งเซนเซอร์

ข้อ 4.1 แสดงว่า LiDAR ในตะกร้าจะมองไม่เห็นด้านหลังเมื่อมีสินค้า จึงเพิ่มแบบ `sensor_layout:=bumper` แล้วทดสอบ 2 เรื่อง

**1. แบบ `bumper` ทำงานเท่าแบบเดิมไหม** (breadcrumb)

| ฉาก | basket: ใกล้ชั้นวางสุด (m) | bumper: ตามทัน | bumper: ใกล้ชั้นวางสุด (m) | bumper: หยุดห่าง (m) |
|---|---|---|---|---|
| uturn | 0.14–0.33 | ✓ | 0.30 | 1.15 |
| tight | 0.17–0.28 | ✓ | 0.20 | 1.16 |
| crossing (มีคนเดินสุ่ม) | 0.32–0.36 | ✓ ✓ | 0.35, 0.38 | 1.16, 1.12 |
| walkback | 0.54 | ✓ | 0.55 | 1.18 |

ผลอยู่ในช่วงเดียวกับแบบเดิม ใกล้คนตัดหน้าสุดในฉาก crossing 0.33–0.63 m (แบบเดิม 0.38–0.54 m)

**2. ของเตี้ยบนทาง (`lowbox`)** — ผู้ใช้เดินตรงตามทางเดินกลาง พอผ่าน x = −0.4 m ไปแล้ว จะมีกล่องสูง 0.3 m โผล่บนรอยทางที่ x = −1.0 m ระหว่างผู้ใช้กับรถ กล่องนี้เตี้ยกว่าระนาบ LiDAR แบบเดิม (0.425 m) แต่สูงกว่าแบบ `bumper` (0.25 m) และ ultrasonic ด้านหน้า (0.275 m)

| แบบ | ใครเห็นกล่อง | เกิดอะไรขึ้น | ตามทัน |
|---|---|---|---|
| `basket` | ultrasonic เท่านั้น | safety หยุดรถ (EMERGENCY STOP 18 ครั้ง) แต่ follower ไม่รู้ว่ามีกล่อง ยังสั่งเดินหน้าตลอด รถค้างอยู่หน้ากล่อง 18 s จนจบการทดสอบ | ✗ (2 รอบ) |
| `bumper` | LiDAR | follower เห็นกล่อง ชะลอ หยุดรอ 2 s แล้วหมุนหลบ แต่พอกล่องมาอยู่ข้างมุมรถ กล่องเล็กถูกนับเป็นคน (หยุด ไม่เลี้ยวหนี) และรอยทางยังดึงรถกลับเข้าหากล่อง | ✗ (2 รอบ รอบหนึ่งลองให้ของเล็กที่ไม่ขยับนับเป็นสิ่งกีดขวาง ดูปัญหาข้อ 9) |

ย้าย LiDAR ไปกันชนทำให้ follower **เห็น**ของเตี้ย แต่ยัง**อ้อม**ไม่ได้ ปัญหาข้อ 9 ในข้อ 8

**สรุปเรื่องเซนเซอร์** — ยังใช้ `basket` เป็นค่าเริ่มต้น เพราะผลวัดทั้งหมดใช้แบบนี้ และใน sim ตะกร้าว่างเสมอ แต่ถ้าทำรถจริงควรใช้แบบ `bumper` (ไม่มีอะไรในตะกร้าบังได้ เห็นของเตี้ย มีเซนเซอร์ด้านหลัง) แล้วเพิ่มเซนเซอร์ด้านข้าง เพราะทั้ง 2 แบบมองข้างรถได้ไม่พอเมื่อตะกร้ามีของ

### 6.11 IMU + EKF เทียบกับ wheel odometry

[`measure_odom_drift.py`](../scripts/experiments/measure_odom_drift.py) เปิด sim ด้วย `localization:=ekf` ปิด node อื่น แล้วสั่งรถวิ่งชุดเดิมทุกรอบ (หมุนอยู่กับที่ 180° และ 360°, วิ่งตรง, วิ่งวงกลมซ้ายและขวา, S-curve, ถอยหลัง รวม 19.4 m ใน 37 s) เทียบ `/odom` (wheel) กับ `/odometry/filtered` (EKF) กับ ground truth ของ Gazebo หลังจัดให้ตรงกันตอนเริ่ม

```bash
python3 scripts/experiments/measure_odom_drift.py [--mu 0.3] [--drive ros2_control]
```

| ชั้นขับล้อ / พื้น | wheel: ตำแหน่ง / มุม ตอนจบ | wheel: RMS | EKF: ตำแหน่ง / มุม ตอนจบ | EKF: RMS |
|---|---|---|---|---|
| gz DiffDrive, μ = 1.0 | 1.82 m / 46.0° | 0.95 m | **0.02 m / 0.1°** | 0.03 m |
| gz DiffDrive, μ = 0.3 (พื้นลื่น) | 3.81 m / 90.9° | 1.96 m | **0.14 m / 2.0°** | 0.09 m |
| ros2_control, μ = 1.0 | 0.56 m / 116.5° | 0.37 m | **0.37 m / 0.4°** | 0.10 m |

error ของ wheel odom ส่วนใหญ่มาจากมุม (ล้อลื่นตอนหมุนอยู่กับที่) แล้วลามเป็น error ตำแหน่ง EKF แก้มุมได้เกือบหมดเพราะเชื่อ gyro ตอนเลี้ยว error ตำแหน่งที่เหลือของ ros2_control มาจากความเร็วเดินหน้าของล้อซึ่ง IMU ช่วยไม่ได้ ตรวจแล้วว่า `odom → base_link` บน `/tf` มีผู้ส่งตัวเดียว (EKF 30 Hz ไม่มี stamp ย้อนหลัง)

**กับ follow mode** (`compare_followers.py --launch localization:=ekf`): `uturn` ตามทัน ใกล้ชั้นวางสุด 0.43 m · `tight` ตามทัน 0.16 m (wheel odom รอบเดียวกัน 0.27 m) ตามที่คาด follow mode ได้ประโยชน์จาก EKF น้อย เพราะรอยทางกับผู้ใช้อยู่ใน `odom` เดียวกัน error หักล้างกัน (ข้อ 7) EKF ช่วยตอนที่ต้องวิ่งไกลโดยไม่มีรอยทาง เช่น SUMMON

### 6.12 โหมดเรียกรถ (SUMMON)

[`summon_test.py`](../scripts/experiments/summon_test.py) spawn รถและผู้ใช้ตามฉาก กด SUMMON แล้วจับเวลาจนรถถึงระยะ 1.4 m (1.0 m + error ของ UWB) วัดจาก ground truth ทุกฉากไม่มีคนเดินสุ่ม ยกเว้น `crowded`

```bash
python3 scripts/experiments/summon_test.py [ฉาก...] [--launch localization:=ekf]
```

| ฉาก | รถ → ผู้ใช้ | ผ่านอะไร |
|---|---|---|
| `open` | (−8, 0) → (−4, 1.5) | ทางโล่ง |
| `facing_away` | (−5, 0) หันหลัง → (−8.5, 1) | ผู้ใช้อยู่ข้างหลังรถ |
| `behind_shelf` | (3.5, 0) → (3.5, 3) | ชั้นวาง 1 อันขวาง |
| `other_aisle` | (3.5, 3) → (3.5, −3) | ชั้นวาง 2 อันขวาง (ทางเดินบนไปทางเดินล่าง) |
| `far` | (−4.5, 0) → (4.5, 3) | ไกล 9.5 m และอ้อมชั้นวาง A |
| `nlos` | เหมือน `other_aisle` + `nlos:=0.3` | UWB ทะลุชั้นวาง ระยะยาวเกินจริง |
| `crowded` | เหมือน `behind_shelf` + คนเดินสุ่ม 3 คน | คนเดินผ่าน |

**ก่อนและหลังจูน** (ถึงผู้ใช้ทุกฉาก ทั้ง wheel odom และ EKF รวม 14 รอบ ทั้งก่อนและหลัง) ค่าในตารางคือ เวลา (s) / ระยะขอบรถถึงชั้นวางที่ใกล้สุด (m) และเวลาที่แตะชั้นวาง

| ฉาก | wheel ก่อนจูน | wheel หลังจูน | EKF ก่อนจูน | EKF หลังจูน |
|---|---|---|---|---|
| open | 8.8 / 1.35 | 9.6 / 1.43 | 9.7 / 1.33 | 10.4 / 1.39 |
| facing_away | 8.9 / 1.08 | 9.8 / 1.12 | 9.2 / 1.19 | 8.8 / 1.14 |
| behind_shelf | 28.9 / 0.14 | 30.1 / 0.18 | 28.4 / 0.15 | 30.0 / 0.17 |
| other_aisle | 120.9 / 0.02 แตะ 0.8 s | **56.4 / 0.18** | 55.5 / 0.13 | 56.6 / 0.14 |
| far | 31.2 / 0.08 | **27.3 / 0.33** | 116.3 / 0.04 แตะ 0.4 s | **27.7 / 0.36** |
| nlos | 119.9 / 0.04 แตะ 0.2 s | **58.3 / 0.24** | 167.2 / 0.03 แตะ 0.8 s | **55.5 / 0.14** |
| crowded | 30.1 / 0.17 | 30.1 / 0.18 | 29.2 / 0.16 | 29.6 / 0.19 |

ฉากทางโล่งและชั้นวางอันเดียวเหมือนเดิม ปัญหาก่อนจูนคือรถวนรอบชั้นวาง 2 อัน (เกาะชั้นวางผิดอันที่มุม) และเลือกข้างผิดตอนชนตรง ๆ ทำให้ใช้เวลา 2–3 เท่า และท้ายรถเฉี่ยวชั้นวางอีกฝั่ง แก้ด้วยข้อ 3, 1 และ 6 ของ[ข้อ 5.9](#59-โหมดเรียกรถ-summon) ตามลำดับ หลังจูน**ไม่แตะเลย ช้าสุด 58 s** ใกล้ชั้นวางสุด 0.14 m (ขอบรถ ไม่ใช่กลางรถ) ทางที่วิ่งจริงยาวประมาณ 2.5 เท่าของเส้นตรงในฉากชั้นวาง 2 อัน ซึ่งเป็นธรรมดาของ Bug algorithm ที่ไม่รู้แผนที่

<p align="center"><img src="media/summon_behind_shelf.png" width="620" alt="Summon behind one shelf"></p>

*รูป: ฉาก `behind_shelf` (wheel odom) ผู้ใช้อยู่อีกฝั่งของชั้นวาง A รถเลือกอ้อมปลายที่ใกล้ทิศผู้ใช้กว่า เลียบขอบ แล้วออกจากขอบทันทีที่ทางไปผู้ใช้โล่ง*

**ข้อจำกัดที่รู้แล้ว**
- ผู้ใช้ไกลเกิน 10 m (ระยะ UWB) สั่ง SUMMON ไม่ได้ ถูกปฏิเสธเพราะไม่ได้ยิน UWB
- ปลายชั้นวางที่มองตรง ๆ มีขนาดเท่าคน รถจึงรอ 4 s ก่อนอ้อม
- ยังไม่ได้ทดสอบทางเดินแบบเขาวงกต Bug algorithm ถึงเป้าแน่ แต่ทางอาจยาวมาก
- ผู้ใช้เดินไปมาระหว่างที่รถมา: เป้าขยับ ทฤษฎี Bug ไม่ครอบคลุม (ใช้ได้ในทางปฏิบัติเพราะเป้าอัปเดตทุก 50 ms แต่ยังไม่ได้ทดสอบเป็นระบบ)

### 6.13 วางรถและผู้ใช้ที่จุดเริ่มอื่น

ตำแหน่ง spawn ปรับได้ด้วย `cart_x/cart_y/cart_yaw` และ `person_x/person_y/person_yaw` ระบบใช้ได้จากทุกจุด เพราะ
- frame `odom` เริ่มที่จุดที่รถเกิดเสมอ (0, 0, 0) controller ไม่เคยใช้พิกัด world
- UWB วัดผู้ใช้**เทียบกับรถ** (anchor อยู่บนรถ) จึงไม่ขึ้นกับว่ารถอยู่ตรงไหนของร้าน
- LiDAR ก็วัดเทียบรถ ส่วนตัวจำลอง (`uwb_simulator_node`, `random_person_node`) ใช้ ground truth ของ Gazebo ไม่ใช่ตำแหน่ง spawn

ทดสอบ follow mode: รถที่ (−5, −0.8) หัน 0.6 rad, ผู้ใช้ที่ (−3, 0), `localization:=ekf`, ฉาก `uturn` → ตามทัน ใกล้ชั้นวางสุด 0.43 m หยุดห่าง 1.18 m ใน 46.6 s SUMMON ทดสอบจากหลายจุดเริ่มอยู่แล้วในข้อ 6.12

ที่ยัง hard-code ตำแหน่ง spawn ไว้มีแค่สคริปต์ทดลอง `measure_slip.py`, `mpc_offline.py` และค่าสำรอง `PERSON_SPAWN` ใน `uwb_simulator_node` (ใช้เฉพาะตอนไม่มี ground truth ซึ่งใน sim มีเสมอ)

---

## 7. System Architecture

<p align="center"><a href="Presentation/Smart_Cart_Architecture_A4.pdf"><img src="media/architecture.png" width="900" alt="ROS 2 System Architecture"></a></p>

*รูป: node ทั้งหมดของระบบ กล่องเส้นทึบคือ node ที่เขียนเอง กล่องเส้นประคือ node สำเร็จรูปหรือใช้ทดสอบ กล่องพื้นเทาคือ node ที่มีเฉพาะใน sim แถบล่างคือ Gazebo กับ `ros_gz_bridge` เส้นเขียวคือ topic วิ่งจากผู้ส่ง (จุด) ไปผู้รับ (หัวลูกศร) เส้นประสีน้ำเงินคือ service จาก client ไป server กล่อง follow node คือ follower ตัวที่ launch เลือก (`breadcrumb`, `lqr` หรือ `mpc` มี topic ชุดเดียวกัน) กล่องเหลืองบอกว่าแต่ละโหมดใครเป็นคนส่งคำสั่งให้รถ กล่อง `summon_node` ทำงานเฉพาะโหมด SUMMON และกล่อง `sensor_covariance_node → ekf_filter_node` เปิดเฉพาะ `localization:=ekf`*

ผังนี้สร้างจากรายการ publisher/subscriber ในโค้ด ([PDF ขนาด A4](../Presentation/Smart_Cart_Architecture_A4.pdf), เปิดแก้ใน [ROS2 Diagrammer](https://pboon09.github.io/ros2_diagrammer/) ได้ด้วยไฟล์ [`architecture.rosdiag.json`](architecture/architecture.rosdiag.json)) เส้นเขียวคือ topic เส้นประน้ำเงินคือ service

**topic, service, action ใช้ตรงไหน**
- **topic:** ข้อมูลที่ไหลต่อเนื่อง ได้แก่ UWB 20 Hz, LiDAR 10 Hz, คำสั่งความเร็ว 20 Hz, pose และสถานะโหมด
- **service:** การเปลี่ยนโหมด เป็นคำสั่งสั้น ๆ ที่ผู้สั่งควรรู้ทันทีว่าสำเร็จไหม (service เดียว `/nav/set_mode` type `SetMode` ที่เขียนเอง รับชื่อโหมดและตอบโหมดปัจจุบันกลับมา) เดิมใช้ topic `/nav/mode_cmd` ซึ่งถ้าส่งก่อน node จะเจอกัน คำสั่งจะหายไปเงียบ ๆ และไม่รู้ว่าถูกปฏิเสธหรือเปล่า
- **action:** ไม่มี action ใช้กับงานที่ใช้เวลาและมีจุดจบ เช่น "ไปที่ชั้นวาง A" ระบบนี้ไม่มีแผนที่และ navigation จึงไม่มีงานแบบนั้น การตามผู้ใช้ทำไปเรื่อย ๆ ไม่มีจุดจบ

### Packages

| Package | Build type | เนื้อหา |
|---|---|---|
| `smart_cart_interfaces` | ament_cmake (rosidl) | interface ของระบบ: `UwbRanges.msg` (header + ระยะ 4 ค่า), `NavStatus.msg` (โหมด, เห็นผู้ใช้ไหม, ตำแหน่งรถ, ระยะที่วิ่งไป), `SetMode.srv` (ขอเปลี่ยนโหมด) |
| `smart_cart_description` | ament_cmake | URDF/Xacro ของรถ: diff drive (gz หรือ ros2_control), LiDAR, ultrasonic 2 ตัว และ plugin ground truth |
| `smart_cart_gazebo` | ament_cmake | World ซูเปอร์มาร์เก็ต, model ของผู้ใช้และคนเดินสุ่ม, config ของ bridge, ros2_control และ RViz |
| `smart_cart_navigation` | ament_python | `navigation_node`, `uwb_simulator_node`, `sensor_covariance_node`, Kalman filter และตำแหน่ง anchor ที่ใช้ร่วมกัน (`person_filter.py`), กล่องชั้นวางจาก world (`world_boxes.py`) |
| `smart_cart_behaviour` | ament_python | `follow_me_breadcrumb_node`, `follow_me_lqr_node` (+ `lqr_steering.py`), `follow_me_mpc_node` (+ `mpc_tracker.py`), `follow_me_node`, `summon_node`, `obstacle_stop_node`, node teleop, คนเดินสุ่ม, launch file หลัก, `config/follower.yaml` และ unit test |

### Nodes

| Node | หน้าที่ |
|---|---|
| `navigation_node` | state machine ของโหมด (IDLE/FOLLOW/STOP/MANUAL/SUMMON), ส่งความเร็ว 0 ตอน IDLE/STOP, watchdog ของ UWB |
| `uwb_simulator_node` | จำลองระยะ UWB ตาม [ข้อ 4.5](#45-model-ของการวัด-uwb) และแสดง marker ใน RViz |
| `follow_me_breadcrumb_node` | trilateration, Kalman filter, ตามรอยทาง และหลบสิ่งกีดขวาง ([ข้อ 5.1–5.3](#5-controller)) ค่าเริ่มต้นของ launch |
| `follow_me_lqr_node` | เหมือน `follow_me_breadcrumb_node` แต่เลี้ยวด้วย LQR ([ข้อ 5.8](#58-lqr-ตรวจ-gain-ของ-p-control)) ใช้ทดลอง เปิดแทนเมื่อ `follower:=lqr` |
| `follow_me_mpc_node` | เหมือน `follow_me_breadcrumb_node` แต่ตามรอยทางด้วย MPC ([ข้อ 5.7](#57-mpc-ตามรอยทาง-followermpc)) เปิดแทนเมื่อ `follower:=mpc` |
| `follow_me_node` | controller แบบวิ่งตรงเข้าหาผู้ใช้ ([ข้อ 5.6](#56-แบบเดิม-วิ่งตรงเข้าหาผู้ใช้-followerdirect)) เปิดแทนเมื่อ `follower:=direct` |
| `obstacle_stop_node` | safety layer ก่อนถึงล้อ ([ข้อ 5.4](#54-safety-layer-obstacle_stop_node)) |
| `summon_node` | โหมด SUMMON: วิ่งไปหาผู้ใช้ อ้อมชั้นวางด้วย Bug algorithm ([ข้อ 5.9](#59-โหมดเรียกรถ-summon)) เปิดตลอด ทำงานเฉพาะตอนอยู่ในโหมด SUMMON |
| `sensor_covariance_node` | ใส่ covariance และ lever arm ให้ wheel odom กับ IMU ก่อนเข้า EKF (เฉพาะ `localization:=ekf`, [ข้อ 4.6](#46-imu--ekf-localizationekf)) |
| `ekf_filter_node` | EKF ของ `robot_localization` รวม wheel odom กับ gyro แล้วส่ง TF `odom → base_link` (เฉพาะ `localization:=ekf`) |
| `teleop_person_node` | คีย์บอร์ดบังคับผู้ใช้ และปุ่มรีโมต 1/2/3/4 |
| `random_person_node` ×3 | คนเดินสุ่ม หลบผนัง ชั้นวาง รถ ผู้ใช้ และกันเอง |
| `cart_teleop_node` | ขับรถเองในโหมด MANUAL ผ่าน safety ไม่ได้เปิดใน launch |

### Services

| Service | Type | Client → Server |
|---|---|---|
| `/nav/set_mode` | `smart_cart_interfaces/srv/SetMode` | teleop_person_node (ปุ่ม 1, 2, 3, 4 = STOP, FOLLOW, IDLE, SUMMON) → navigation_node |
| `/nav/set_mode` | `smart_cart_interfaces/srv/SetMode` | summon_node (IDLE เมื่อถึงผู้ใช้หรือไปไม่ได้) → navigation_node |
| `/nav/set_mode` | `smart_cart_interfaces/srv/SetMode` | cart_teleop_node (MANUAL ตอนเริ่ม, IDLE ตอนออก) → navigation_node |

`SetMode.srv`: request `string mode` · response `bool success`, `string message`, `string current_mode`

### Topics

| Topic | Type | ผู้ส่ง → ผู้รับ |
|---|---|---|
| `/nav/current_mode` | `std_msgs/msg/String` | navigation_node → follow node (ใช้เป็น heartbeat ด้วย) |
| `/nav/status` | `smart_cart_interfaces/msg/NavStatus` | navigation_node → ผู้ใช้ |
| `/uwb/distances` | `smart_cart_interfaces/msg/UwbRanges` | uwb_simulator_node → follow node, navigation_node |
| `/uwb/markers` | `visualization_msgs/msg/MarkerArray` | uwb_simulator_node → RViz |
| `/uwb/distance`, `/uwb/angle` | `std_msgs/msg/Float32` | uwb_simulator_node → ไว้ debug ไม่มีผู้รับ |
| `/uwb/sim_dropout` | `std_msgs/msg/Float32` | ผู้ทดสอบ (`ros2 topic pub`, `compare_followers.py --dropout`) → uwb_simulator_node: ปิด tag ตามจำนวนวินาที |
| `/cmd_vel_raw` | `geometry_msgs/msg/Twist` | follow node, cart_teleop_node, navigation_node → obstacle_stop_node |
| `/follow/breadcrumbs` | `visualization_msgs/msg/Marker` | follow node แบบ breadcrumb/lqr/mpc → RViz |
| `/cmd_vel` | `geometry_msgs/msg/Twist` | obstacle_stop_node → Gazebo (DiffDrive ของรถ) |
| `/diff_drive_controller/cmd_vel` | `geometry_msgs/msg/TwistStamped` | obstacle_stop_node → diff_drive_controller (แทน `/cmd_vel` เมื่อ `drive:=ros2_control`) |
| `/scan` | `sensor_msgs/msg/LaserScan` | Gazebo → follow node, obstacle_stop_node |
| `/ultrasonic/left`, `/ultrasonic/right` | `sensor_msgs/msg/LaserScan` | Gazebo → obstacle_stop_node (ด้านหน้า, แบบ `basket`) |
| `/ultrasonic/rear_left`, `/ultrasonic/rear_right` | `sensor_msgs/msg/LaserScan` | Gazebo → obstacle_stop_node (ด้านหลัง, แบบ `bumper`) |
| `/odom` | `nav_msgs/msg/Odometry` | Gazebo หรือ diff_drive_controller → navigation_node, uwb_simulator_node, sensor_covariance_node (`localization:=ekf`) |
| `/smart_cart/ground_truth`, `/person/ground_truth` | `nav_msgs/msg/Odometry` | Gazebo → uwb_simulator_node, random_person_node |
| `/person/cmd_vel` | `geometry_msgs/msg/Twist` | teleop_person_node → Gazebo |
| `/remote/button`, `/remote/button_int` | `std_msgs/msg/String`, `Int32` | teleop_person_node → ไม่มีผู้รับ (โหมดเปลี่ยนผ่าน service) |
| `/person/odom` | `nav_msgs/msg/Odometry` | Gazebo → teleop_person_node, uwb_simulator_node |
| `/random_person{,_2,_3}/cmd_vel`, `/…/ground_truth` | `Twist`, `Odometry` | random_person_node ↔ Gazebo |
| `/summon/state` | `std_msgs/msg/String` | summon_node → ผู้ใช้, `summon_test.py` (GO, WAIT, WALL_LEFT, WALL_RIGHT, DONE, FAILED) |
| `/imu` | `sensor_msgs/msg/Imu` | Gazebo → sensor_covariance_node |
| `/odom/wheel`, `/imu/data` | `nav_msgs/msg/Odometry`, `sensor_msgs/msg/Imu` | sensor_covariance_node → ekf_filter_node (`localization:=ekf`) |
| `/odometry/filtered` | `nav_msgs/msg/Odometry` | ekf_filter_node → ไว้ดูและวัดผล (`measure_odom_drift.py`) |
| `/clock` | `rosgraph_msgs/msg/Clock` | Gazebo → node ที่ใช้ `use_sim_time` |
| `/tf`, `/joint_states` | `tf2_msgs/msg/TFMessage`, `sensor_msgs/msg/JointState` | Gazebo (หรือ ros2_control) → robot_state_publisher, follow node (TF), RViz |

### TF และ parameter

| TF | ใครส่ง | ใครใช้ |
|---|---|---|
| `odom → base_link` | `DiffDrive` ผ่าน bridge หรือ `diff_drive_controller` หรือ `ekf_filter_node` ถ้า `localization:=ekf` (ตอนนั้น `DiffDrive` ส่งไป `/wheel_tf` แทน) | follow node, summon_node: ตำแหน่งรถสำหรับรอยทาง, Kalman ในพิกัด odom, ประวัติ LiDAR |
| `base_link → lidar_link`, ล้อ, anchor | `robot_state_publisher` จาก URDF | follow node: ตำแหน่ง LiDAR บนรถ, RViz |

| Node | Parameter หลัก | ที่มา |
|---|---|---|
| follow node (breadcrumb/lqr/mpc) | ระยะตาม, ความเร็วสูงสุด, gain, ระยะชะลอ/หยุด, `person_filter`, weight ของ LQR และ MPC | [`config/follower.yaml`](../packages/smart_cart_behaviour/config/follower.yaml) |
| `navigation_node` | `mode`, `target_timeout` | launch |
| `obstacle_stop_node` | `stamped_output`, `lidar_x`, `rear_sensors` | launch (ตาม `drive` และ `sensor_layout`) |
| `uwb_simulator_node` | `nlos_bias_m`, `nlos_noise_m`, `world_file` | launch (`nlos:=`) |
| `summon_node` | `arrive_dist`, `summon_speed`, `wall_gap`, `wall_trigger`, `leave_margin`, `person_wait`, `max_time` ฯลฯ | ค่าเริ่มต้นใน `SUMMON_TUNING` |
| `ekf_filter_node` | ตัวแปรที่รวม, process noise, 30 Hz, `two_d_mode` | [`config/ekf.yaml`](../packages/smart_cart_gazebo/config/ekf.yaml) |

### Frames และการหาตำแหน่งของรถ

![TF tree และตำแหน่งของ frame](media/tf_frames.png)

*รูป: (A) TF tree และ node ที่ส่งแต่ละเส้น `world` เป็นเส้นประเพราะไม่ได้อยู่ใน TF ที่ controller ใช้ (B) มองจากด้านบน `odom` มี origin ที่จุดที่รถเกิด `base_link` ขยับไปกับรถ ตำแหน่งผู้ใช้ `z` วัดในพิกัดรถด้วย UWB แล้วแปลงเข้า `odom` ด้วย pose ของรถ*

| Frame | ชนิด | origin | ใครส่ง | ใช้ทำอะไร |
|---|---|---|---|---|
| `world` | global ของ Gazebo | กลางฉาก supermarket | Gazebo (`OdometryPublisher` → `/<model>/ground_truth`) | ground truth เท่านั้น: `uwb_simulator_node`, `random_person` และสคริปต์วัดผล controller ไม่ได้ใช้ |
| `map` | — | ไม่มีในโปรเจกต์นี้ | (ปกติมาจาก AMCL หรือ SLAM) | ไม่ได้ทำ เพราะงานคือตามคน ไม่ต้องไปจุดหมายในร้าน |
| `odom` | world-fixed แต่ drift ได้ | จุดที่รถเกิด (ค่าเริ่มต้น world (−8, 0), ปรับได้ด้วย `cart_x`, `cart_y`, `cart_yaw`) | parent ของ `odom → base_link` | รอยทาง (breadcrumb), Kalman ของตำแหน่งผู้ใช้, ประวัติ LiDAR |
| `base_link` | local (body frame) +x หน้ารถ, +y ซ้าย (REP-103) | กลางตัวรถ | `DiffDrive` ผ่าน bridge หรือ `diff_drive_controller` | ตำแหน่งผู้ใช้จาก UWB, คำสั่ง (v, ω), corridor ของ LiDAR |
| `lidar_link`, ultrasonic, anchor, ล้อ | sensor frame | ตามที่ติดใน URDF | `robot_state_publisher` | `header.frame_id` ของข้อมูลแต่ละ sensor |

ค่าเริ่มต้น (`localization:=wheel`) รถรู้ตำแหน่งตัวเองจาก wheel odometry อย่างเดียว (dead reckoning): นับรอบล้อขับ ได้ `v = r(ω_R + ω_L)/2`, `ω = r(ω_R − ω_L)/b` แล้ว integrate `x += v cos ψ Δt`, `y += v sin ψ Δt`, `ψ += ω Δt` เริ่มจาก (0, 0, 0) ตอนเกิด ส่งออกเป็น `/odom` และ TF `odom → base_link` (ถ้า `localization:=ekf` TF เส้นนี้มาจาก `ekf_filter_node` แทน) follow node อ่านด้วย `lookup_transform('odom', 'base_link', t)` ได้ `c, ψ` แล้วแปลงตำแหน่งผู้ใช้ `z_odom = c + R(ψ)·z` (ข้อ 5.1) ถ้า TF เก่ากว่า 0.5 s รถหยุด

ไม่มี `map` และไม่มีอะไรแก้ drift ของ odom แต่ไม่ทำให้ตามผิด เพราะ UWB วัดผู้ใช้ใหม่ในพิกัดรถทุก 50 ms และรอยทางเก็บอยู่ใน `odom` เดียวกับผู้ใช้ error ของ odom จึงหักล้างกัน LiDAR กับ ultrasonic ก็วัดเทียบตัวรถอยู่แล้ว กรณีที่ยังกระทบคือล้อลื่นระหว่างที่กำลังตาม ทำให้รอยทางช่วงนั้นบิด (ปัญหาข้อ 4) IMU + EKF (`robot_localization`) มีให้ลองแล้ว (`localization:=ekf`, [ข้อ 4.6](#46-imu--ekf-localizationekf)) ลด drift ของมุมได้เกือบหมด แต่ยังเป็นการวัดแบบสัมพัทธ์ ถ้าต้องรู้ตำแหน่งในร้านจริงยังต้องมี map + AMCL ซึ่งยังไม่ได้ทำ

### หลักการ ROS 2 ที่ใช้และเหตุผล

| หลักการ | ใช้ตรงไหน | ทำไม |
|---|---|---|
| Node = 1 หน้าที่ | follow node (estimation + control), `obstacle_stop_node` (safety), `navigation_node` (โหมด), `uwb_simulator_node` (จำลอง sensor) | ทดสอบแยกได้ เปลี่ยน follower ได้โดยไม่แตะ safety ถ้า node หนึ่งล่ม อีกตัวยังหยุดรถได้ |
| Topic (pub/sub) | UWB 20 Hz, `/scan` 10 Hz, `/cmd_vel` 20 Hz, mode, pose | ผู้ส่งไม่ต้องรอผู้รับ เหมาะกับ stream ที่ค่าใหม่ทับค่าเก่า |
| Service | `/nav/set_mode` (`SetMode.srv`) | การเปลี่ยนโหมดต้องรู้ทันทีว่าสำเร็จไหม และปฏิเสธได้ (FOLLOW ตอนไม่มี UWB) เดิมใช้ topic ซึ่งหายเงียบถ้าส่งก่อน discovery เสร็จ |
| Action | ไม่ใช้ | action เหมาะกับงานยาวที่มีจุดจบ เช่น "ไปชั้นวาง A" การตามคนไม่มีจุดจบ |
| Custom interface (`rosidl`) | `UwbRanges.msg`, `NavStatus.msg`, `SetMode.srv` | มี `header.stamp` ให้กรอง Kalman ครั้งเดียวต่อค่าใหม่ และมี field ชัดเจน ไม่ต้อง parse String |
| DDS และ discovery | ทุก node | ROS 2 ไม่มี master แบบ `roscore` node หากันเจอเองผ่าน DDS จึงไม่มีจุดล่มจุดเดียว แต่ข้อความที่ส่งก่อน discovery เสร็จหายได้ (เหตุผลที่โหมดใช้ service) |
| QoS | ทุก topic ใช้ค่า default: reliable, keep last, depth 10 | ในเครื่องเดียวกันที่ 10–20 Hz ไม่มีปัญหาแบนด์วิดท์ และโค้ดดู `header.stamp` ใช้แค่ค่าล่าสุด ถ้าทำรถจริงผ่าน WiFi ควรใช้ `qos_profile_sensor_data` (best_effort) กับ sensor ระวังว่า publisher best_effort กับ subscriber reliable ต่อกันไม่ได้ |
| Executor, callback, timer | ทุก node ใช้ `rclpy.spin()` (single-threaded executor) · callback ของ `/uwb/distances` ทำ trilateration + Kalman · control loop อยู่ใน `create_timer(0.05, ...)` | คำสั่งออกด้วยจังหวะคงที่ 20 Hz ไม่ขึ้นกับว่า sensor มาเร็วหรือช้า callback ทำทีละตัวจึงไม่มี race condition ไม่ต้องใช้ lock |
| use_sim_time / `/clock` | ทุก node | Gazebo ช้ากว่าเวลาจริงได้ timeout จะไม่เพี้ยน |
| Package + build type | interfaces/description/gazebo = `ament_cmake`, navigation/behaviour = `ament_python` | msg ต้อง build ด้วย CMake ส่วน logic เขียน Python |
| Launch file | `start_all.launch.py` + argument `follower`, `drive`, `localization`, `sensor_layout`, `nlos`, `gui`, ตำแหน่ง spawn | คำสั่งเดียวเปิดทั้งระบบ สลับ controller หรือ hardware layer ได้โดยไม่แก้โค้ด |
| Parameter (YAML) | `config/follower.yaml`, ปรับตอนรันด้วย `ros2 param set` | จูน gain โดยไม่ต้อง build ใหม่ wildcard `/**` ให้ follower ทุกตัวอ่านไฟล์เดียว |
| URDF/xacro + TF2 | `robot_state_publisher`, `odom → base_link`, `base_link → lidar_link` | geometry อยู่ที่เดียว ใช้ทั้ง Gazebo, TF และ RViz ย้าย sensor แล้วโค้ดยังถูก |
| ros_gz_bridge | `/scan`, `/odom`, `/clock`, ground truth | Gazebo Harmonic ไม่ได้พูด ROS โดยตรง |
| ros2_control | `gz_ros2_control` → `controller_manager` → `diff_drive_controller` | แยก controller ออกจาก hardware interface สลับไปบอร์ดจริงได้โดยเปลี่ยนแค่ hardware plugin |
| Heartbeat / watchdog | `/nav/current_mode` ทุก 0.5 s (ขาด 1.5 s follower หยุด), UWB หาย 1 s หยุด / 5 s IDLE, LiDAR เงียบ 0.5 s หยุดนิ่ง | node ล่มหรือ sensor เงียบต้องไม่ทำให้รถค้างคำสั่งเดิม |
| Layered command | `/cmd_vel_raw` → `obstacle_stop_node` → `/cmd_vel` | ชั้นสุดท้ายลดความเร็วได้อย่างเดียว กันบั๊กใน controller |

---

## 8. สิ่งที่ปรับปรุงจากโค้ดตั้งต้น

| ไฟล์ | ปัญหาเดิม | สิ่งที่แก้ |
|---|---|---|
| `obstacle_stop_node.py` | LiDAR กับ ultrasonic เขียนค่าทับกัน ultrasonic ที่เห็นทางโล่งจึงลบการสั่งหยุดของ LiDAR ได้ และถ้าเซนเซอร์หยุดส่งจะใช้ค่าเก่าค้างไว้ | เก็บค่าแยกตามเซนเซอร์ ใช้ค่าที่ใกล้ที่สุด LiDAR เงียบเกิน 0.5 s ให้หยุดรถ |
| `follow_me_node.py` | ผู้ใช้อยู่ด้านข้างหรือด้านหลัง รถยังวิ่งไปข้างหน้า | คูณ v ด้วย `max(0, cos θ)` |
| `follow_me_node.py` | LiDAR ยิงโดนตัวรถเอง ช่วงด้านข้างจึงอ่านได้ประมาณ 0.20 m ตลอด ทิศที่หลบเลยแทบเป็นการสุ่ม (ในการทดสอบรถหลบเข้าหาชั้นวางแล้วค้าง) | ตัดจุดที่อยู่ในกรอบตัวรถออกก่อนหาค่าต่ำสุด |
| `follow_me_node.py` | ตอนหยุดแล้วหมุนจะเช็คว่าโล่งแค่ทุก 1 s ที่ 1.2 rad/s รถหมุนไปประมาณ 69° ต่อวินาที จึงหมุนเลยช่องโล่งแคบ ๆ ไป | เช็คทุกรอบหลังหมุนครบ 0.3 s |
| `navigation_node.py` | โหมดใหม่ถูกส่งตาม timer 2 Hz เท่านั้น กด STOP แล้วรถยังวิ่งต่อได้ถึง 0.5 s | ส่งโหมดออกทันทีที่เปลี่ยน |
| `navigation_node.py` | ใช้ LiDAR ตัดสินว่าเห็นผู้ใช้ ชั้นวางก็ถูกนับ watchdog จึงไม่เคยทำงาน | ใช้สัญญาณ UWB อย่างเดียว |
| `uwb_simulator_node.py` | ระยะ UWB คำนวณจาก wheel odometry จึงเพี้ยนเมื่อล้อลื่นหรือชน | ใช้ pose จริงจาก Gazebo (plugin `OdometryPublisher`) เพิ่มระยะสูงสุด 10 m |
| `smart_cart.urdf.xacro` | แรงเสียดทานล้อ μ1 ≠ μ2 โดยไม่บอกทิศ รถเลี้ยวตอนวิ่งไม่ได้ หมุนอยู่กับที่ได้แค่ 55 % ของที่สั่ง odom คลาด 4.5 m ใน 17 s (ข้อ 4.2) | ล้อขับ μ = 1.0 ล้อหลัง μ = 0.02 เท่ากันทุกทิศ |
| controller | วิ่งตรงเข้าหาผู้ใช้ ตอนผู้ใช้เลี้ยวอ้อมหัวชั้นวาง รถตัดมุมเข้าชั้นวาง | เขียน `follow_me_breadcrumb_node` ใหม่ ตามรอยทางผู้ใช้ ชะลอตาม curvature และระยะเบรก ชะลอเมื่อมีคนข้างหน้า หยุดรอก่อนหมุนหลบ (ข้อ 5.2–5.3) และใช้เป็นค่าเริ่มต้น |
| `random_person_node.py` | คิดตำแหน่งตัวเองและคนอื่นจาก odom บวกตำแหน่งเกิดในตาราง แต่ตารางไม่ตรงกับ launch (ตารางบอกรถอยู่ที่ (0, 0) จริงอยู่ที่ (−8, 0)) จึงหลบผิดที่ และวัดระยะถึงกลางรถโดยไม่ดูทิศ พอเข้าใกล้แล้วจะยืนหมุนอยู่ข้างรถ | ใช้ ground truth ของทุกคน หลบคนเดินสุ่มด้วยกันเอง วัดระยะถึงขอบรถ และนับว่าถูกบังเฉพาะตอนเดินเข้าหา |
| การสั่งโหมด | ปุ่มรีโมตส่งผ่าน topic `/nav/mode_cmd` ส่งครั้งแรกก่อน node เจอกันแล้วหายเงียบ และไม่มีทางรู้ว่าสำเร็จไหม | เปลี่ยนเป็น service `/nav/set_<mode>` (`std_srvs/srv/Trigger`) ตอบว่าสำเร็จหรือไม่ และปฏิเสธ FOLLOW ถ้าไม่ได้ยิน UWB |
| `cart_teleop_node.py` | ส่ง `/cmd_vel` ตรง ไม่ผ่าน safety และชนกับคำสั่งของโหมดอื่น | ส่ง `/cmd_vel_raw` ผ่าน safety ซ้ำทุก 0.1 s ระหว่างอยู่ในโหมด MANUAL ปุ่ม STOP จากรีโมตยังหยุดรถได้ |
| `obstacle_stop_node.py` | ตรวจระยะเฉพาะตอนมีคำสั่งเข้ามา กดเดินหน้าครั้งเดียวรถจะวิ่งชนผู้ใช้ (เจอตอนอัดวิดีโอ) และเมื่อใกล้ของกว่า 0.4 m ถอยหลังก็ไม่ได้ | ตรวจคำสั่งล่าสุดซ้ำทุก 0.05 s หยุดเมื่อไม่มีคำสั่งใหม่เกิน 1 s และให้ถอยหลังได้เสมอ |
| `person_tf_corrector_node.py` | node แก้ TF ของผู้ใช้ ไม่ได้เปิดใน launch | ลบออก ใช้ ground truth แทน |
| `ros_gz_bridge.yaml` | ไม่มี `/clock` node ที่ตั้ง `use_sim_time` จึงไม่มีนาฬิกา | เพิ่ม `/clock` และ topic ground truth ของทุก model |
| `start_all.launch.py` | เปิดได้แต่แบบมีหน้าต่าง | เพิ่ม argument `gui`, `follower`, `random_people` |
| การทดสอบ | ไม่มี | unit test 25 ข้อ ([`test_follow_logic.py`](../packages/smart_cart_behaviour/test/test_follow_logic.py)) และสคริปต์ทดสอบใน sim ที่วัดจาก ground truth (ข้อ 6) |
| `package.xml` | ขาด dependency | เพิ่มให้ครบ |
| ทั้ง repository | มี `__pycache__`, ไฟล์ `* copy.*`, `follow_me_node-1.py` ค้างอยู่ ตำแหน่ง anchor ประกาศซ้ำ 2 ที่ | ลบไฟล์ที่ไม่ใช้ ย้ายตำแหน่ง anchor ไปไว้ที่เดียว |
| เอกสาร | — | README, วิดีโอ, รูปขนาด และผัง architecture ทำใหม่ทั้งหมดจากโค้ดปัจจุบัน |

**รอบปรับปรุงตาม syllabus FRA502** (เทียบกับ CLO ของวิชา แล้วเติมส่วนที่ยังขาด และแก้จุดที่เจอตอน review โค้ด)

| ส่วน | ปัญหาเดิม | สิ่งที่แก้ |
|---|---|---|
| LQR และวิดีโอ | LQR ใช้แค่อธิบายว่าทำไมไม่ใช้ และไม่มีวิดีโอของ controller อื่น | ใช้ LQR ตรวจ gain ของ P (ข้อ 5.8) เพิ่ม `follow_me_lqr_node` แล้วรันใน Gazebo เทียบกัน และอัดวิดีโอเทียบ P, LQR, MPC ในฉากเดียวกัน (`demo_controllers.mp4`) |
| controller (CLO 3) | มีแค่ P-control และเหตุผลที่ไม่ใช้ MPC ไม่ถูกนัก (รอยทางคือ reference ที่รู้อยู่แล้ว ไม่ต้องเดาว่าผู้ใช้จะไปไหน) | เพิ่ม `follow_me_mpc_node` + `mpc_tracker.py` (LTV-MPC, QP ด้วย OSQP, constraint ของล้อและ corridor จาก LiDAR) จูน offline แล้วเทียบใน Gazebo ([ข้อ 5.7](#57-mpc-ตามรอยทาง-followermpc), [6.8](#68-mpc-และ-lqr-เทียบกับ-p-control)) |
| interface (CLO 1) | UWB ส่งเป็น `Float32MultiArray` ไม่มีเวลา, สถานะเป็น String | package `smart_cart_interfaces`: `UwbRanges.msg`, `NavStatus.msg` |
| parameter (CLO 1) | ค่าจูนเป็นค่าคงที่ในโค้ด, `navigation_node` ประกาศ `follow_distance`, `max_speed` แต่ไม่ได้ใช้ | ค่าจูนของ follower เป็น ROS parameter ใน `config/follower.yaml` ลบ parameter ที่ไม่ได้ใช้ |
| TF2 (CLO 1) | follower แปลงพิกัดจาก `/odom` เอง และเขียนตำแหน่ง LiDAR ตายในโค้ด | อ่าน `odom → base_link` และ `base_link → lidar_link` ด้วย `tf2_ros` |
| ros2_control (CLO 2) | ใช้ plugin `DiffDrive` ของ Gazebo อย่างเดียว | เพิ่ม `drive:=ros2_control` (`gz_ros2_control` + `diff_drive_controller`) ผลเท่าของเดิม ([ข้อ 6.9](#69-ros2_control-driveros2_control)) |
| `obstacle_stop_node.py` | LiDAR เงียบแล้วเข้ากรณี emergency ซึ่งยังปล่อยให้หมุนและถอยได้ | หยุดนิ่งสนิทเมื่อไม่มี LiDAR |
| follower ทุกตัว (LQR และ MPC สืบทอดจาก breadcrumb) | ถ้า `navigation_node` ล่ม follower ค้าง FOLLOW ตลอด ปุ่ม STOP ใช้ไม่ได้ | ใช้ `/nav/current_mode` เป็น heartbeat ขาดเกิน 1.5 s หยุดรถ (ทดสอบ kill จริงใน sim) |
| follower ทุกตัว (LQR และ MPC สืบทอดจาก breadcrumb) | Kalman ถูกป้อนค่า UWB เดิมซ้ำเมื่อ 2 timer ไม่ตรงกัน, `KalmanCV` ใช้ dt คงที่ | กรองครั้งเดียวต่อค่าใหม่ (ดูจาก header stamp) ใช้ dt จริง |
| follower, safety | ใช้ `time.monotonic()` ทั้งที่ตั้ง `use_sim_time` ระยะรอและ timeout เพี้ยนเมื่อ Gazebo ช้ากว่าเวลาจริง | ใช้นาฬิกาของ node (sim time) |
| `follow_me_breadcrumb_node.py` | ค่าจากรอบ FOLLOW ก่อนค้างมาได้ (`_blocked_since`, `_next_avoid`, ประวัติ LiDAR), คำนวณจุด LiDAR ซ้ำ 3–4 ครั้งต่อรอบ | รีเซ็ตทุกค่าตอนเข้า FOLLOW, คำนวณจุด LiDAR ครั้งเดียวต่อรอบ |
| `uwb_simulator_node.py` | สัญญาณไม่เคยถูกบัง | เพิ่ม NLOS: ระยะยาวขึ้นเมื่อชั้นวางบัง (`nlos:=`) ([ข้อ 6.6](#66-สัญญาณ-uwb-ถูกชั้นวางบัง-nlos)) |
| การทดสอบ | ไม่มีฉากผู้ใช้เดินกลับหลัง, flake8 แจ้ง 584 จุด `colcon test` ไม่ผ่าน | ฉาก `walkback` และ `lowbox`, unit test 45 ข้อ + lint `colcon test` ผ่านหมด, สคริปต์จำลอง offline `mpc_offline.py` และ `scan_coverage.py` |
| ตำแหน่งเซนเซอร์ | LiDAR อยู่ในตะกร้า ถ้ามีสินค้าจะมองไม่เห็นข้างรถครึ่งหลังและด้านหลัง ultrasonic ด้านหน้าซ้ำกับ LiDAR และไม่มีเซนเซอร์ด้านหลัง | เพิ่ม `sensor_layout:=bumper` (LiDAR ที่กันชน, ultrasonic ด้านหลังคุมการถอย) และ `basket_load:=true` วัดมุมที่มองเห็นและทดสอบของเตี้ย ([ข้อ 4.1](#41-รถ-smart_carturdfxacro), [6.10](#610-ตำแหน่งเซนเซอร์)) |
| ชื่อไฟล์ | `uwb_filter_node.py` ไม่ใช่ node | เปลี่ยนเป็น `person_filter.py` |
| localization | ตำแหน่งรถมาจากการนับรอบล้ออย่างเดียว ล้อลื่นตอนหมุนแล้วมุมผิดตลอด | เพิ่ม IMU + EKF (`localization:=ekf`) error ตอนจบลดจาก 1.82 m / 46° เหลือ 0.02 m / 0.1° ([ข้อ 4.6](#46-imu--ekf-localizationekf), [6.11](#611-imu--ekf-เทียบกับ-wheel-odometry)) |
| โหมด | มีแค่ตามผู้ใช้ เรียกรถจากที่อื่นไม่ได้ | เพิ่มโหมด SUMMON (ปุ่ม 4) อ้อมชั้นวางด้วย Bug2 + TangentBug ไม่ต้องมีแผนที่ ถึงทุกฉาก 14/14 ([ข้อ 5.9](#59-โหมดเรียกรถ-summon), [6.12](#612-โหมดเรียกรถ-summon)) |
| การทดสอบ | ไม่มี unit test ของโหมดใหม่ | [`test_summon.py`](../packages/smart_cart_behaviour/test/test_summon.py) (เดินเลียบขอบ, เลือกข้าง, ท้ายรถ, โหมดถูกปฏิเสธเมื่อไม่มี UWB, covariance ของ wheel odom) รวม unit test ทั้งหมด 65 ข้อ `colcon test` ไม่มีข้อไหนล้ม (ข้าม 2 ข้อ) และสคริปต์ใน sim `summon_test.py`, `measure_odom_drift.py` |
| `start_all.launch.py` | ตำแหน่ง spawn ของรถและผู้ใช้เขียนตายในโค้ด | argument `cart_x/y/yaw`, `person_x/y/yaw` ([ข้อ 6.13](#613-วางรถและผู้ใช้ที่จุดเริ่มอื่น)) |

### ปัญหาที่ยังติดอยู่

| # | ปัญหา | เกิดเมื่อไร | ผลที่วัดได้ | สาเหตุ / สิ่งที่ลองแล้ว |
|---|---|---|---|---|
| 1 | สัญญาณ UWB หายตอนผู้ใช้เลี้ยวอ้อมชั้นวาง | หายนาน 4 s ตรงหัวมุม | ตามไม่ทัน 2/2 รอบ เฉียดชั้นวางเหลือ 0.09–0.11 m ไม่ชน ([ข้อ 6.4](#64-สัญญาณ-uwb-หาย)) | ช่วงที่ไม่มีสัญญาณไม่มีรอยทาง เส้นทางจึงต่อตรงตัดมุม ลองรีเซ็ต Kalman แล้วแย่ลง (0/4) จึงไม่ใช้ |
| 2 | ชั้นวางบางช่วงยังถูกนับเป็นคน | ทางเดินแคบ | รถชะลอสั้น ๆ 4–5 ครั้งต่อรอบในฉากมุมแคบ แต่ตามทัน 3/3 | ส่วนใหญ่มาจากเสา anchor และตะกร้าของรถบัง LiDAR จนเห็นชั้นวางเป็นช่วงสั้น แก้แล้วโดยไม่นับ object ที่ขอบถูกของที่ใกล้กว่าบัง (การนับผิดลดจาก 26 เหลือ 4–5 ครั้งต่อรอบ) ที่เหลือคือปลายชั้นวางสั้นจริง ซึ่งแยกจากคนยืนนิ่งไม่ได้ |
| 3 | ตำแหน่งผู้ใช้ตามหลังตอนเดิน | ผู้ใช้เดิน 0.6 m/s | ค่าที่กรองแล้วตามหลังประมาณ 0.2 m | Kalman เป็น random walk ลองแบบมีความเร็วใน state แล้ว (`person_filter:=cv`) ตามหลังเหลือ 0.08 m แต่รถเข้าใกล้ผู้ใช้มากขึ้น ยังไม่ใช้เป็นค่าเริ่มต้น ([ข้อ 5.1](#51-หาตำแหน่งผู้ใช้-trilateration--kalman-filter)) |
| 4 | รอยทางเพี้ยนถ้าล้อลื่น | รถชนหรือล้อลื่นมาก | wheel odom คลาด 1.8 m ใน 19 m (พื้นลื่น 3.8 m) | รอยทางเก็บในพิกัด odom ที่ได้จากการนับรอบล้อ `localization:=ekf` ลดเหลือ 0.02–0.37 m ([ข้อ 6.11](#611-imu--ekf-เทียบกับ-wheel-odometry)) แต่ยังไม่ใช่ค่าเริ่มต้น และโหมด `wheel` ยังไม่ได้ใส่ lever arm |
| 11 | SUMMON ใช้ได้ในระยะ UWB เท่านั้น | ผู้ใช้ไกลเกิน 10 m | ถูกปฏิเสธ | ไม่มีแผนที่ จึงไม่รู้ว่าผู้ใช้อยู่ไหนถ้าไม่ได้ยิน UWB |
| 12 | SUMMON รอหน้าปลายชั้นวาง | ชนปลายชั้นวางตรง ๆ | หยุด 4 s ก่อนอ้อม | ปลายชั้นวางที่มองตรง ๆ กว้าง 0.45 m เล็กพอจะถูกนับเป็นคน (ปัญหาเดียวกับข้อ 2) ยังไม่ได้ทดสอบทางเดินแบบเขาวงกตและผู้ใช้ที่เดินไปมาระหว่างรถมา |
| 5 | ไม่มีเซนเซอร์ด้านหลัง (แบบ `basket`) | ถอยหลังในโหมด MANUAL | — | safety ปล่อยให้ถอยเสมอ ผู้ขับต้องดูด้านหลังเอง แบบ `bumper` มี ultrasonic ด้านหลังแล้ว ถอยได้เฉพาะเมื่อโล่งเกิน 0.30 m |
| 6 | ผู้ใช้เดินกลับหลังผ่านรถ | ผู้ใช้เดินย้อนกลับผ่านข้างรถ | ทดสอบแล้ว ตามทัน 2/2 (breadcrumb, mpc) ขอบรถใกล้ผู้ใช้สุด 0.37–0.59 m ([ข้อ 6.7](#67-ผู้ใช้เดินกลับหลังผ่านรถ-walkback)) | รถหมุนกลับอยู่กับที่แล้วตาม ไม่ถอยหลัง ยังไม่ได้ลองกรณีผู้ใช้เดินชิดรถกว่า 0.5 m ถ้าจะให้ถอยได้ต้องมีเซนเซอร์ด้านหลังก่อน |
| 7 | LiDAR มีมุมบอด | ของอยู่ด้านข้างหรือด้านหลังรถ | ชั้นวางเคยถูกนับเป็นคน และคนเดินสุ่มเข้าใกล้ท้ายรถได้ 0.24–0.33 m ถ้ามีสินค้าในตะกร้า ข้างรถเห็นแค่ 29 % ท้ายรถ 0 % | anchor เสาตะกร้า และสินค้าอยู่ในระนาบเดียวกับ LiDAR ([ข้อ 4.1](#41-รถ-smart_carturdfxacro)) ย้ายไปกันชน (`bumper`) แก้ด้านหน้าและของเตี้ยได้ แต่ข้างรถเห็นแค่ 7 % ถ้าทำรถจริงต้องใช้ LiDAR 2 ตัวที่มุมรถ หรือเซนเซอร์ระยะใกล้รอบคัน |
| 8 | MPC ไม่สม่ำเสมอที่มุมแคบ | `follower:=mpc` ฉาก `tight` | แตะชั้นวาง 1 ใน 3 รอบ (P ไม่แตะ) | model เชิงเส้นใช้ไม่ได้เมื่อรอยทางหักแรง แก้แล้วบางส่วนด้วยการให้ P หันรถก่อน ([ข้อ 5.7](#57-mpc-ตามรอยทาง-followermpc)) ที่เหลือน่าจะมาจาก safety layer ลด ω โดยที่ MPC ไม่รู้ และจังหวะส่งต่อ P → MPC |
| 9 | ของบนรอยทาง | มีของมาวางทับทางที่ผู้ใช้เพิ่งเดินผ่าน (ฉาก `lowbox`) | ตามไม่ทันทั้ง 2 แบบ ([ข้อ 6.10](#610-ตำแหน่งเซนเซอร์)) | รอยทางผ่านจุดที่มีของพอดี carrot จึงดึงรถกลับเข้าหาของตลอด และของเล็กที่อยู่ข้างรถถูกนับเป็นคน (หยุด ไม่เลี้ยวหนี) LiDAR 2 มิติแยกกล่องเตี้ยกับคนยืนนิ่งไม่ได้ ลองให้ของเล็กที่ไม่ขยับเกิน 4 s นับเป็นสิ่งกีดขวางแล้ว รถเปลี่ยนจากค้างนิ่งเป็นวนหลบไปมาแต่ก็ยังผ่านไม่ได้ จึงไม่ใช้ ต้องมี local planner ที่วางทางอ้อมได้เอง |
| 10 | ค่าที่ไม่ valid ถูกอ่านว่าทางโล่ง | ของอยู่ใกล้ LiDAR กว่า 0.12 m (เช่น สินค้าในตะกร้า) | — (วิเคราะห์ ข้อ 4.1) | โค้ดตัดค่าที่ต่ำกว่าระยะต่ำสุดและ inf ทิ้งเหมือนกัน รถจริงจึงคิดว่าด้านหลังโล่งทั้งที่มองไม่เห็น ควรแยก "มองไม่เห็น" ออกจาก "โล่ง" |

### สิ่งที่ยังควรทำต่อ

- มีแผนที่ชั้นวางแล้วหาเส้นทางอ้อม (path planning) ช่วงที่สัญญาณหาย แก้ปัญหาข้อ 1
- เพิ่มความเร็วเข้าไปใน state ของ Kalman แก้ปัญหาข้อ 3 และทดสอบ `localization:=ekf` ให้ครบทุกฉากแล้วใช้เป็นค่าเริ่มต้น แก้ปัญหาข้อ 4
- SUMMON: ใช้แผนที่ชั้นวางวางเส้นทางแทน Bug algorithm เมื่อมี map แล้ว (ทางสั้นลง และเรียกจากไกลเกิน 10 m ได้)
- MPC: linearize รอบแผนรอบก่อนด้วยมุมจริง (SQP) แทนสมมติมุมเล็ก ให้ MPC รู้ factor ของ safety layer และทดสอบหลายรอบกว่านี้ แก้ปัญหาข้อ 8
- launch ใช้เวลาหน่วงคงที่ ถ้าเครื่องช้าอาจ spawn ไม่ทัน
- ส่วน hardware (micro-ROS บน STM32 เช่น ปุ่มรีโมตจริงที่เรียก `/nav/set_mode`) ยังไม่ได้ทำ

---

## 9. เหตุผลของการออกแบบ (FAQ)

รวมคำถาม "ทำไม" ที่พบบ่อยไว้ที่เดียว รายละเอียดอยู่ในข้อที่อ้างถึง

| คำถาม | คำตอบ |
|---|---|
| ทำไมตามรอยทาง ไม่วิ่งตรงเข้าหาผู้ใช้ | ทางที่ผู้ใช้เดินผ่านได้ รถที่ตามห่าง 1–2 m ก็ผ่านได้ วิ่งตรงจะตัดมุมชนหัวชั้นวาง (ฉาก `tight` ข้อ 6.1) |
| ทำไมไม่ทำ path planning / ไม่ใช้ Nav2 / ไม่ทำ SLAM | งานคือตามคน ไม่ใช่ไปจุดหมาย เป้าหมายขยับตลอดไม่มีจุดจบ จึงไม่เข้ากับ planner แบบ goal ของ Nav2 รอยทางของผู้ใช้คือ path ที่พิสูจน์แล้วว่าผ่านได้ ร้านเปลี่ยนตลอดทำให้แผนที่ตายตัวล้าสมัยเร็ว ส่วนสิ่งที่ไม่อยู่บนรอยทางจัดการด้วย LiDAR แบบ reactive ข้อจำกัดคือช่วงที่ UWB หายนานหรือมีของวางทับรอยทาง ซึ่งต้องมี local planner (ปัญหาข้อ 1 และ 9) |
| ทำไมใช้ UWB หาผู้ใช้ ไม่ใช้กล้องหรือ LiDAR | tag ผูกกับผู้ใช้คนเดียว จึงรู้ตัวตนเสมอ กล้องหรือ LiDAR ต้องทำ person re-identification ซึ่งพลาดง่ายเมื่อมีคนหลายคน UWB วัดระยะแม่น ไม่ขึ้นกับแสง และคำนวณเบา |
| ทำไมใช้ anchor 4 ตัวที่มุมรถ | 2D มีตัวแปร 2 ตัว ลบสมการได้ 3 สมการ (over-determined) least squares จึงทนต่อ noise และ baseline กว้างทำให้ระบบสมการมี condition ดี |
| มี LiDAR แล้วทำไมยังมี ultrasonic | LiDAR 2D เห็นแค่ระนาบเดียวที่ 0.425 m ของเตี้ยกว่านั้นมองไม่เห็น ultrasonic อยู่ที่ 0.275 m และวัดใกล้ได้ถึง 0.02 m (LiDAR 0.12 m) safety layer ใช้ค่าที่ใกล้สุดจากทุกตัว จึงมี redundancy ใช้แค่ใน safety เพราะลำแสงแคบ ให้ระยะเดียว ไม่พอตัดสินใจว่าจะหลบทางไหน (ข้อ 4.1, 5.4) |
| ทำไม P-control ไม่ใช่ PID | สั่ง velocity บนระบบที่เป็น integrator อยู่แล้ว P จึงไม่ overshoot I จะ windup ตอนหยุดรอ D ขยาย noise ของ UWB และ LQR ยืนยันว่า gain ของ P ใกล้ optimal (ข้อ 5.8) |
| ทำไม Kalman ทำในพิกัด odom | ในพิกัดรถผู้ใช้เหวี่ยงทั้งตัวทุกครั้งที่รถเลี้ยว ต้องเพิ่ม Q จนกรองไม่ได้ (error 0.30 m) ในพิกัด odom ได้ error 0.17 m (ข้อ 5.1) |
| ไม่มี map แล้วรถรู้ตำแหน่งตัวเองยังไง | ค่าเริ่มต้นใช้ wheel odometry อย่างเดียว drift ของ odom ไม่ทำให้ตามผิดเพราะ UWB วัดผู้ใช้ใหม่ในพิกัดรถทุก 50 ms (ข้อ 7 Frames) ถ้าต้องวิ่งไกลโดยไม่มีรอยทาง (SUMMON) เลือก `localization:=ekf` รวม gyro เข้าไปได้ (ข้อ 4.6) |
| ไม่มี map แล้ว SUMMON อ้อมชั้นวางได้ยังไง | ใช้ Bug algorithm ที่ต้องการแค่ทิศไปผู้ใช้ (UWB) กับ LiDAR: วิ่งตรง ชนแล้วเลียบขอบไปทางปลายที่ใกล้ผู้ใช้กว่า ออกเมื่อใกล้กว่าตอนชนและทางโล่ง (ข้อ 5.9) |
| ทำไมเปลี่ยนโหมดด้วย service | ต้องรู้ทันทีว่าสำเร็จไหมและปฏิเสธได้ topic เดิมหายเงียบถ้าส่งก่อน discovery เสร็จ ไม่ใช้ action เพราะการตามคนไม่มีจุดจบ |
| ทำไมมี safety layer แยก | follower หรือ teleop ผิดพลาดยังมีชั้นสุดท้ายที่ลดความเร็วได้อย่างเดียว ไม่เลี้ยวเอง |
| ทำไม corridor หน้ารถ ไม่ใช่กรวยองศา | กรวยกว้างขึ้นตามระยะ จะนับหัวชั้นวางข้างช่องแคบว่าขวางหน้า corridor กว้างเท่ารถ +10 cm ตรงกับสิ่งที่รถจะชนจริง |
| ทำไมหยุดรอ 2 s ก่อนหลบ | คนเดินผ่านมักพ้นไปเอง และหมุนอยู่กับที่จะเหวี่ยงมุมรถเข้าหาคน |
| ทำไมระยะตาม 1.0 m แต่หยุดที่ 1.2 m | 1.0 m วัดตามรอยทาง (`follow_dist`) ใกล้พอให้หยิบของใส่ตะกร้า ส่วน 1.2 / 1.6 m วัดเป็นเส้นตรง (`close_enter` / `close_exit`) เป็น hysteresis กันรถกระตุกหยุด-ออกตัวเพราะ noise |

---

## 10. เอกสารอื่น ๆ

| เอกสาร | เนื้อหา |
|---|---|
| [Presentation/Smart_Cart_Architecture_A4.pdf](../Presentation/Smart_Cart_Architecture_A4.pdf) | ผัง ROS 2 ของระบบปัจจุบัน (A4) |
| [docs/architecture/architecture.rosdiag.json](architecture/architecture.rosdiag.json) | ไฟล์ผังสำหรับเปิดใน [ROS2 Diagrammer](https://pboon09.github.io/ros2_diagrammer/) |
