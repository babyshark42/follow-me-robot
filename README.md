# Smart Cart Follow-Me Robot — ROS 2 Jazzy

<p align="center">
  <a href="docs/media/demo.mp4"><img src="docs/media/demo.webp" width="720" alt="Demo (4x speed)"></a>
</p>

> 🎬 **[วิดีโอสาธิตความเร็วจริง (docs/media/demo.mp4, 60 วินาที)](docs/media/demo.mp4)** — ภาพด้านบนเร่งความเร็ว 4 เท่า
>
> ในวิดีโอ (กล้องมองจากด้านบน): รถอยู่ในโหมด IDLE จึงไม่ขยับแม้ผู้ใช้จะเดินออกไป → กดปุ่ม 2 (FOLLOW) รถวิ่งตามจนห่างประมาณ 1.2 m แล้วหยุดรอ → ผู้ใช้เลี้ยวซ้ายแล้วเดินเข้าทางเดินระหว่างชั้นวาง รถเลี้ยวตาม → กดปุ่ม 1 (STOP) รถหยุดทันทีขณะที่ผู้ใช้ยังเดินต่อ → กดปุ่ม 2 อีกครั้ง รถวิ่งตามไปจนหยุดที่ระยะ 1.24 m แถบด้านล่างแสดงโหมด ระยะจริงจาก Gazebo และความเร็วที่ส่งให้ล้อ

<p align="center">
  <img src="https://img.shields.io/badge/ROS_2-Jazzy-22314E?logo=ros&logoColor=white" alt="ROS 2 Jazzy">
  <img src="https://img.shields.io/badge/Gazebo-Harmonic-FF6600" alt="Gazebo Harmonic">
  <img src="https://img.shields.io/badge/Sensor-UWB_%2B_LiDAR-2E7D32" alt="UWB + LiDAR">
  <img src="https://img.shields.io/badge/Python-3.12-3776AB?logo=python&logoColor=white" alt="Python 3.12">
</p>

ระบบจำลองรถเข็นซื้อของที่เดินตามผู้ใช้เองในซูเปอร์มาร์เก็ต ผู้ใช้ถือ **UWB tag** ส่วนรถติด UWB anchor 4 ตัวที่มุมรถ รถหาตำแหน่งผู้ใช้ด้วย trilateration แล้วกรองด้วย **Kalman filter** จากนั้นใช้ **P-control** ขับตามให้ห่างประมาณ 1 m โดยมี **LiDAR และ ultrasonic** คอยลดความเร็ว หลบ หรือหยุดเมื่อเจอสิ่งกีดขวาง ทั้งระบบรันใน Gazebo Harmonic เปิดได้ด้วย launch file เดียว และสั่งงานผ่านปุ่มรีโมตใน terminal

## ผู้จัดทำ

| ชื่อ - นามสกุล | รหัสนักศึกษา |
|---|---|
| นายวัฒนชัย ผาคำ | 68340700401 |

ใช้โปรเจกต์ Smart Cart ของรายวิชา PDE4435 (Middlesex University) เป็นโค้ดตั้งต้น แล้วแก้บั๊ก ปรับปรุงระบบ ทำวิดีโอ ผัง และเอกสารชุดนี้ใหม่ทั้งหมด รายละเอียดอยู่ใน[ข้อ 8](#8-สิ่งที่ปรับปรุงจากโค้ดตั้งต้น)

## สารบัญ

- [1. การติดตั้ง](#1-การติดตั้ง)
- [2. การเปิดระบบ](#2-การเปิดระบบ)
- [3. การควบคุมผู้ใช้และรถ](#3-การควบคุมผู้ใช้และรถ)
- [4. Model ของระบบ](#4-model-ของระบบ)
- [5. Controller](#5-controller)
- [6. ผลการทดสอบ](#6-ผลการทดสอบ)
- [7. System Architecture](#7-system-architecture)
- [8. สิ่งที่ปรับปรุงจากโค้ดตั้งต้น](#8-สิ่งที่ปรับปรุงจากโค้ดตั้งต้น)
- [9. การสร้างวิดีโอ รูป และผังใหม่](#9-การสร้างวิดีโอ-รูป-และผังใหม่)
- [10. เอกสารอื่น ๆ](#10-เอกสารอื่น-ๆ)

---

## 1. การติดตั้ง

ทดสอบกับ **Ubuntu 24.04, ROS 2 Jazzy, Gazebo Harmonic (gz-sim 8) และ Python 3.12**

### 1.1 Package ของ ROS 2

```bash
sudo apt update
sudo apt install -y \
  ros-jazzy-ros-gz ros-jazzy-xacro \
  ros-jazzy-robot-state-publisher ros-jazzy-rviz2 \
  python3-numpy
```

ใช้ numpy ที่มากับ apt (เวอร์ชัน 1.x) เพราะ numpy 2.x ใช้กับ ROS 2 Jazzy ไม่ได้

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

| เวลา | สิ่งที่เปิด |
|---|---|
| 0 s | Gazebo, `robot_state_publisher` |
| 6 s | spawn รถ `smart_cart` ที่ (−8, 0) ด้านนอกประตูร้าน |
| 7 s | spawn ผู้ใช้ `person` ที่ (−6, 0) ห่างหน้ารถ 2 m |
| 8 s | spawn คนเดินสุ่ม 3 คน |
| 9 s | `ros_gz_bridge` |
| 10 s | node ของระบบทั้งหมด |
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
| `ESC` | ออก |

| โหมด | รถทำอะไร |
|---|---|
| `IDLE` | หยุดนิ่ง `navigation_node` ส่งความเร็ว 0 ทุก 0.5 s |
| `FOLLOW` | `follow_me_node` ขับรถตามผู้ใช้ ถ้าไม่ได้รับสัญญาณ UWB นานกว่า 1 s รถจะหยุด และถ้านานกว่า 5 s จะกลับไปโหมด IDLE เอง |
| `STOP` | หยุดนิ่งจนกว่าจะกดปุ่ม 2 อีกครั้ง |

สั่งโหมดโดยไม่ใช้ teleop ก็ได้

```bash
ros2 topic pub --once /nav/mode_cmd std_msgs/msg/String "{data: FOLLOW}"
```

ดูสถานะ

```bash
ros2 topic echo /nav/status       # โหมด, เห็นผู้ใช้หรือไม่, ตำแหน่งรถ, ระยะทางที่วิ่งไปแล้ว
ros2 topic echo /uwb/distances    # ระยะจาก anchor ทั้ง 4 ตัวถึง tag
```

`cart_teleop_node` ใช้ขับรถเองเพื่อเช็คว่ารถใน Gazebo ขยับได้ปกติ node นี้ส่งไปที่ `/cmd_vel` โดยตรง **ไม่ผ่าน safety** จึงห้ามเปิดพร้อมโหมด FOLLOW

---

## 4. Model ของระบบ

ค่าทุกตัวในข้อนี้อ่านมาจาก URDF และ SDF โดยตรง (รูปสร้างด้วย [`docs/figures/make_figures.py`](docs/figures/make_figures.py))

### 4.1 รถ (`smart_cart.urdf.xacro`)

<p align="center"><img src="docs/media/cart_dimensions.png" width="900" alt="Cart dimensions from URDF"></p>

| ส่วน | ค่า |
|---|---|
| ตัวรถ (`base_link`) | กล่อง 0.70 × 0.50 × 0.35 m มวล 15 kg ศูนย์กลางสูงจากพื้น 0.225 m |
| ตะกร้า + มือจับ | ตะกร้า 0.55 × 0.35 × 0.40 m มือจับอยู่ด้านหลัง สูงสุด 0.87 m จากพื้น |
| ล้อ | 4 ล้อ รัศมี 0.075 m กว้าง 0.04 m wheelbase 0.50 m track 0.54 m |
| ระบบขับ | `DiffDrive` ขับด้วย**ล้อหน้า 2 ล้อ** ล้อหลังหมุนตามอิสระ |
| แรงเสียดทาน | ล้อหน้า μ = 1.0 ทุกทิศ (ยึดพื้น ไม่ไถล) ล้อหลัง μ = 0.02 ทุกทิศ (ไถลได้เหมือน caster) พื้น μ = 0.6 |
| ขีดจำกัดของ plugin | v ≤ 1.2 m/s, \|a\| ≤ 1.0 m/s², \|α\| ≤ 2.0 rad/s² |
| UWB anchor | 4 ตัวที่ (±0.32, ±0.23) m สูง 0.41 m |
| LiDAR | `gpu_lidar` 360 จุด รอบตัว 360° ระยะ 0.12–12 m 10 Hz ติดที่ (0.25, 0) สูง 0.42 m |
| Ultrasonic | 2 ตัวด้านหน้า (y = ±0.10 m) สูง 0.27 m จำลองด้วย `gpu_lidar` 5 จุด กว้าง ±0.13 rad ระยะ 0.02–4 m |

### 4.2 Kinematics ของรถ

รถเป็นแบบ differential drive ไม่มีการคำนวณ dynamics ในฝั่ง controller ใช้ kinematic model อย่างเดียว ส่วนแรงและแรงเสียดทานให้ Gazebo จำลอง

```
ẋ = v·cos ψ        ẏ = v·sin ψ        ψ̇ = ω          (x, y คือกึ่งกลางเพลาล้อหน้า)

ความเร็วล้อ:  ω_L = (v − ω·b/2) / r ,   ω_R = (v + ω·b/2) / r     (b = 0.54 m, r = 0.075 m)
```

controller ส่ง `(v, ω)` ผ่าน `/cmd_vel` แล้ว plugin `DiffDrive` แปลงเป็นความเร็วล้อเอง odometry (`odom → base_link`) ได้จากการนับรอบล้อ จึงคลาดได้เมื่อล้อลื่นหรือชน

**ทำไม kinematic model พอ** — สมการข้างบนใช้ได้เมื่อล้อขับไม่ไถล ซึ่งเป็นจริงเมื่อแรงที่ต้องใช้ต่ำกว่าแรงเสียดทานมาก รถวิ่ง ≤ 0.8 m/s เร่งเต็มที่ใน 0.8 s และตอนเลี้ยวแรงสุดมีความเร่งด้านข้าง v·ω = 0.8 × 1.2 ≈ 0.96 m/s² ต่ำกว่า μg ≈ 5.9 m/s² (μ ของพื้น 0.6) จึงไม่ต้องใช้ dynamic model

ข้อควรระวัง 2 ข้อ
- จุดที่วิ่งตรงตามสมการคือ**กึ่งกลางเพลาล้อหน้า** (x = 0.25 m) ไม่ใช่กลางรถ เวลาเลี้ยว กลางรถจะมีความเร็วด้านข้าง −0.25·ω ตามปกติ odometry ของ `DiffDrive` คิดเหมือน `base_link` อยู่บนเพลา จึงคลาดได้สูงสุดประมาณ 0.5 m (หมุนครึ่งรอบ) แต่ไม่สะสม
- ข้อสมมติว่าล้อไม่ไถลต้องเป็นจริงใน sim ด้วย ผลวัดก่อนและหลังแก้แรงเสียดทานของล้อ ([`scripts/experiments/measure_slip.py`](scripts/experiments/measure_slip.py) สั่ง `/cmd_vel` ตรง ๆ แล้วเทียบกับ pose จริงจาก Gazebo):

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
| `random_person` ×3 | สูง 1.44 m เดินสุ่มด้วย `random_person_node` หลบผนัง ชั้นวาง รถ และผู้ใช้ ใช้ทดสอบว่ารถไม่ชนคนอื่น |

ผู้ใช้และรถมี plugin `OdometryPublisher` ส่ง pose จริงในพิกัด world (`/person/ground_truth`, `/smart_cart/ground_truth`) ใช้จำลอง UWB และใช้วัดผล

### 4.4 ห้อง (`supermarket.sdf`)

<p align="center"><img src="docs/media/world_map.png" width="900" alt="Supermarket world map"></p>

ร้านขนาด 21 × 10 m (x −7 ถึง 14, y −5 ถึง 5) ประตูกว้าง 4 m อยู่ด้าน x = −7 รถเริ่มนอกประตู ข้างในมีชั้นวางกลาง 4 ชั้น (4 × 0.45 × 1.6 m) ทางเดินกลางกว้าง 2.55 m ทางเดินข้างกว้าง 2.57 m ช่องระหว่างชั้น A กับ B กว้าง 1.5 m มีกล่อง 0.3 m วางขวางไว้ที่ (2, 0.6) สำหรับทดสอบการหลบ

### 4.5 Model ของการวัด UWB

`uwb_simulator_node` จำลองระยะจาก anchor แต่ละตัวถึง tag ของผู้ใช้ที่ 20 Hz

```
d_i = ‖p − a_i‖ + 0.02 + n_i ,   n_i ~ N(0, 0.08²)   [m]      i = 0..3
```

- `p` คือตำแหน่งผู้ใช้ในพิกัดรถ คำนวณจาก pose จริงของ Gazebo ถ้าไม่มี topic ground truth จะใช้ wheel odometry แทน
- `a_i` คือตำแหน่ง anchor และ 0.02 m คือ bias คงที่
- ถ้า ‖p‖ > 10 m จะไม่ส่งข้อมูลเลย เหมือน tag อยู่นอกระยะ

---

## 5. Controller

ใช้ **P-control บน kinematic model** ไม่ได้ใช้ MPC หรือ path planner เพราะรถวิ่งช้า (≤ 0.8 m/s) และเป้าหมายคือคนที่เคลื่อนที่ตลอด ไม่มีเส้นทางให้วางล่วงหน้า สิ่งที่ยากกว่าคือการได้ตำแหน่งคนที่นิ่งพอจาก UWB ที่มี noise จึงแบ่งเป็น 4 ส่วน

> **ไม่มี path planning** — ระบบไม่มีแผนที่และไม่รู้ตำแหน่งตัวเองในห้อง ทุก 0.05 s รถดูแค่ว่าตอนนี้ผู้ใช้อยู่ตรงไหนเมื่อเทียบกับตัวรถ แล้วขับเข้าหา (5.2) ถ้าข้างหน้ามีของก็ชะลอหรือหลบ (5.3) วิธีนี้ใช้ได้เพราะรถตามห่างแค่ 1–1.6 m ทางที่ผู้ใช้เดินผ่านได้ รถก็มักผ่านได้ ข้อเสียคือตอนผู้ใช้เลี้ยวอ้อมหัวชั้นวาง รถจะวิ่งตรงเข้าหาผู้ใช้แล้วตัดมุมเข้าชั้นวาง และถ้าผู้ใช้อยู่หลังชั้นวาง รถก็ไม่รู้ว่าต้องอ้อมไปทางไหน แบบทดลองที่ให้รถวิ่งตามรอยทางของผู้ใช้อยู่ใน[ข้อ 5.6](#56-แบบทดลอง-ตามรอยทางของผู้ใช้-breadcrumb)

### ภาพรวม: จากการออกแบบถึงคำสั่งล้อ

<p align="center"><img src="docs/media/design_flow.png" width="860" alt="Design → model → control flow"></p>

| ขั้น | ทำอะไร | สมการหลัก |
|---|---|---|
| 1. Design | กำหนดขนาดรถ ล้อ ตำแหน่ง sensor และขนาดคนกับห้อง (ข้อ 4) | — |
| 2. Model | รถเป็น differential drive (unicycle) ส่วน UWB วัดระยะจากคนถึง anchor แต่ละตัว มี bias และ noise | $\dot x = v\cos\psi,\ \dot y = v\sin\psi,\ \dot\psi = \omega$ และ $d_i = \lVert \mathbf p - \mathbf a_i \rVert + 0.02 + n_i$ |
| 3. Estimation | ได้ระยะ 4 ค่า แก้หาตำแหน่งคนด้วย least squares แล้วกรองด้วย Kalman | $\mathbf z = (A^TA)^{-1}A^T\mathbf b$, $K = P^-(P^-+R)^{-1}$ |
| 4. Follow | P-control ทั้งความเร็วเดินหน้าและความเร็วเลี้ยว | $v = \min(0.8,\ 0.6(d-1))\max(0,\cos\theta)$, $\omega = \mathrm{clamp}(0.6\theta, \pm1.2)$ |
| 5. Avoid | ผสมคำสั่งตามคนกับคำสั่งหลบ ตามระยะสิ่งกีดขวางด้านหน้า | $v' = (1-\lambda)v$, $\omega' = (1-\lambda)\omega + 1.8\lambda s$ |
| 6. Safety | ลดความเร็วตามระยะที่ใกล้ที่สุดจากทุกเซนเซอร์ | $v_{out} = k(r_{min})\,v'$ |

คำสั่ง `/cmd_vel` ออกไปหมุนล้อใน Gazebo ตำแหน่งรถกับคนจึงเปลี่ยน แล้ววนกลับไปขั้น 2 ใหม่ทุก 0.05 s รายละเอียดแต่ละขั้นอยู่ในหัวข้อย่อยด้านล่าง

### 5.1 หาตำแหน่งผู้ใช้: trilateration + Kalman filter

**Trilateration** — เอาสมการวงกลมของ anchor 0 ไปลบกับ anchor 1–3 จะได้สมการเชิงเส้น 3 สมการ แล้วแก้ด้วย least squares

```
2(x_i − x_0)·p_x + 2(y_i − y_0)·p_y = d_0² − d_i² − x_0² + x_i² − y_0² + y_i²     i = 1, 2, 3
```

**Kalman filter 2 มิติ** — state คือ `[p_x, p_y]` ในพิกัดรถ ใช้ model แบบ random walk (คาดว่าตำแหน่งคงเดิม บวก noise)

| ค่า | ใช้ | ความหมาย |
|---|---|---|
| Q | 0.05·I | ยอมให้ตำแหน่งเปลี่ยนได้มากแค่ไหนในแต่ละรอบ |
| R | 0.3·I | noise ของตำแหน่งที่ได้จาก trilateration |
| P₀ | 1000·I | เริ่มต้นแบบไม่รู้ตำแหน่ง |

ช่วง 20 รอบแรก (1 s) จะใช้ค่าดิบและยังไม่สั่งหมุน เพื่อไม่ให้รถหมุนผิดทางตอนที่ filter ยังไม่นิ่ง

### 5.2 กฎการขับตาม (20 Hz)

ให้ `d` เป็นระยะถึงผู้ใช้ และ `θ = atan2(p_y, p_x)` เป็นมุมของผู้ใช้เทียบกับหน้ารถ

```
e = d − 1.0
v = min(0.8, 0.6·e) · max(0, cos θ)        ถ้า e > 0.15  ไม่อย่างนั้น v = 0
ω = clamp(0.6·θ, ±1.2)                     ถ้า |θ| ≥ 0.25 rad  ไม่อย่างนั้น ω = 0
```

- **หยุดรอแบบ hysteresis**: ถ้า d < 1.2 m รถจะหยุด และออกตัวใหม่เมื่อ d > 1.6 m กันรถกระตุกตรงขอบเพราะ noise
- **พจน์ `cos θ`**: รถเดินหน้าเต็มที่เมื่อผู้ใช้อยู่ตรงหน้า และหมุนอยู่กับที่เมื่อผู้ใช้อยู่ด้านข้างหรือด้านหลัง
- **deadband ของมุม 0.25 rad** ช่วยไม่ให้รถส่ายเมื่อผู้ใช้อยู่เกือบตรงหน้า

### 5.3 หลบสิ่งกีดขวางด้วย LiDAR (ใน `follow_me_node`)

ใช้ระยะต่ำสุดใน 3 ส่วน: ด้านหน้า ±40°, ด้านซ้าย 40–80° และด้านขวา −80 ถึง −40° ก่อนหาค่าต่ำสุดจะตัดจุดที่อยู่ในกรอบตัวรถ (0.80 × 0.60 m) ออก เพราะ LiDAR ยิงโดนโครงรถและเสา anchor ของตัวเองด้วย

| ระยะด้านหน้า | การทำงาน |
|---|---|
| ≥ 1.0 m | ขับตามผู้ใช้ตาม 5.2 |
| 0.6–1.0 m | ผสมคำสั่ง: ยิ่งใกล้ยิ่งลด v และเพิ่มการเลี้ยวไปด้านที่โล่งกว่า (gain 1.8 แต่ ω ถูกจำกัดที่ 1.2 rad/s) |
| < 0.6 m | หยุดแล้วหมุนไปด้านที่โล่งกว่า หลังหมุนอย่างน้อย 0.3 s จะเช็คทุกรอบ พอด้านหน้าโล่งถึง 1.0 m ก็กลับไปตามผู้ใช้ |

ช่วงที่หยุดรอผู้ใช้ (d < 1.2 m) จะไม่ใช้ส่วนนี้ เพราะสิ่งที่อยู่ข้างหน้าคือตัวผู้ใช้เอง

### 5.4 Safety layer (`obstacle_stop_node`)

อยู่ระหว่าง `/cmd_vel_raw` กับ `/cmd_vel` ทำได้แค่ลดความเร็ว ไม่เลี้ยวเอง ใช้ระยะที่ใกล้ที่สุดจาก LiDAR (±45°) และ ultrasonic ซ้าย/ขวา

| ระยะ | ความเร็วที่ปล่อยผ่าน |
|---|---|
| < 0.40 m | ห้ามเดินหน้า แต่ยังหมุนได้ |
| < 0.80 m | 50 % |
| < 1.50 m | 80 % |
| ≥ 1.50 m | 100 % |

แต่ละเซนเซอร์เก็บค่าของตัวเองแยกกัน ถ้า LiDAR เงียบนานกว่า 0.5 s รถจะหยุดไว้ก่อน ส่วน ultrasonic ที่ข้อมูลเก่าจะไม่ถูกนำมาใช้

### 5.5 โหมดและ watchdog (`navigation_node`)

State machine 3 สถานะ `IDLE / FOLLOW / STOP` เปลี่ยนตามปุ่มรีโมต ส่งโหมดออกทันทีที่เปลี่ยนและซ้ำทุก 0.5 s ใน FOLLOW ถ้าไม่ได้ยิน UWB นานกว่า 5 s จะกลับเป็น IDLE เอง


### 5.6 แบบทดลอง: ตามรอยทางของผู้ใช้ (breadcrumb)

> แบบทดลองนี้**ไม่ได้ใช้ในระบบหลัก** โค้ดอยู่ในไฟล์ [`follow_me_breadcrumb_node.py`](packages/smart_cart_behaviour/smart_cart_behaviour/follow_me_breadcrumb_node.py) ยังไม่ได้ลงทะเบียนใน `setup.py` และไม่ได้อยู่ใน launch

แนวคิดคือเก็บตำแหน่งที่ผู้ใช้เดินผ่านไว้เป็นจุด ๆ ทุก 0.4 m ในพิกัด odom แล้วให้รถเล็งไปที่จุดบนรอยทางที่อยู่ห่างออกไป 0.8 m (carrot following) แทนการพุ่งตรงไปหาผู้ใช้ จุดไหนที่รถผ่านแล้วจะถูกลบทิ้ง ถ้าทำได้ รถจะอ้อมหัวชั้นวางตามทางเดียวกับที่ผู้ใช้เดิน นอกจากนี้ node นี้ยังแก้ปัญหาที่เจอในข้อ 5.3 ด้วย

- ตัดจุด LiDAR ที่ชนตัวรถเอง (แก้ใน `follow_me_node` ด้วยแล้ว) และตัดจุดรอบตัวผู้ใช้ออก ผู้ใช้จะได้ไม่ถูกนับเป็นสิ่งกีดขวาง
- "ด้านหน้า" ใช้ช่องกว้างเท่ารถบวก 10 cm แทนกรวย ±40° หัวชั้นวางที่อยู่ข้างช่องแคบจะได้ไม่ถูกนับว่าขวางหน้า
- ตอนหยุดแล้วหมุน ให้หมุนไปทางฝั่งรอยทาง และเช็คทุกรอบว่าโล่งแล้วหรือยัง (การเช็คทุกรอบแก้ใน `follow_me_node` ด้วยแล้ว)
- ใช้ Kalman ในพิกัด odom ซึ่งผู้ใช้แทบไม่ขยับระหว่างรอบ จึงลด Q จาก 0.05 เหลือ 0.005 ได้ ทดสอบ offline ที่ระยะ 3 m ค่าคลาดเคลื่อนลดจาก 0.30 เหลือ 0.17 m (rms)

**การทดสอบ** — [`scripts/experiments/compare_followers.py`](scripts/experiments/compare_followers.py) เปิด sim ใหม่ทุกรอบ ให้ผู้ใช้เดินไปตามทางเดินหลัก แล้วเลี้ยวผ่านช่องกว้าง 1.5 m ระหว่างชั้นวาง A กับ B ย้อนกลับมาทางเดินด้านบน (กลับรถรอบหัวชั้นวาง A) ทุกค่าวัดจาก ground truth ของ Gazebo

<p align="center"><img src="docs/media/follower_compare.png" width="860" alt="Direct vs breadcrumb follower"></p>

ทดสอบ 6 รอบระหว่างที่ปรับโค้ด (เวอร์ชันโค้ดของแต่ละรอบไม่เหมือนกัน รอบ 1–5 ใช้ `follow_me_node` ก่อนแก้เรื่อง LiDAR):

| รอบ | `follow_me_node` (ตรงไปหาผู้ใช้) | breadcrumb |
|---|---|---|
| 1 | ชนชั้นวาง A ฝั่งขวา ค้าง 27 s | ตามแนวผู้ใช้ได้ดี แต่หมุนวนในช่องแคบ |
| 2 | ค้างในช่องแคบ | หมุนวนในช่องแคบ |
| 3 | ค้างในช่องแคบ | **อ้อมผ่านช่องไปทางเดินด้านบนได้** แต่ตอนท้ายเฉี่ยวชั้นวาง A |
| 4 | — | สคริปต์ส่ง FOLLOW ไม่ถึง (แก้สคริปต์แล้ว) |
| 5 | เข้าช่องได้ถึง y ≈ 2.2 m | เลี้ยวกว้างไปชนหัวชั้นวาง B แล้ววิ่งผิดทาง |
| 6 (รูปด้านบน) | หลังแก้ LiDAR แล้ว ไม่เฉี่ยวอะไรเลย (ห่างชั้นวางอย่างน้อย 0.22 m) เข้าช่องได้ถึง y ≈ 2.6 m แต่ยังไปไม่ถึงทางเดินด้านบน | เหมือนรอบ 5 |

**สรุป**
- ในทางตรง breadcrumb วิ่งตามแนวที่ผู้ใช้เดินได้ใกล้กว่า ส่วน `follow_me_node` ตัดเฉียงเข้าหาผู้ใช้
- ตรงโค้งแคบ ทั้งสองแบบยังผ่านไม่ได้ทุกครั้ง ผลแต่ละรอบต่างกันมาก
- breadcrumb มีจุดอ่อนที่ `follow_me_node` ไม่มี คือรอยทางเก็บในพิกัด odom ซึ่งได้จากการนับรอบล้อ พอรถไปเฉี่ยวหรือชนอะไรแล้วล้อลื่น odom จะเพี้ยนและรอยทางก็เพี้ยนตาม (ข้อนี้เป็นข้อสันนิษฐานที่ตรงกับรอบ 5 และ 6 ยังไม่ได้วัด odom เทียบกับ ground truth) ส่วน `follow_me_node` ใช้แค่ตำแหน่งของผู้ใช้เทียบกับตัวรถ จึงไม่ได้รับผลจากเรื่องนี้
- รถเลี้ยวที่ความเร็วเต็มได้รัศมีเล็กสุด 0.8/1.2 ≈ 0.67 m และ Kalman ที่นิ่งขึ้นก็ตามช้าลงประมาณ 0.25 m ตรงโค้งในช่องกว้าง 1.5 m รถจึงวิ่งเลยออกนอกรอยทาง

ถ้าจะทำต่อ ควรมีตำแหน่งรถที่เชื่อถือได้ก่อน (IMU รวมกับ odom หรือ localization บนแผนที่) และควรลดความเร็วตามความโค้งของรอยทาง

---

## 6. ผลการทดสอบ

ทดสอบบน Gazebo แบบ headless (`gui:=false`) ด้วยสคริปต์ที่สั่งงานผ่าน topic และวัดจาก ground truth ของ Gazebo

| การทดสอบ | ผล |
|---|---|
| ผู้ใช้อยู่หน้ารถ 2 m กด FOLLOW แล้วเดินหน้า 0.5 m/s นาน 8 s | รถตามไป 4.7 m พอผู้ใช้หยุด รถหยุดที่ระยะ 1.28 m (อยู่ในช่วงหยุดรอ 1.2–1.6 m) |
| กด STOP ขณะรถวิ่ง 0.38 m/s | `/cmd_vel` เป็น 0 ภายใน 1 ms และไม่ขยับอีก |
| ผู้ใช้อยู่ด้านหลังรถ 3 m | v = 0.00, ω = 1.20 rad/s (หมุนอยู่กับที่ ไม่วิ่งหนี) |
| ผู้ใช้อยู่ด้านซ้าย 3 m | v = 0.00, ω = 0.94 rad/s |
| LiDAR เห็นของที่ 0.3 m แต่ ultrasonic เห็นโล่ง 2 m | ยังห้ามเดินหน้า |
| LiDAR หยุดส่งข้อมูลเกิน 0.5 s | รถหยุด |
| วิดีโอสาธิต (ข้อ 9) ตามผู้ใช้ เลี้ยวเข้าทางเดิน STOP แล้ว FOLLOW ใหม่ | ทำครบทุกขั้น STOP แล้วรถหยุดนิ่งจนกด FOLLOW ใหม่ จบที่ระยะ 1.24 m |

---

## 7. System Architecture

<p align="center"><a href="Presentation/Smart_Cart_Architecture_A4.pdf"><img src="docs/media/architecture.png" width="900" alt="ROS 2 System Architecture"></a></p>

ผังนี้สร้างจากรายการ publisher/subscriber ในโค้ด ([PDF ขนาด A4](Presentation/Smart_Cart_Architecture_A4.pdf), เปิดแก้ใน [ROS2 Diagrammer](https://pboon09.github.io/ros2_diagrammer/) ได้ด้วยไฟล์ [`architecture.rosdiag.json`](docs/architecture/architecture.rosdiag.json)) ระบบนี้ไม่มี service หรือ action ทุกอย่างคุยกันผ่าน topic

### Packages

| Package | Build type | เนื้อหา |
|---|---|---|
| `smart_cart_description` | ament_cmake | URDF/Xacro ของรถ: diff drive, LiDAR, ultrasonic 2 ตัว และ plugin ground truth |
| `smart_cart_gazebo` | ament_cmake | World ซูเปอร์มาร์เก็ต, model ของผู้ใช้และคนเดินสุ่ม, config ของ bridge และ RViz |
| `smart_cart_navigation` | ament_python | `navigation_node`, `uwb_simulator_node`, Kalman filter และตำแหน่ง anchor ที่ใช้ร่วมกัน (`uwb_filter_node.py`) |
| `smart_cart_behaviour` | ament_python | `follow_me_node`, `obstacle_stop_node`, node teleop และ launch file หลัก |

### Nodes

| Node | หน้าที่ |
|---|---|
| `navigation_node` | state machine ของโหมด, ส่งความเร็ว 0 ตอน IDLE/STOP, watchdog ของ UWB |
| `uwb_simulator_node` | จำลองระยะ UWB ตาม [ข้อ 4.5](#45-model-ของการวัด-uwb) และแสดง marker ใน RViz |
| `follow_me_node` | trilateration, Kalman filter, กฎการขับตาม และหลบสิ่งกีดขวาง ([ข้อ 5.1–5.3](#5-controller)) |
| `obstacle_stop_node` | safety layer ก่อนถึงล้อ ([ข้อ 5.4](#54-safety-layer-obstacle_stop_node)) |
| `teleop_person_node` | คีย์บอร์ดบังคับผู้ใช้ และปุ่มรีโมต 1/2/3 |
| `random_person_node` ×3 | คนเดินสุ่ม |
| `cart_teleop_node` | ขับรถเองโดยตรง ใช้ทดสอบเท่านั้น ไม่ได้เปิดใน launch |

### Topics

| Topic | Type | ผู้ส่ง → ผู้รับ |
|---|---|---|
| `/nav/mode_cmd` | `std_msgs/msg/String` | teleop_person_node → navigation_node |
| `/nav/current_mode` | `std_msgs/msg/String` | navigation_node → follow_me_node |
| `/nav/status` | `std_msgs/msg/String` | navigation_node → ผู้ใช้ |
| `/uwb/distances` | `std_msgs/msg/Float32MultiArray` | uwb_simulator_node → follow_me_node, navigation_node |
| `/uwb/markers` | `visualization_msgs/msg/MarkerArray` | uwb_simulator_node → RViz |
| `/cmd_vel_raw` | `geometry_msgs/msg/Twist` | follow_me_node, navigation_node → obstacle_stop_node |
| `/cmd_vel` | `geometry_msgs/msg/Twist` | obstacle_stop_node → Gazebo (DiffDrive ของรถ) |
| `/scan` | `sensor_msgs/msg/LaserScan` | Gazebo → follow_me_node, obstacle_stop_node |
| `/ultrasonic/left`, `/ultrasonic/right` | `sensor_msgs/msg/LaserScan` | Gazebo → obstacle_stop_node |
| `/odom` | `nav_msgs/msg/Odometry` | Gazebo → navigation_node, uwb_simulator_node, random_person_node |
| `/smart_cart/ground_truth`, `/person/ground_truth` | `nav_msgs/msg/Odometry` | Gazebo → uwb_simulator_node |
| `/person/cmd_vel` | `geometry_msgs/msg/Twist` | teleop_person_node → Gazebo |
| `/person/odom` | `nav_msgs/msg/Odometry` | Gazebo → teleop_person_node, uwb_simulator_node, random_person_node |
| `/random_person{,_2,_3}/cmd_vel`, `/…/odom` | `Twist`, `Odometry` | random_person_node ↔ Gazebo |
| `/clock` | `rosgraph_msgs/msg/Clock` | Gazebo → node ที่ใช้ `use_sim_time` |
| `/tf`, `/joint_states` | `tf2_msgs/msg/TFMessage`, `sensor_msgs/msg/JointState` | Gazebo → robot_state_publisher, RViz |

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
| `ros_gz_bridge.yaml` | ไม่มี `/clock` node ที่ตั้ง `use_sim_time` จึงไม่มีนาฬิกา | เพิ่ม `/clock` และ topic ground truth |
| `start_all.launch.py` | เปิดได้แต่แบบมีหน้าต่าง | เพิ่ม argument `gui` |
| `package.xml` | ขาด dependency | เพิ่มให้ครบ |
| ทั้ง repository | มี `__pycache__`, ไฟล์ `* copy.*`, `follow_me_node-1.py` ค้างอยู่ ตำแหน่ง anchor ประกาศซ้ำ 2 ที่ | ลบไฟล์ที่ไม่ใช้ ย้ายตำแหน่ง anchor ไปไว้ที่เดียว |
| เอกสาร | — | README, วิดีโอ, รูปขนาด และผัง architecture ทำใหม่ทั้งหมดจากโค้ดปัจจุบัน |

### สิ่งที่ยังควรทำต่อ

- Kalman filter ยังเป็น random walk และเก็บ state ในพิกัดรถ ตอนรถเลี้ยวค่าจึงตามไม่ทัน ควรเพิ่มความเร็วเข้าไปใน state และชดเชยการหมุนของรถ
- ค่าที่ใช้จูนยังเป็นค่าคงที่ในโค้ด ควรย้ายไปเป็น ROS parameter
- launch ใช้เวลาหน่วงคงที่ ถ้าเครื่องช้าอาจ spawn ไม่ทัน
- flake8 ยังแจ้งเตือนเรื่อง style หลายจุด

---

## 9. การสร้างวิดีโอ รูป และผังใหม่

```bash
# วิดีโอ: terminal 1
ros2 launch smart_cart_behaviour start_all.launch.py gui:=false
# terminal 2 (หลังขึ้น READY) ใช้เวลาประมาณ 75 วินาที → docs/media/demo.mp4 และ demo.webp
python3 scripts/demo/record_demo.py

# รูปขนาดรถและห้อง (อ่านจาก URDF/SDF) → docs/media/cart_dimensions.png, world_map.png
python3 docs/figures/make_figures.py

# diagram ขั้นตอน design → model → control → docs/media/design_flow.png
python3 docs/figures/make_design_flow.py

# เทียบ follow_me_node กับแบบทดลอง breadcrumb (ข้อ 5.6) ใช้เวลาประมาณ 5 นาที → docs/media/follower_compare.png
python3 scripts/experiments/compare_followers.py

# ผัง architecture → Presentation/Smart_Cart_Architecture_A4.pdf, docs/media/architecture.png, .rosdiag.json
python3 docs/architecture/make_architecture.py
```

`record_demo.py` จะ spawn กล้องมุมบน ([`demo_camera.sdf`](scripts/demo/demo_camera.sdf)) ให้ผู้ใช้เดินตาม waypoint ที่กำหนด กดปุ่มโหมดตามจังหวะ แล้วเขียนข้อความทับบนทุกเฟรม ถ้าแก้โค้ด node ต้องแก้รายการ `NODES` ใน `make_architecture.py` ให้ตรงด้วย

---

## 10. เอกสารอื่น ๆ

| เอกสาร | เนื้อหา |
|---|---|
| [Presentation/Smart_Cart_Architecture_A4.pdf](Presentation/Smart_Cart_Architecture_A4.pdf) | ผัง ROS 2 ของระบบปัจจุบัน (A4) |
| [docs/architecture/architecture.rosdiag.json](docs/architecture/architecture.rosdiag.json) | ไฟล์ผังสำหรับเปิดใน [ROS2 Diagrammer](https://pboon09.github.io/ros2_diagrammer/) |
