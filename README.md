# Smart Cart Follow-Me Robot — ROS 2 Jazzy

<p align="center">
  <a href="docs/media/demo.mp4"><img src="docs/media/demo.webp" width="720" alt="Demo (4x speed)"></a>
</p>

> 🎬 **[วิดีโอสาธิตความเร็วจริง (docs/media/demo.mp4, 4 นาที 40 วินาที)](docs/media/demo.mp4)** — ภาพด้านบนเร่งความเร็ว 6 เท่า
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
  <img src="https://img.shields.io/badge/ROS_2-Jazzy-22314E?logo=ros&logoColor=white" alt="ROS 2 Jazzy">
  <img src="https://img.shields.io/badge/Gazebo-Harmonic-FF6600" alt="Gazebo Harmonic">
  <img src="https://img.shields.io/badge/Sensor-UWB_%2B_LiDAR-2E7D32" alt="UWB + LiDAR">
  <img src="https://img.shields.io/badge/Python-3.12-3776AB?logo=python&logoColor=white" alt="Python 3.12">
</p>

ระบบจำลองรถเข็นซื้อของที่เดินตามผู้ใช้เองในซูเปอร์มาร์เก็ต ผู้ใช้ถือ **UWB tag** ส่วนรถติด UWB anchor 4 ตัวที่มุมรถ รถหาตำแหน่งผู้ใช้ด้วย trilateration แล้วกรองด้วย **Kalman filter** จากนั้น**วิ่งตามรอยทางที่ผู้ใช้เดินผ่าน (breadcrumb)** ให้ห่างประมาณ 1.2 m เลี้ยวอ้อมหัวชั้นวางตามทางเดียวกับผู้ใช้ โดยมี **LiDAR และ ultrasonic** คอยชะลอเมื่อมีคนอยู่ข้างหน้า หยุดรอ หลบ หรือหยุดเมื่อเจอสิ่งกีดขวาง ทั้งระบบรันใน Gazebo Harmonic เปิดได้ด้วย launch file เดียว และสั่งงานผ่านปุ่มรีโมตใน terminal

## ผู้จัดทำ

| ชื่อ - นามสกุล | รหัสนักศึกษา |
|---|---|
| นายวัฒนชัย ผาคำ | 68340700401 |

### ที่มาของโค้ดตั้งต้น

โปรเจกต์นี้ต่อยอดจาก **Smart Cart With ROS** งาน Coursework 2 ของรายวิชา PDE4435 Robotic System Integration (Middlesex University) ทีมผู้ทำงานต้นฉบับ: Ashwin Murali Thanalapati, Mohammed Shalaby, Jayashanka Anushan และ Vignesh Lakshmanasamy

| ส่วนที่นำมาใช้ | ไฟล์ | แก้อะไรไป |
|---|---|---|
| Model รถ (URDF/Xacro) | [`smart_cart.urdf.xacro`](packages/smart_cart_description/urdf/smart_cart.urdf.xacro) | แรงเสียดทานล้อ และ plugin ground truth ([ข้อ 4.2](#42-kinematics-ของรถ)) |
| แผนที่ซูเปอร์มาร์เก็ต | [`supermarket.sdf`](packages/smart_cart_gazebo/worlds/supermarket.sdf) | ไม่ได้แก้ |
| Model ผู้ใช้และคนเดินสุ่ม | [`person_actor.sdf`](packages/smart_cart_gazebo/models/person_actor.sdf), [`random_person.sdf`](packages/smart_cart_gazebo/models/random_person.sdf) | เพิ่ม plugin ground truth |
| โครง node, launch, bridge | `packages/*` | แก้บั๊ก และเขียน controller ใหม่ ([ข้อ 8](#8-สิ่งที่ปรับปรุงจากโค้ดตั้งต้น)) |

ไฟล์ model และแผนที่มีหมายเหตุที่มาไว้ที่หัวไฟล์ด้วย ส่วน controller แบบ breadcrumb ชุดทดสอบ วิดีโอ ผัง และเอกสารชุดนี้ทำใหม่ทั้งหมด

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
| `follower` | `breadcrumb` | `breadcrumb` = วิ่งตามรอยทางผู้ใช้ ([ข้อ 5](#5-controller)) · `direct` = วิ่งตรงเข้าหาผู้ใช้ (`follow_me_node` แบบเดิม ไว้เทียบผล) |
| `random_people` | `true` | ใส่ `false` เพื่อไม่ spawn คนเดินสุ่ม |

| เวลา | สิ่งที่เปิด |
|---|---|
| 0 s | Gazebo, `robot_state_publisher` |
| 6 s | spawn รถ `smart_cart` ที่ (−8, 0) ด้านนอกประตูร้าน |
| 7 s | spawn ผู้ใช้ `person` ที่ (−6, 0) ห่างหน้ารถ 2 m |
| 8 s | spawn คนเดินสุ่ม 3 คน (ถ้า `random_people:=true`) |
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
| `FOLLOW` | `follow_me_breadcrumb_node` ขับรถตามผู้ใช้ ถ้าไม่ได้รับสัญญาณ UWB นานกว่า 1 s รถจะหยุด และถ้านานกว่า 5 s จะกลับไปโหมด IDLE เอง |
| `STOP` | หยุดนิ่งจนกว่าจะกดปุ่ม 2 อีกครั้ง |
| `MANUAL` | ขับรถเองด้วย `cart_teleop_node` (ดูด้านล่าง) |

สั่งโหมดโดยไม่ใช้ teleop ก็ได้

```bash
ros2 topic pub --once /nav/mode_cmd std_msgs/msg/String "{data: FOLLOW}"
```

ดูสถานะ

```bash
ros2 topic echo /nav/status       # โหมด, เห็นผู้ใช้หรือไม่, ตำแหน่งรถ, ระยะทางที่วิ่งไปแล้ว
ros2 topic echo /uwb/distances    # ระยะจาก anchor ทั้ง 4 ตัวถึง tag
```

**ขับรถเอง (MANUAL)** — เปิดอีก terminal แล้วรัน `ros2 run smart_cart_behaviour cart_teleop_node` node นี้สั่งโหมด MANUAL ให้เองตอนเริ่ม และสั่ง IDLE ตอนออก คำสั่งขับส่งไปที่ `/cmd_vel_raw` จึง**ผ่าน safety layer** เหมือนตอน FOLLOW ระหว่างขับเองถ้ากดปุ่ม 1 (STOP) จากรีโมต รถจะหยุดทันที

---

## 4. Model ของระบบ

ค่าทุกตัวในข้อนี้อ่านมาจาก URDF และ SDF โดยตรง (รูปสร้างด้วย [`docs/figures/make_figures.py`](docs/figures/make_figures.py))

### 4.1 รถ (`smart_cart.urdf.xacro`)

Model รถมาจากโปรเจกต์ต้นฉบับ ([ที่มา](#ที่มาของโค้ดตั้งต้น)) ที่แก้คือแรงเสียดทานล้อ (ข้อ 4.2) และเพิ่ม plugin ground truth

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

| ตัวแปร | ความหมาย | หน่วย |
|---|---|---|
| `x, y` | ตำแหน่งกึ่งกลางเพลาล้อหน้าในพิกัด odom | m |
| `ψ` | มุมหันของรถ (0 = หันไปทางแกน x) | rad |
| `v` | ความเร็วเดินหน้า (ลบ = ถอยหลัง) | m/s |
| `ω` | ความเร็วเลี้ยว (บวก = เลี้ยวซ้าย) | rad/s |
| `ω_L, ω_R` | ความเร็วหมุนของล้อขับซ้ายและขวา | rad/s |
| `b` | ระยะห่างระหว่างล้อซ้ายกับขวา (track) | 0.54 m |
| `r` | รัศมีล้อ | 0.075 m |

**ตัวอย่าง** — สั่ง v = 0.6 m/s, ω = 0.8 rad/s (เลี้ยวซ้าย): ω_L = (0.6 − 0.8 × 0.27) / 0.075 = 5.12 rad/s และ ω_R = (0.6 + 0.216) / 0.075 = 10.88 rad/s ล้อขวาหมุนเร็วกว่าเกือบเท่าตัว รถจึงวิ่งโค้งไปทางซ้าย รัศมีโค้ง v/ω = 0.75 m

รถ**ไม่ใช่ล้อ omni** ล้อขับยึดพื้นทุกทิศ จึงเลื่อนไปด้านข้างตรง ๆ ไม่ได้ (ไม่มี v_y ในสมการ) ล้อหลังไม่มีมอเตอร์ และตั้ง μ ต่ำให้ไถลได้เหมือนล้อ caster ของรถเข็น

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

ผู้ใช้ รถ และคนเดินสุ่มทุกคนมี plugin `OdometryPublisher` ส่ง pose จริงในพิกัด world (`/<ชื่อ model>/ground_truth`) ใช้จำลอง UWB ใช้ให้คนเดินสุ่มรู้ว่าคนอื่นอยู่ตรงไหน และใช้วัดผล

### 4.4 ห้อง (`supermarket.sdf`)

แผนที่นี้มาจากโปรเจกต์ต้นฉบับ ([ที่มา](#ที่มาของโค้ดตั้งต้น)) ใช้ตามเดิมโดยไม่ได้แก้

<p align="center"><img src="docs/media/world_map.png" width="900" alt="Supermarket world map"></p>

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

---

## 5. Controller

ใช้ **P-control บน kinematic model** และให้รถ**วิ่งตามรอยทางที่ผู้ใช้เดินผ่าน** (breadcrumb / carrot following) ไม่ได้ใช้ MPC เพราะรถวิ่งช้า (≤ 0.8 m/s) และเป้าหมายคือคนที่เคลื่อนที่ตลอด สิ่งที่ยากกว่าคือการได้ตำแหน่งคนที่นิ่งพอจาก UWB ที่มี noise และการไม่ชนชั้นวางกับคนอื่น

> **ไม่มีแผนที่และไม่มี path planner** — รถไม่รู้ว่าชั้นวางอยู่ตรงไหนล่วงหน้า แต่ใช้ทางที่ผู้ใช้เพิ่งเดินผ่านเป็นเส้นทาง เพราะทางที่คนเดินผ่านได้ รถที่ตามห่างแค่ 1–2 m ก็มักผ่านได้ ถ้าวิ่งตรงเข้าหาผู้ใช้ (`follower:=direct`) รถจะตัดมุมเข้าหัวชั้นวางตอนผู้ใช้เลี้ยว ([ผลเทียบในข้อ 6](#6-ผลการทดสอบ)) ส่วนสิ่งที่ไม่ได้อยู่บนรอยทาง เช่น คนเดินตัดหน้า ใช้ LiDAR ตัดสินทุกรอบ

### ภาพรวม: จากการออกแบบถึงคำสั่งล้อ

<p align="center"><img src="docs/media/design_flow.png" width="900" alt="Design → model → control flow"></p>

| ขั้น | ทำอะไร | สมการหลัก |
|---|---|---|
| 1. Design | กำหนดขนาดรถ ล้อ ตำแหน่ง sensor และขนาดคนกับห้อง (ข้อ 4) | — |
| 2. Model | รถเป็น differential drive (unicycle) ส่วน UWB วัดระยะจากคนถึง anchor แต่ละตัว มี bias และ noise | $\dot x = v\cos\psi,\ \dot y = v\sin\psi,\ \dot\psi = \omega$ และ $d_i = \lVert \mathbf p - \mathbf a_i \rVert + 0.02 + n_i$ |
| 3. Estimation | ได้ระยะ 4 ค่า แก้หาตำแหน่งคนด้วย least squares แปลงเข้าพิกัด odom แล้วกรองด้วย Kalman | $\mathbf z = (A^TA)^{-1}A^T\mathbf b$, $K = P^-(P^-+R)^{-1}$ |
| 4. Follow | เก็บรอยทาง เล็งจุดบนรอยทางที่ห่างออกไป 0.8 m แล้วใช้ P-control | $v = \min(0.8,\ 0.6(L-1))\max(0,\cos\alpha)$, $\omega = 1.5\alpha$ |
| 5. Avoid | ชะลอเมื่อมีคนหรือของอยู่ข้างหน้า หยุดรอ แล้วค่อยหลบ | $v' = (1-\lambda)v$, $\omega' = (1-\lambda)\omega + 1.8\lambda s$ |
| 6. Safety | ลดความเร็วตามระยะที่ใกล้ที่สุดจากทุกเซนเซอร์ | $v_{out} = k(r_{min})\,v'$ |

คำสั่ง `/cmd_vel` ออกไปหมุนล้อใน Gazebo ตำแหน่งรถกับคนจึงเปลี่ยน แล้ววนกลับไปขั้น 2 ใหม่ทุก 0.05 s ขั้น 3–5 อยู่ใน [`follow_me_breadcrumb_node.py`](packages/smart_cart_behaviour/smart_cart_behaviour/follow_me_breadcrumb_node.py) ขั้น 6 อยู่ใน [`obstacle_stop_node.py`](packages/smart_cart_behaviour/smart_cart_behaviour/obstacle_stop_node.py)

### 5.1 หาตำแหน่งผู้ใช้: trilateration + Kalman filter

**Trilateration** — เอาสมการวงกลมของ anchor 0 ไปลบกับ anchor 1–3 จะได้สมการเชิงเส้น 3 สมการ แล้วแก้ด้วย least squares ได้ตำแหน่งผู้ใช้ `z` ในพิกัดรถ

```
2(x_i − x_0)·p_x + 2(y_i − y_0)·p_y = d_0² − d_i² − x_0² + x_i² − y_0² + y_i²     i = 1, 2, 3
```

`(x_i, y_i)` คือตำแหน่ง anchor ตัวที่ i, `d_i` คือระยะที่วัดได้ และ `(p_x, p_y)` คือตำแหน่งผู้ใช้ที่ต้องการหา เขียนเป็นเมทริกซ์ได้ `A·p = b` (A มี 3 แถว 2 คอลัมน์) แล้วแก้ด้วย least squares `p = (AᵀA)⁻¹Aᵀb` ซึ่งเลือกจุดที่ผิดจากทั้ง 3 สมการน้อยที่สุดเมื่อมี noise

<p align="center"><img src="docs/media/eq_trilateration.png" width="720" alt="Trilateration example"></p>

**ตัวอย่าง** (ไม่มี noise) — ผู้ใช้อยู่ที่ (2.0, 0.5) m anchor วัดได้ d = (1.702, 1.832, 2.336, 2.432) m แทนค่าได้

```
แถว 1 (a1):   0.00·p_x − 0.92·p_y = −0.46
แถว 2 (a2):  −1.28·p_x + 0.00·p_y = −2.56
แถว 3 (a3):  −1.28·p_x − 0.92·p_y = −3.02     →   p = (2.00, 0.50)  ตรงกับตำแหน่งจริง
```

**แปลงเข้าพิกัด odom** — `z_odom = c + R(ψ)·z` โดย `c, ψ` คือตำแหน่งและมุมของรถจาก `/odom` ในพิกัดนี้ผู้ใช้ขยับแค่ประมาณ 0.03 m ต่อรอบ ส่วนในพิกัดรถ ผู้ใช้จะเหวี่ยงไปทั้งตัวทุกครั้งที่รถเลี้ยว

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

<p align="center"><img src="docs/media/eq_kalman.png" width="720" alt="Kalman filter example"></p>

ทดสอบ offline ที่ระยะ 3 m ค่าคลาดเคลื่อนลดจาก 0.30 m (กรองในพิกัดรถ, Q = 0.05) เหลือ 0.17 m (rms) ช่วง 20 รอบแรก (1 s) รถจะหยุดนิ่งรอให้ filter นิ่งก่อน

### 5.2 ตามรอยทางของผู้ใช้ (20 Hz)

**เก็บรอยทาง** — วางจุด (crumb) ที่ตำแหน่งผู้ใช้ทุกครั้งที่ห่างจาก 5 จุดล่าสุดเกิน 0.4 m ข้อนี้กันไม่ให้ noise ตอนผู้ใช้ยืนนิ่งกองจุดซ้อนกันเป็นซิกแซก จุดที่รถผ่านไปแล้ว (เข้าใกล้กว่า 0.35 m หรือเลยไปตามแนวรอยทาง) จะถูกลบ เส้นทางที่ใช้คือ รถ → crumb ที่เหลือ → ผู้ใช้ ยาว `L`

**กฎการขับ** — ให้ `t` เป็นจุดบนเส้นทางที่ห่างจากรถ 0.8 m (carrot) และ `α = atan2(t_y, t_x)` เป็นมุมของจุดนั้นเทียบกับหน้ารถ

```
v = min(0.8, 0.6·(L − 1.0)) · max(0, cos α)        ถ้า L − 1.0 > 0.15  ไม่อย่างนั้น v = 0
ω = 1.5·α                                           (จำกัด ±1.2 rad/s)
v ≤ 0.8 / κ ,   κ = 2|p_y| / d²                    ความโค้งไปยังจุดที่ 0.8 m และ 1.6 m บนเส้นทาง
v ≤ √(2·0.5·(d − 1.1))                              d = ระยะตรงถึงผู้ใช้
```

| ตัวแปร | ความหมาย |
|---|---|
| `L` | ความยาวเส้นทาง รถ → crumb → ผู้ใช้ [m] |
| `d` | ระยะตรงจากรถถึงผู้ใช้ [m] |
| `t = (t_x, t_y)` | จุด carrot บนเส้นทาง ห่างจากรถ 0.8 m (วัดตามเส้นทาง) ในพิกัดรถ |
| `α` | มุมของ carrot เทียบกับหน้ารถ [rad] |
| `κ` | ความโค้งของเส้นทางไปยังจุดข้างหน้า = 1/รัศมีโค้ง [1/m] `p_y` คือระยะด้านข้างของจุดนั้น |
| `0.6`, `1.5` | gain ของความเร็วเดินหน้าและความเร็วเลี้ยว |
| `1.0` | ระยะเป้าหมาย [m] ถ้า `L − 1.0` ไม่เกิน 0.15 m ถือว่าถึงแล้ว (deadband) |

<p align="center"><img src="docs/media/eq_carrot.png" width="720" alt="Carrot on the trail example"></p>

**ตัวอย่าง** (รูปด้านบน) — ผู้ใช้เลี้ยวซ้ายอ้อมหัวชั้นวาง เส้นตรงจากรถถึงผู้ใช้จะชนชั้นวาง แต่ carrot อยู่บนรอยทางที่ผู้ใช้เดินจริง
1. L = 2.40 m และ α = 0.38 rad (22°)
2. ตามกฎ P: min(0.8, 0.6 × 1.40) × cos 22° = 0.8 × 0.93 = 0.74 m/s
3. จำกัดตามความโค้ง: κ = 0.93 1/m → v ≤ 0.8 / 0.93 = 0.86 m/s (ยังไม่บังคับ)
4. จำกัดตามระยะเบรก: d = 2.21 m → v ≤ √(2 × 0.5 × 1.11) = 1.05 m/s (ยังไม่บังคับ)
5. ได้ v = 0.74 m/s (ค่าที่น้อยที่สุด) และ ω = 1.5 × 0.38 = 0.57 rad/s

<p align="center"><img src="docs/media/eq_speed.png" width="720" alt="Speed against distance"></p>

รูปบนเป็นความเร็วเดินหน้าเมื่อเดินทางตรง (L = d) ไกลกว่า 2.33 m วิ่งเต็ม 0.8 m/s ที่ 2.0 m ได้ 0.6 m/s ที่ 1.6 m ได้ 0.36 m/s และหยุดเมื่อต่ำกว่า 1.2 m ถ้ารอยทางยาวกว่าระยะตรงมาก (เช่น หลังเลี้ยวโค้ง) กฎ P จะขอความเร็วสูงขึ้น แต่เส้นจำกัดระยะเบรก (เส้นประสีฟ้า) จะยังคุมไว้

- **พจน์ `cos α`**: รถเดินหน้าเต็มที่เมื่อ carrot อยู่ตรงหน้า และหมุนอยู่กับที่เมื่อ carrot อยู่ด้านข้างหรือด้านหลัง
- **จำกัดตามความโค้ง**: ชะลอก่อนเข้าโค้ง ให้ v·κ ไม่เกิน 0.8 rad/s เหลือ ω อีก 0.4 rad/s ไว้แก้ความคลาด
- **จำกัดตามระยะเบรก**: รอยทางอาจยาวกว่าระยะตรงหลังผ่านโค้ง ถ้าใช้ `L` อย่างเดียวรถจะวิ่งเร็วเข้าหาผู้ใช้ เงื่อนไขนี้ทำให้รถเบรกที่ 0.5 m/s² ไปหยุดที่ 1.1 m ได้เสมอ (`DiffDrive` เบรกได้ 1.0 m/s²)
- **หยุดรอแบบ hysteresis**: ถ้า d < 1.2 m รถจะหยุด และออกตัวใหม่เมื่อ d > 1.6 m กันรถกระตุกตรงขอบเพราะ noise

### 5.3 หลบสิ่งกีดขวางด้วย LiDAR

ก่อนใช้ข้อมูล LiDAR จะตัดจุดที่อยู่ในกรอบตัวรถ (0.80 × 0.60 m) ออก เพราะ LiDAR ยิงโดนโครงรถและเสา anchor ของตัวเอง และตัดจุดในรัศมี 0.45 m รอบผู้ใช้ออก ผู้ใช้จะได้ไม่ถูกนับเป็นสิ่งกีดขวาง

"ด้านหน้า" (`r_f`) คือระยะที่ใกล้ที่สุดในช่องกว้างเท่ารถบวก 10 cm (|y| < 0.35 m) ไม่ใช่กรวยองศา หัวชั้นวางที่อยู่ข้างช่องแคบจะได้ไม่ถูกนับว่าขวางหน้า

| เงื่อนไข | การทำงาน |
|---|---|
| ภายใน 1.5 m หน้ากันชน กว้าง ±0.8 m มีของในช่องหน้ารถ, ก้อนขนาดคน (< 0.7 m) หรือของที่ขยับไปจาก 1 s ก่อน | จำกัด v ≤ 0.3 m/s ชั้นวางยาวที่อยู่นิ่งข้างทางเดินไม่นับ รถจึงไม่ช้าตลอดทางเดินแคบ |
| `r_f` ≥ 1.0 m | ขับตาม 5.2 |
| 0.6 ≤ `r_f` < 1.0 m | λ = 1 − (r_f − 0.6)/0.4 ยิ่งใกล้ยิ่งลด v และเลี้ยวไปฝั่งรอยทาง (`s`) มากขึ้น |
| `r_f` < 0.6 m | **หยุดรอ 2 s** ก่อน (คนเดินผ่านมักพ้นไปเอง และการหมุนอยู่กับที่จะเหวี่ยงมุมรถเข้าหาคน) ถ้ายังขวางอยู่ หมุนไปฝั่งรอยทางจนช่องหน้าโล่งถึง 1.0 m |
| ด้านข้างครึ่งหน้าของรถห่างของน้อยกว่า 0.12 m | เลี้ยวออกและลดความเร็ว (รถหมุนรอบเพลาหน้า ครึ่งหน้าจึงเป็นส่วนที่เฉี่ยว) |

<p align="center"><img src="docs/media/eq_lidar_zones.png" width="900" alt="LiDAR zones of the follow node and the safety layer"></p>

| ตัวแปร | ความหมาย |
|---|---|
| `r_f` | ระยะจาก LiDAR ถึงจุดที่ใกล้ที่สุดในช่องหน้ารถ [m] |
| `λ` | น้ำหนักการหลบ 0 ที่ r_f = 1.0 m ถึง 1 ที่ r_f = 0.6 m |
| `s` | ทิศที่จะหลบ +1 = ซ้าย, −1 = ขวา ตามฝั่งที่รอยทางไป (ถ้ารอยทางตรง ใช้ฝั่งที่โล่งกว่า) |
| `v, ω` | คำสั่งจากข้อ 5.2 / `v', ω'` คำสั่งหลังผสมการหลบ |

```
λ  = 1 − (r_f − 0.6) / 0.4
v' = (1 − λ)·v
ω' = (1 − λ)·ω + 1.8·λ·s
```

**ตัวอย่าง** — ของอยู่ห่าง r_f = 0.8 m ได้ λ = 1 − 0.2/0.4 = 0.5 ถ้าข้อ 5.2 สั่ง v = 0.74, ω = 0.57 และรอยทางไปทางซ้าย (s = +1) จะได้ v' = 0.37 m/s และ ω' = 0.29 + 0.90 = 1.19 rad/s รถช้าลงครึ่งหนึ่งและเลี้ยวซ้ายแรงขึ้น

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

ให้ `r` เป็นระยะที่ใกล้ที่สุด และ `k` เป็นตัวคูณจากตาราง: `v_out = k·v'`, `ω_out = k·ω'` (ยกเว้นใกล้กว่า 0.40 m ที่ ω ผ่านเต็ม และถอยหลังได้)

**ตัวอย่าง** — follow node สั่ง 0.60 m/s แต่ ultrasonic เห็นของที่ 0.70 m (LiDAR เห็นโล่ง) ใช้ค่าที่ใกล้กว่าคือ 0.70 m ได้ k = 0.5 ล้อจึงได้รับ 0.30 m/s

แต่ละเซนเซอร์เก็บค่าของตัวเองแยกกัน ถ้า LiDAR เงียบนานกว่า 0.5 s รถจะหยุดไว้ก่อน ส่วน ultrasonic ที่ข้อมูลเก่าจะไม่ถูกนำมาใช้ คำสั่งจากโหมด FOLLOW และ MANUAL ผ่านชั้นนี้ทั้งคู่

คำสั่งล่าสุดจะถูกตรวจซ้ำทุก 0.05 s ไม่ใช่แค่ตอนมีคำสั่งใหม่ เพราะ `DiffDrive` ใช้คำสั่งล่าสุดไปเรื่อย ๆ คำสั่งที่ส่งมาครั้งเดียว (เช่น กดปุ่มเดินหน้า) จึงต้องถูกตัดได้เมื่อมีของเข้าใกล้ภายหลัง ถ้าไม่มีคำสั่งใหม่เกิน 1 s รถจะหยุด

### 5.5 โหมดและ watchdog (`navigation_node`)

State machine 4 สถานะ `IDLE / FOLLOW / STOP / MANUAL` เปลี่ยนตามปุ่มรีโมต (MANUAL สั่งจาก `cart_teleop_node`) ส่งโหมดออกทันทีที่เปลี่ยนและซ้ำทุก 0.5 s ใน IDLE และ STOP จะส่งความเร็ว 0 ใน FOLLOW ถ้าไม่ได้ยิน UWB นานกว่า 5 s จะกลับเป็น IDLE เอง

### 5.6 แบบเดิม: วิ่งตรงเข้าหาผู้ใช้ (`follower:=direct`)

[`follow_me_node.py`](packages/smart_cart_behaviour/smart_cart_behaviour/follow_me_node.py) คือ controller ของโค้ดตั้งต้น (แก้บั๊กแล้ว) เก็บไว้เทียบผล ใช้ Kalman ในพิกัดรถ (Q = 0.05) และขับเข้าหาผู้ใช้โดยตรง

```
v = min(0.8, 0.6·(d − 1.0)) · max(0, cos θ)      θ = atan2(p_y, p_x)
ω = clamp(0.6·θ, ±1.2)                           ถ้า |θ| ≥ 0.25 rad
```

LiDAR ใช้กรวยด้านหน้า ±40° ตัดจุดที่ชนตัวรถและตัวผู้ใช้ออกแล้ว แต่ไม่มี caution zone และไม่รอก่อนหมุน ในทางตรงทำงานได้ดีพอ ๆ กัน แต่ตอนผู้ใช้เลี้ยวอ้อมหัวชั้นวาง รถจะตัดมุมเข้าหาชั้นวาง

---

## 6. ผลการทดสอบ

ทดสอบบน Gazebo แบบ headless ด้วยสคริปต์ใน [`scripts/experiments/`](scripts/experiments/) แต่ละรอบเปิด sim ใหม่ ให้ผู้ใช้เดินตาม waypoint แล้ววัดทุกค่าจาก ground truth ของ Gazebo (ไม่ใช่ odom ของรถ) ผลทั้งหมดในข้อนี้มาจากโค้ดเวอร์ชันปัจจุบัน

| ฉาก | ผู้ใช้เดินอย่างไร |
|---|---|
| `uturn` | เดินตามทางเดินกลาง เลี้ยวซ้ายเข้าช่องกว้าง 1.5 m ระหว่างชั้นวาง A กับ B แล้วย้อนกลับมาทางเดินด้านบน (เลี้ยวห่างหัวชั้นวาง A 0.75 m) |
| `tight` | เหมือน `uturn` แต่เลี้ยวชิดหัวชั้นวาง A (ห่าง 0.35 m) และเดินกลับห่างชั้นวางแค่ 0.47 m |
| `crossing` | เดินตรงตามทางเดินกลาง พอผู้ใช้เดินผ่าน x = 3.2 m ไป คนเดินสุ่มคนหนึ่งจะเดินตัดทางระหว่างผู้ใช้กับรถ |

### 6.1 ตามรอยทาง (breadcrumb) กับวิ่งตรงเข้าหาผู้ใช้ (direct)

<p align="center"><img src="docs/media/follower_compare_tight_norandom.png" width="900" alt="direct vs breadcrumb, tight corner"></p>

ฉาก `tight` ไม่มีคนเดินสุ่ม: แบบ direct (ซ้าย) ตัดมุมเข้าหาผู้ใช้จนชนหัวชั้นวาง A ฝั่งขวา (ระยะห่าง 0 m นาน 1.1 s) ส่วน breadcrumb (ขวา) เลี้ยวตามทางที่ผู้ใช้เดิน ห่างชั้นวางอย่างน้อย 0.28 m ในฉาก `uturn` ที่มุมกว้างกว่า ทั้งสองแบบผ่านได้โดยไม่ชน ([รูป](docs/media/follower_compare_uturn_norandom.png))

### 6.2 คนเดินตัดหน้า

<p align="center"><img src="docs/media/follower_compare_crossing.png" width="560" alt="pedestrian crossing between user and cart"></p>

รถเห็นคนที่เดินเข้ามาในโซนด้านหน้าแล้วชะลอเหลือ 0.3 m/s ถ้าคนเข้ามาในช่องหน้ารถใกล้กว่า 0.6 m รถจะหยุดรอก่อน แล้วตามผู้ใช้ต่อเมื่อทางโล่ง ทดสอบ 5 รอบ ไม่ชนเลยสักรอบ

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

### 6.4 สัญญาณ UWB หาย

`compare_followers.py --route tight --no-random --dropout <วินาที>` ตัดสัญญาณ UWB ตอนผู้ใช้เดินถึง y = 1.0 m คือกำลังจะเลี้ยวอ้อมหัวชั้นวาง A ระหว่างที่สัญญาณหาย ผู้ใช้เดินต่อ รถหยุดหลังสัญญาณหาย 1 s และเมื่อสัญญาณกลับมา ค่าจาก Kalman จะค่อย ๆ ไหลไปหาตำแหน่งใหม่

| สัญญาณหาย | ตามทัน | หยุดห่าง (m) | ใกล้ชั้นวางสุด (m) |
|---|---|---|---|
| 3 s (2 รอบ) | 2/2 | 1.13, 1.45 | 0.17–0.22 |
| 4 s (2 รอบ) | 0/2 | 1.83, 2.16 | 0.09–0.11 |

<p align="center"><img src="docs/media/follower_compare_tight_norandom_dropout.png" width="560" alt="UWB lost for 4 s at the corner"></p>

ไม่ชนชั้นวาง แต่ถ้าสัญญาณหาย 4 s ตรงหัวมุม รถเฉียดชั้นวางใกล้ขึ้นมาก และตามไม่ทันก่อนจบการทดสอบ เพราะช่วงที่ไม่มีสัญญาณไม่มีรอยทาง รอยทางจึงต่อเป็นเส้นตรงตัดมุมชั้นวาง

ลองแก้ด้วยการรีเซ็ต Kalman ทันทีที่สัญญาณกลับมา (ให้ตำแหน่งกระโดดไปจุดใหม่ ไม่ไหล) ผลแย่ลง ตามทัน 0/4 รอบ รอบ 4 s รถไปติดหมุนอยู่ในช่องระหว่างชั้นวาง A กับ B นาน 9 s เพราะรอยทางกลายเป็นเส้นตรงตัดหัวชั้นวางทันที จึงไม่ได้ใช้วิธีนี้

### 6.5 ปุ่มรีโมตและกรณีอื่น

| การทดสอบ | ผล |
|---|---|
| กด STOP ขณะรถวิ่ง 0.53 m/s ([`check_modes.py`](scripts/experiments/check_modes.py)) | `/cmd_vel` เป็น 0 ภายใน 1 ms แล้วไม่ขยับเลยตลอด 4 s ที่ผู้ใช้เดินออกไป |
| กด FOLLOW อีกครั้ง | ตามทันและหยุดห่าง 1.13 m ภายใน 12 s |
| กด IDLE | รถไม่ขยับ ขณะที่ผู้ใช้เดินออกไป 2.2 m |
| ผู้ใช้อยู่ด้านหลังหรือด้านข้าง | v = 0 รถหมุนอยู่กับที่ ไม่วิ่งหนี (พจน์ `cos α` ในข้อ 5.2) |
| LiDAR เห็นของที่ 0.3 m แต่ ultrasonic เห็นโล่ง 2 m | ยังห้ามเดินหน้า (unit test) |
| LiDAR หยุดส่งข้อมูลเกิน 0.5 s | รถหยุด (unit test) |
| ล้อไถลข้างตอนเลี้ยวที่ 0.8 m/s, 1.2 rad/s ([`measure_slip.py`](scripts/experiments/measure_slip.py)) | ≤ 0.022 m/s (ข้อ 4.2) |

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
| `smart_cart_behaviour` | ament_python | `follow_me_breadcrumb_node`, `follow_me_node`, `obstacle_stop_node`, node teleop, คนเดินสุ่ม, launch file หลัก และ unit test |

### Nodes

| Node | หน้าที่ |
|---|---|
| `navigation_node` | state machine ของโหมด (IDLE/FOLLOW/STOP/MANUAL), ส่งความเร็ว 0 ตอน IDLE/STOP, watchdog ของ UWB |
| `uwb_simulator_node` | จำลองระยะ UWB ตาม [ข้อ 4.5](#45-model-ของการวัด-uwb) และแสดง marker ใน RViz |
| `follow_me_breadcrumb_node` | trilateration, Kalman filter, ตามรอยทาง และหลบสิ่งกีดขวาง ([ข้อ 5.1–5.3](#5-controller)) ค่าเริ่มต้นของ launch |
| `follow_me_node` | controller แบบวิ่งตรงเข้าหาผู้ใช้ ([ข้อ 5.6](#56-แบบเดิม-วิ่งตรงเข้าหาผู้ใช้-followerdirect)) เปิดแทนเมื่อ `follower:=direct` |
| `obstacle_stop_node` | safety layer ก่อนถึงล้อ ([ข้อ 5.4](#54-safety-layer-obstacle_stop_node)) |
| `teleop_person_node` | คีย์บอร์ดบังคับผู้ใช้ และปุ่มรีโมต 1/2/3 |
| `random_person_node` ×3 | คนเดินสุ่ม หลบผนัง ชั้นวาง รถ ผู้ใช้ และกันเอง |
| `cart_teleop_node` | ขับรถเองในโหมด MANUAL ผ่าน safety ไม่ได้เปิดใน launch |

### Topics

| Topic | Type | ผู้ส่ง → ผู้รับ |
|---|---|---|
| `/nav/mode_cmd` | `std_msgs/msg/String` | teleop_person_node → navigation_node |
| `/nav/mode_cmd` (MANUAL/IDLE) | `std_msgs/msg/String` | cart_teleop_node → navigation_node |
| `/nav/current_mode` | `std_msgs/msg/String` | navigation_node → follow node |
| `/nav/status` | `std_msgs/msg/String` | navigation_node → ผู้ใช้ |
| `/uwb/distances` | `std_msgs/msg/Float32MultiArray` | uwb_simulator_node → follow node, navigation_node |
| `/uwb/markers` | `visualization_msgs/msg/MarkerArray` | uwb_simulator_node → RViz |
| `/cmd_vel_raw` | `geometry_msgs/msg/Twist` | follow node, cart_teleop_node, navigation_node → obstacle_stop_node |
| `/follow/breadcrumbs` | `visualization_msgs/msg/Marker` | follow_me_breadcrumb_node → RViz |
| `/cmd_vel` | `geometry_msgs/msg/Twist` | obstacle_stop_node → Gazebo (DiffDrive ของรถ) |
| `/scan` | `sensor_msgs/msg/LaserScan` | Gazebo → follow node, obstacle_stop_node |
| `/ultrasonic/left`, `/ultrasonic/right` | `sensor_msgs/msg/LaserScan` | Gazebo → obstacle_stop_node |
| `/odom` | `nav_msgs/msg/Odometry` | Gazebo → follow_me_breadcrumb_node, navigation_node, uwb_simulator_node |
| `/smart_cart/ground_truth`, `/person/ground_truth` | `nav_msgs/msg/Odometry` | Gazebo → uwb_simulator_node, random_person_node |
| `/person/cmd_vel` | `geometry_msgs/msg/Twist` | teleop_person_node → Gazebo |
| `/person/odom` | `nav_msgs/msg/Odometry` | Gazebo → teleop_person_node, uwb_simulator_node |
| `/random_person{,_2,_3}/cmd_vel`, `/…/ground_truth` | `Twist`, `Odometry` | random_person_node ↔ Gazebo |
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
| controller | วิ่งตรงเข้าหาผู้ใช้ ตอนผู้ใช้เลี้ยวอ้อมหัวชั้นวาง รถตัดมุมเข้าชั้นวาง | เขียน `follow_me_breadcrumb_node` ใหม่ ตามรอยทางผู้ใช้ ชะลอตามความโค้งและระยะเบรก ชะลอเมื่อมีคนข้างหน้า หยุดรอก่อนหมุนหลบ (ข้อ 5.2–5.3) และใช้เป็นค่าเริ่มต้น |
| `random_person_node.py` | คิดตำแหน่งตัวเองและคนอื่นจาก odom บวกตำแหน่งเกิดในตาราง แต่ตารางไม่ตรงกับ launch (ตารางบอกรถอยู่ที่ (0, 0) จริงอยู่ที่ (−8, 0)) จึงหลบผิดที่ | ใช้ ground truth ของทุกคน และหลบคนเดินสุ่มด้วยกันเอง |
| `cart_teleop_node.py` | ส่ง `/cmd_vel` ตรง ไม่ผ่าน safety และชนกับคำสั่งของโหมดอื่น | ส่ง `/cmd_vel_raw` ผ่าน safety ซ้ำทุก 0.1 s ระหว่างอยู่ในโหมด MANUAL ปุ่ม STOP จากรีโมตยังหยุดรถได้ |
| `obstacle_stop_node.py` | ตรวจระยะเฉพาะตอนมีคำสั่งเข้ามา กดเดินหน้าครั้งเดียวรถจะวิ่งชนผู้ใช้ (เจอตอนอัดวิดีโอ) และเมื่อใกล้ของกว่า 0.4 m ถอยหลังก็ไม่ได้ | ตรวจคำสั่งล่าสุดซ้ำทุก 0.05 s หยุดเมื่อไม่มีคำสั่งใหม่เกิน 1 s และให้ถอยหลังได้เสมอ |
| `person_tf_corrector_node.py` | node แก้ TF ของผู้ใช้ ไม่ได้เปิดใน launch | ลบออก ใช้ ground truth แทน |
| `ros_gz_bridge.yaml` | ไม่มี `/clock` node ที่ตั้ง `use_sim_time` จึงไม่มีนาฬิกา | เพิ่ม `/clock` และ topic ground truth ของทุก model |
| `start_all.launch.py` | เปิดได้แต่แบบมีหน้าต่าง | เพิ่ม argument `gui`, `follower`, `random_people` |
| การทดสอบ | ไม่มี | unit test 19 ข้อ ([`test_follow_logic.py`](packages/smart_cart_behaviour/test/test_follow_logic.py)) และสคริปต์ทดสอบใน sim ที่วัดจาก ground truth (ข้อ 6) |
| `package.xml` | ขาด dependency | เพิ่มให้ครบ |
| ทั้ง repository | มี `__pycache__`, ไฟล์ `* copy.*`, `follow_me_node-1.py` ค้างอยู่ ตำแหน่ง anchor ประกาศซ้ำ 2 ที่ | ลบไฟล์ที่ไม่ใช้ ย้ายตำแหน่ง anchor ไปไว้ที่เดียว |
| เอกสาร | — | README, วิดีโอ, รูปขนาด และผัง architecture ทำใหม่ทั้งหมดจากโค้ดปัจจุบัน |

### ปัญหาที่ยังติดอยู่

| # | ปัญหา | เกิดเมื่อไร | ผลที่วัดได้ | สาเหตุ / สิ่งที่ลองแล้ว |
|---|---|---|---|---|
| 1 | สัญญาณ UWB หายตอนผู้ใช้เลี้ยวอ้อมชั้นวาง | หายนาน 4 s ตรงหัวมุม | ตามไม่ทัน 2/2 รอบ เฉียดชั้นวางเหลือ 0.09–0.11 m ไม่ชน ([ข้อ 6.4](#64-สัญญาณ-uwb-หาย)) | ช่วงที่ไม่มีสัญญาณไม่มีรอยทาง เส้นทางจึงต่อตรงตัดมุม ลองรีเซ็ต Kalman แล้วแย่ลง (0/4) จึงไม่ใช้ |
| 2 | รถชะลอเหลือ 0.3 m/s ตอนผ่านปลายชั้นวาง | ทางเดินแคบ มีปลายชั้นวางสั้น ๆ ข้างทาง | มุมแคบตามไม่ทัน 1 ใน 3 รอบ (หยุดห่าง 1.61 m เกินเกณฑ์ 1 cm) | caution zone แยกของชิ้นเล็กที่อยู่นิ่งกับคนที่ยืนนิ่งไม่ได้ เลือกชะลอไว้ก่อนเพื่อความปลอดภัย |
| 3 | ตำแหน่งผู้ใช้ตามหลังตอนเดิน | ผู้ใช้เดิน 0.6 m/s | ค่าที่กรองแล้วตามหลังประมาณ 0.2 m | Kalman เป็น random walk ไม่มีความเร็วใน state |
| 4 | รอยทางเพี้ยนถ้าล้อลื่น | รถชนหรือล้อลื่นมาก | ยังไม่ได้วัด | รอยทางเก็บในพิกัด odom ที่ได้จากการนับรอบล้อ |
| 5 | ไม่มีเซนเซอร์ด้านหลัง | ถอยหลังในโหมด MANUAL | — | safety ปล่อยให้ถอยเสมอ ผู้ขับต้องดูด้านหลังเอง |

### สิ่งที่ยังควรทำต่อ

- มีแผนที่ชั้นวางแล้วหาเส้นทางอ้อม (path planning) ช่วงที่สัญญาณหาย แก้ปัญหาข้อ 1
- เพิ่มความเร็วเข้าไปใน state ของ Kalman แก้ปัญหาข้อ 3 และรวม IMU หรือทำ localization แก้ปัญหาข้อ 4
- ค่าที่ใช้จูนยังเป็นค่าคงที่ในโค้ด ควรย้ายไปเป็น ROS parameter
- launch ใช้เวลาหน่วงคงที่ ถ้าเครื่องช้าอาจ spawn ไม่ทัน
- flake8 ยังแจ้งเตือนเรื่อง style หลายจุด

---

## 9. การสร้างวิดีโอ รูป และผังใหม่

```bash
# วิดีโอ 6 ตอน เปิด sim เองทีละตอน ใช้เวลาประมาณ 8 นาที → docs/media/demo.mp4 และ demo.webp
python3 scripts/demo/record_demo.py
python3 scripts/demo/record_demo.py blocked     # อัดใหม่เฉพาะตอนเดียวแล้วต่อรวมใหม่

# รูปขนาดรถและห้อง (อ่านจาก URDF/SDF) → docs/media/cart_dimensions.png, world_map.png
python3 docs/figures/make_figures.py

# diagram ขั้นตอน design → model → control → docs/media/design_flow.png
python3 docs/figures/make_design_flow.py

# รูปตัวอย่างสมการในข้อ 5 (ค่าอ่านจากค่าคงที่ในโค้ด) → docs/media/eq_*.png
python3 docs/figures/make_equation_figures.py

# ทดสอบใน sim (ข้อ 6) แต่ละรอบเปิด sim ใหม่เอง รอบละประมาณ 1.5 นาที
#   → docs/media/follower_compare_<route>[_norandom].png และตารางผล
python3 scripts/experiments/compare_followers.py --route tight --no-random   # direct กับ breadcrumb
python3 scripts/experiments/compare_followers.py --route uturn --no-random
python3 scripts/experiments/compare_followers.py --route crossing breadcrumb  # คนเดินตัดหน้า
python3 scripts/experiments/check_modes.py                                   # ปุ่ม STOP/FOLLOW/IDLE
python3 scripts/experiments/measure_slip.py                                  # ล้อไถลหรือไม่ (ข้อ 4.2)

# unit test (ไม่ต้องเปิด sim)
python3 -m pytest packages/smart_cart_behaviour/test/test_follow_logic.py

# ผัง architecture → Presentation/Smart_Cart_Architecture_A4.pdf, docs/media/architecture.png, .rosdiag.json
python3 docs/architecture/make_architecture.py
```

`record_demo.py` จะ spawn กล้องมุมบน ([`demo_camera.sdf`](scripts/demo/demo_camera.sdf)) ให้ผู้ใช้เดินตาม waypoint ที่กำหนด กดปุ่มโหมดตามจังหวะ ตอน MANUAL จะเปิด `cart_teleop_node` ตัวจริงแล้วพิมพ์ปุ่มผ่าน pty ส่วนตอนคนตัดหน้าจะควบคุม `random_person_3` เอง แล้วเขียนข้อความทับบนทุกเฟรม ถ้าแก้โค้ด node ต้องแก้รายการ `NODES` ใน `make_architecture.py` ให้ตรงด้วย

---

## 10. เอกสารอื่น ๆ

| เอกสาร | เนื้อหา |
|---|---|
| [Presentation/Smart_Cart_Architecture_A4.pdf](Presentation/Smart_Cart_Architecture_A4.pdf) | ผัง ROS 2 ของระบบปัจจุบัน (A4) |
| [docs/architecture/architecture.rosdiag.json](docs/architecture/architecture.rosdiag.json) | ไฟล์ผังสำหรับเปิดใน [ROS2 Diagrammer](https://pboon09.github.io/ros2_diagrammer/) |
