# Smart Cart Follow-Me Robot — ROS 2 Jazzy

<p align="center">
  <img src="https://img.shields.io/badge/ROS_2-Jazzy-22314E?logo=ros&logoColor=white" alt="ROS 2 Jazzy">
  <img src="https://img.shields.io/badge/Gazebo-Harmonic-FF6600" alt="Gazebo Harmonic">
  <img src="https://img.shields.io/badge/Sensor-UWB_%2B_LiDAR-2E7D32" alt="UWB + LiDAR">
  <img src="https://img.shields.io/badge/Python-3.12-3776AB?logo=python&logoColor=white" alt="Python 3.12">
</p>

รถเข็นซื้อของในซูเปอร์มาร์เก็ตที่**เดินตามผู้ใช้เอง** (จำลองใน Gazebo) ผู้ใช้ถือ UWB tag 1 ตัว รถหาตำแหน่งผู้ใช้จาก UWB แล้ว**วิ่งตามรอยทางที่ผู้ใช้เดินผ่าน** ห่าง 1 m ใช้ LiDAR หลบคนและชั้นวาง และกดปุ่มเรียกรถมาหาจากอีกฝั่งของร้านได้ (SUMMON)

<p align="center">
  <a href="docs/media/demo.mp4"><img src="docs/media/demo.webp" width="720" alt="Demo (6x speed)"></a>
</p>

> 🎬 [วิดีโอสาธิต (5 นาที)](docs/media/demo.mp4) · [วิดีโอเทียบ P / LQR / MPC (3 นาที)](docs/media/demo_controllers.mp4) — ภาพด้านบนเร่ง 6 เท่า
>
> **ขอบเขต:** simulation เท่านั้น (Gazebo Harmonic) ไม่มี hardware จริง ผลทั้งหมดวัดจาก ground truth ของ Gazebo

README นี้เน้น**ทฤษฎีและ ROS 2**: ทำอะไร → ทำงานยังไงทีละขั้น → สมการและค่าที่จูน → node / topic / TF ส่วนวิธีติดตั้งและรันอยู่[ท้ายไฟล์ (ข้อ 8)](#8-ติดตั้งและรัน) รายละเอียดทุกการทดลอง ตารางผลเต็ม และประวัติการแก้ อยู่ใน [docs/README_full.md](docs/README_full.md)

## สารบัญ

1. [รถทำอะไรได้บ้าง](#1-รถทำอะไรได้บ้าง)
2. [ระบบทำงานยังไง ทีละขั้น](#2-ระบบทำงานยังไง-ทีละขั้น)
3. [สมการ ตัวแปร และค่าที่จูน](#3-สมการ-ตัวแปร-และค่าที่จูน)
4. [สรุป: จูนอะไรไปบ้าง](#4-สรุป-จูนอะไรไปบ้าง)
5. [ROS 2 Architecture: node, topic, service และ TF](#5-ros-2-architecture-node-topic-service-และ-tf)
6. [ผลการทดสอบ (สรุป)](#6-ผลการทดสอบ-สรุป)
7. [ข้อจำกัดที่รู้แล้ว](#7-ข้อจำกัดที่รู้แล้ว)
8. [ติดตั้งและรัน](#8-ติดตั้งและรัน)
9. [โครงสร้าง repository](#9-โครงสร้าง-repository)
10. [ผู้จัดทำและที่มา](#10-ผู้จัดทำและที่มา)

---

## 1. รถทำอะไรได้บ้าง

| ความสามารถ | สรุปสั้น ๆ |
|---|---|
| **FOLLOW** (ปุ่ม 2) | ตามผู้ใช้ห่าง 1 m **ตามรอยทาง**ที่ผู้ใช้เดิน เลี้ยวอ้อมหัวชั้นวางตามทางเดียวกับผู้ใช้ ไม่ตัดมุม |
| **SUMMON** (ปุ่ม 4) | วิ่งมาหาผู้ใช้เองจนห่าง 1 m อ้อมชั้นวางด้วย Bug algorithm โดยไม่ต้องมีแผนที่ |
| **STOP / IDLE** (ปุ่ม 1 / 3) | หยุดทันที / หยุดรอ |
| **MANUAL** | ขับเองด้วยคีย์บอร์ด (ยังผ่าน safety layer) |
| **แยกคนกับชั้นวาง** | คน → ชะลอเหลือ 0.3 m/s หรือหยุดรอ · ชั้นวาง → หลบ |
| **Safety layer** | ชั้นสุดท้ายก่อนล้อ ลดความเร็วตามระยะของที่ใกล้สุด ใช้กับทุกโหมด |
| **Watchdog** | UWB หาย 1 s หยุด, 5 s กลับ IDLE · LiDAR เงียบ 0.5 s หยุดนิ่ง · `navigation_node` ล่ม 1.5 s follower หยุด |
| **เลือก controller** | P-control (ค่าเริ่มต้น), LQR, MPC, หรือแบบเดิมที่วิ่งตรงเข้าหาผู้ใช้ (`follower:=`) |
| **IMU + EKF** (ทางเลือก) | รวม gyro กับ wheel odometry error ตำแหน่งหลังวิ่ง 19 m ลดจาก 1.82 m เหลือ 0.02 m |

**เงื่อนไขการใช้งาน:** พื้นเรียบ 2D · ผู้ใช้ 1 คนถือ tag 1 ตัว เดินได้ถึง ~0.6 m/s · tag ห่างรถไม่เกิน 10 m · รถเร็วสุด 0.8 m/s (SUMMON 0.6 m/s) · SUMMON ทดสอบกับผู้ใช้ยืนนิ่ง (ตารางเต็มอยู่ใน [README_full](docs/README_full.md#เงื่อนไขการทำงาน))

---

## 2. ระบบทำงานยังไง ทีละขั้น

ทั้งระบบเป็นวง loop เดียวที่วนทุก **0.05 s (20 Hz)**: วัด → หาตำแหน่งผู้ใช้ → วางรอยทาง → คำนวณคำสั่ง → หลบ → safety → ล้อ → รถขยับ → วัดใหม่

```
 ┌───────────── Gazebo (รถ ผู้ใช้ ชั้นวาง) ─────────────┐
 │                                                      │
 ▼ UWB 4 ระยะ (20 Hz)            ▼ LiDAR 360 จุด (10 Hz)   ▼ wheel odom (+ IMU ถ้า ekf)
 [1] Trilateration  p = (AᵀA)⁻¹Aᵀb                     [0] ตำแหน่งรถ odom → base_link
      │ ตำแหน่งผู้ใช้ในพิกัดรถ                             │  (wheel หรือ EKF)
      ▼ แปลงเข้า odom: z = c + R(ψ)·p  ◄───────────────────┘
 [2] Kalman filter  p̂ ← p̂ + K(z − p̂)
      │ ตำแหน่งผู้ใช้ที่นิ่งแล้ว
      ├────────────────► [3] กรอง LiDAR: ตัดตัวรถ ตัดตัวผู้ใช้ (0.45 m) แยกคน/ชั้นวาง
      ▼                                     │
 [4] Breadcrumb: วาง crumb ทุก 0.4 m          │
 [5] P-control เล็ง carrot 0.8 m บนรอยทาง     │
      v = 0.6(L−1)·cos α,  ω = 1.5α           │
      ▼                                     ▼
 [6] ผสมการหลบ  v' = (1−λ)v,  ω' = (1−λ)ω + 1.8λs   + จำกัด 0.3 m/s ถ้ามีคนข้างหน้า
      │ /cmd_vel_raw
      ▼
 [7] Safety layer (obstacle_stop_node)  v_out = k(r_min)·v'
      │ /cmd_vel
      ▼
     ล้อ (DiffDrive) ──► รถขยับ ──► วนกลับไปวัดใหม่
```

<p align="center"><img src="docs/media/design_flow.png" width="820" alt="Design → model → control flow"></p>

| ขั้น | ทำอะไร | ใครทำ | สมการ |
|---|---|---|---|
| 0 | รู้ตำแหน่งรถเองจากการนับรอบล้อ (หรือ EKF รวม gyro) | Gazebo DiffDrive / `ekf_filter_node` | [3.1](#31-kinematics-ของรถ), [3.12](#312-imu--ekf) |
| 1 | UWB ได้ระยะ 4 เส้น → แก้หาตำแหน่งผู้ใช้ในพิกัดรถ | `uwb_simulator_node` → follow node | [3.2](#32-model-ของการวัด-uwb), [3.3](#33-trilateration) |
| 2 | แปลงเข้าพิกัด `odom` แล้วกรอง noise ด้วย Kalman | follow node (`person_filter.py`) | [3.4](#34-kalman-filter) |
| 3 | กรองจุด LiDAR: ตัดจุดที่โดนตัวรถ **ตัดจุดรอบตัวผู้ใช้** แยกคนกับชั้นวาง | follow node | [3.5](#35-กรอง-lidar-และแยกคนกับชั้นวาง) |
| 4–5 | เก็บรอยทางเป็น crumb แล้วเล็งจุดบนรอยทางข้างหน้า 0.8 m ด้วย P-control | follow node | [3.6](#36-breadcrumb--p-control) |
| 6 | มีของข้างหน้า: ชะลอ → หยุดรอ 2 s → หมุนหลบ | follow node | [3.7](#37-หลบสิ่งกีดขวาง) |
| 7 | ลดความเร็วตามระยะของที่ใกล้สุดจาก LiDAR + ultrasonic | `obstacle_stop_node` | [3.8](#38-safety-layer) |
| — | ทางเลือกแทนขั้น 5: LQR หรือ MPC | `follow_me_lqr_node` / `follow_me_mpc_node` | [3.9](#39-lqr-ทางเลือก), [3.10](#310-mpc-ทางเลือก) |
| — | โหมด SUMMON: วิ่งตรงหาผู้ใช้ ชนชั้นวางแล้วเลียบขอบ (Bug) | `summon_node` | [3.11](#311-summon-bug-algorithm) |

**ทำไมไม่มีแผนที่:** รถไม่รู้ล่วงหน้าว่าชั้นวางอยู่ไหน แต่ใช้ทางที่ผู้ใช้เพิ่งเดินผ่านเป็นเส้นทาง เพราะทางที่คนเดินผ่านได้ รถที่ตามห่าง 1–2 m ก็มักผ่านได้ ถ้าวิ่งตรงเข้าหาผู้ใช้ รถจะตัดมุมชนหัวชั้นวาง (ผลในข้อ 6) ส่วนของที่ไม่อยู่บนรอยทาง เช่น คนเดินตัดหน้า ใช้ LiDAR ตัดสินทุกรอบ

**ทำไม error ของ odom ไม่ทำให้ตามผิด:** UWB วัดผู้ใช้ใหม่เทียบกับตัวรถทุก 50 ms และรอยทางเก็บอยู่ใน `odom` เดียวกับผู้ใช้ error จึงหักล้างกัน EKF จึงช่วย FOLLOW ไม่มาก แต่ช่วย SUMMON ที่ต้องวิ่งไกลโดยไม่มีรอยทาง

**โหมด (`navigation_node`):** state machine `IDLE / FOLLOW / STOP / MANUAL / SUMMON` เปลี่ยนผ่าน service `/nav/set_mode` FOLLOW และ SUMMON ถูกปฏิเสธถ้าไม่ได้ยิน UWB ใน 1 s ล่าสุด และส่ง `/nav/current_mode` ซ้ำทุก 0.5 s เป็น heartbeat ให้ follower

---

## 3. สมการ ตัวแปร และค่าที่จูน

แต่ละข้อมี: สมการ → ตารางตัวแปร (ค่าจริงจากโค้ด, ชื่อในโค้ด) → **จูนอะไรไปบ้าง** ช่อง "ที่มา" บอกว่าค่ามาจากไหน: **sensor** = สเปก/การจำลองเซนเซอร์, **design** = เรขาคณิตของรถหรือหลักการ, **tuning** = จูนจากการทดลอง, **safety** = ค่าเผื่อความปลอดภัย

ค่าตัวพิมพ์เล็ก (`kp_linear`, `w_dw`, ...) เป็น ROS parameter ใน [`follower.yaml`](packages/smart_cart_behaviour/config/follower.yaml) หรือ `SUMMON_TUNING` ส่วนตัวพิมพ์ใหญ่ (`PERSON_Q`, `CRUMB_SPACING_M`, ...) เป็นค่าคงที่ในไฟล์ .py

### 3.1 Kinematics ของรถ

รถเป็น differential drive ขับด้วยล้อหน้า 2 ล้อ ล้อหลังเป็น caster controller ใช้แค่ kinematic model ส่วนแรงให้ Gazebo จำลอง

```
ẋ = v·cos ψ      ẏ = v·sin ψ      ψ̇ = ω              (x, y = กึ่งกลางเพลาล้อหน้า)
ω_left = (v − ω·b/2) / r          ω_right = (v + ω·b/2) / r
```

| ตัวแปร | ความหมาย | ค่า | ที่มา |
|---|---|---|---|
| `v`, `ω` | ความเร็วเดินหน้า, ความเร็วเลี้ยว (บวก = ซ้าย) | ≤ 0.8 m/s, ≤ 1.2 rad/s (`max_linear_vel`, `max_angular_vel`) | safety |
| `b` | ระยะล้อซ้าย–ขวา (track) | 0.54 m | design (URDF) |
| `r` | รัศมีล้อ | 0.075 m | design (URDF) |
| μ ล้อขับ / ล้อหลัง / พื้น | แรงเสียดทาน | 1.0 / 0.02 / 0.6 | **tuning** |
| ขีดจำกัด plugin | ความเร่ง | \|a\| ≤ 1.0 m/s², \|α\| ≤ 2.0 rad/s² | sensor |

**ทำไม kinematic model พอ:** เลี้ยวแรงสุด ความเร่งข้าง v·ω = 0.8 × 1.2 = 0.96 m/s² ต่ำกว่า μg ≈ 5.9 m/s² มาก ล้อจึงไม่ไถล

**จูนอะไรไปบ้าง**

| ค่า | เดิม → ใหม่ | ผล |
|---|---|---|
| แรงเสียดทานล้อ | μ1 = 0.5, μ2 = 0.05 ไม่บอกทิศ → ล้อขับ μ = 1.0, ล้อหลัง μ = 0.02 ทุกทิศ | หมุนอยู่กับที่ได้ 0.66 → 1.23 rad/s (สั่ง 1.2) · ไถลข้างตอนเลี้ยว 0.21 → 0.022 m/s · เดิม odom คลาด 4.5 m ใน 17 s |

### 3.2 Model ของการวัด UWB

`uwb_simulator_node` จำลองระยะจาก anchor แต่ละตัวถึง tag ที่ 20 Hz

```
d_i = ‖p − a_i‖ + 0.02 + n_i ,     n_i ~ N(0, 0.08²)     i = 0..3
```

| ตัวแปร | ความหมาย | ค่า | ชื่อในโค้ด | ที่มา |
|---|---|---|---|---|
| `a_i` | ตำแหน่ง anchor 4 มุมรถ (ใน `base_link`) | (0.32, ±0.23), (−0.32, ±0.23) m | `ANCHORS` | design (baseline กว้างสุด) |
| `d_i` | ระยะที่วัดได้ | ทุก 50 ms | `UWB_UPDATE_HZ` = 20 | sensor |
| `0.02` | bias (UWB จริงวัดเกินเสมอ) | +0.02 m | `UWB_NOISE_BIAS` | sensor |
| `n_i` | noise | σ = 0.08 m | `UWB_NOISE_STDDEV` | sensor (~±10 cm ของ UWB จริง) |
| — | ระยะสูงสุด | 10 m | `UWB_MAX_RANGE_M` | sensor |
| — | NLOS (ชั้นวางบัง) | +0 m (ทดสอบ 0.3) + \|N(0, 0.1²)\| | `nlos_bias_m`, `nlos_noise_m` | sensor (ทดสอบ) |

**ตัวอย่าง:** ผู้ใช้ที่ p = (2.0, 0.5) m ระยะจริงถึง a0 = 1.702 m ถ้าสุ่ม n_0 = −0.05 จะส่ง 1.702 + 0.02 − 0.05 = 1.672 m

### 3.3 Trilateration

เอาสมการวงกลมของ anchor 0 ไปลบกับ anchor 1–3 ได้สมการเชิงเส้น 3 สมการ (ตัวแปร 2 ตัว) แล้วแก้ด้วย least squares

```
2(x_i − x_0)·p_x + 2(y_i − y_0)·p_y = d_0² − d_i² − x_0² + x_i² − y_0² + y_i²     i = 1, 2, 3
A·p = b   →   p = (AᵀA)⁻¹Aᵀb
แปลงเข้า odom:  z = c + R(ψ)·p          (c, ψ = ตำแหน่งและมุมรถจาก TF odom → base_link)
```

| ตัวแปร | ความหมาย | ค่า |
|---|---|---|
| `(x_i, y_i)` | ตำแหน่ง anchor ตัวที่ i | ตาม 4.2 |
| `A` (3×2), `b` (3×1) | เมทริกซ์และ vector ของระบบสมการ | สร้างจาก `ANCHORS` และ `d_i` |
| `p` | ตำแหน่งผู้ใช้ในพิกัดรถ | ผลคำนวณ |
| `z` | ตำแหน่งผู้ใช้ในพิกัด `odom` (เข้า Kalman) | ผลคำนวณ |
| — | TF เก่ากว่านี้ → รถหยุด | 0.5 s |

<p align="center"><img src="docs/media/eq_trilateration.png" width="620" alt="Trilateration example"></p>

**ตัวอย่าง (ไม่มี noise):** ผู้ใช้ที่ (2.0, 0.5), d = (1.702, 1.832, 2.336, 2.432) → แถว 1: −0.92p_y = −0.46, แถว 2: −1.28p_x = −2.56, แถว 3: −1.28p_x − 0.92p_y = −3.02 → p = (2.00, 0.50)

**ไม่มีค่าที่จูน** ในข้อนี้ (เป็นเรขาคณิตล้วน) ที่เลือกคือวาง anchor 4 มุมให้ห่างกันมากที่สุด ระบบสมการจึงมี condition ดี

### 3.4 Kalman filter

กรองตำแหน่งผู้ใช้ 2 มิติในพิกัด `odom` model แบบ random walk (คาดว่าผู้ใช้อยู่ที่เดิม บวก noise) กรอง**ครั้งเดียวต่อค่า UWB ใหม่** (ดูจาก `header.stamp`)

```
ทำนาย:   P⁻ = P + Q
update:  K  = P⁻ (P⁻ + R)⁻¹
         p̂ ← p̂ + K (z − p̂)
         P  ← (I − K) P⁻
```

| ตัวแปร | ความหมาย | ค่า | ชื่อในโค้ด | ที่มา |
|---|---|---|---|---|
| `p̂` | ตำแหน่งผู้ใช้ที่กรองแล้ว `[x, y]` ใน odom | — | — | design |
| `P₀` | ความไม่แน่นอนตอนเริ่ม | 1000·I | — | design (ไม่รู้อะไรเลย) |
| `Q` | process noise: ผู้ใช้ขยับได้แค่ไหนต่อรอบ | **0.005·I** m² | `PERSON_Q` | **tuning** |
| `R` | measurement noise ของ trilateration | 0.3·I m² | — | sensor (σ 0.08 m ถูกขยายเป็น ~0.3 m ด้านข้างที่ระยะ 3 m) |
| `H` | วัดตำแหน่งตรง ๆ | I | — | design |
| `K` | Kalman gain ตอนนิ่ง | ≈ 0.12 (P ≈ 0.036) | — | ผลคำนวณ |
| — | รอ filter นิ่งก่อนขยับ | 20 รอบ (1 s) | `KALMAN_WARMUP` | tuning |
| — | (`person_filter:=cv`) accel noise | 1.0 m/s² | `PERSON_ACCEL_STD` | tuning |

**ตัวอย่าง:** P⁻ = 0.036 + 0.005 = 0.041 → K = 0.041 / 0.341 = 0.12 ถ้า p̂ = 3.00 m แล้ว z = 3.20 m (noise ดีดขึ้น 0.2 m) ได้ p̂ = 3.024 m ขยับแค่ 2.4 cm แลกกับตามหลังจริง ~0.2 m ตอนผู้ใช้เดิน 0.6 m/s

<p align="center"><img src="docs/media/eq_kalman.png" width="620" alt="Kalman filter example"></p>

**จูนอะไรไปบ้าง**

| ค่า | เดิม → ใหม่ | ผล / เหตุผล |
|---|---|---|
| พิกัดที่กรอง + `Q` | กรองในพิกัดรถ Q = 0.05 → กรองใน `odom` **Q = 0.005** | ในพิกัดรถผู้ใช้เหวี่ยงทั้งตัวทุกครั้งที่รถเลี้ยว ต้องใช้ Q ใหญ่ ย้ายไป odom แล้วใช้ Q เล็กได้ · error rms ที่ 3 m ลด 0.30 → **0.17 m** |
| ป้อนค่าซ้ำ | ป้อนค่าเดิมซ้ำเมื่อ 2 timer ไม่ตรงกัน → กรองครั้งเดียวต่อค่าใหม่ | filter ไม่มั่นใจเกินจริง |
| model (ทดลอง) | `rw` → `cv` (มีความเร็วใน state) | ตามหลังลด 0.23 → 0.08 m แต่ขอบรถเข้าใกล้ผู้ใช้ 0.35–0.41 m (เดิม 0.54–0.65) **ยังไม่ใช้เป็นค่าเริ่มต้น** |
| รีเซ็ตเมื่อ UWB กลับมา (ทดลอง) | ไหลไปหาค่าใหม่ → กระโดดไปค่าใหม่ทันที | แย่ลง ตามทัน 0/4 **ไม่ใช้** |

### 3.5 กรอง LiDAR และแยกคนกับชั้นวาง

ก่อนใช้จุด LiDAR มี 3 ขั้น

1. **ตัดตัวรถเอง** — จุดในกรอบ |x| < 0.40, |y| < 0.30 m ทิ้ง (LiDAR ยิงโดนเสา anchor และตะกร้า)
2. **ตัดตัวผู้ใช้** — จุดในรัศมี 0.45 m รอบ p̂ ทิ้ง ผู้ใช้จะไม่ถูกนับเป็นสิ่งกีดขวาง
3. **แยกคนกับชั้นวาง** — จัดจุดเป็นกลุ่ม (ห่างกัน < 0.2 m = วัตถุเดียว) กลุ่มที่ **สั้นกว่า 0.7 m** หรือ **ขยับเกิน 0.15 m เทียบกับ 1 s ก่อน** = คน ที่เหลือ = ชั้นวาง

`r_front` = ระยะของจุดที่ใกล้สุดใน **corridor** หน้ารถ (|y| < 0.35 m) ไม่ใช่กรวยองศา หัวชั้นวางข้างช่องแคบจึงไม่ถูกนับว่าขวาง

| ตัวแปร | ความหมาย | ค่า | ชื่อในโค้ด | ที่มา |
|---|---|---|---|---|
| LiDAR | จุด, ความถี่, ระยะ, ความสูง | 360 จุด, 10 Hz, 0.12–12 m, 0.425 m | URDF | sensor |
| — | x ของ LiDAR = จุดอ้างอิงที่วัด `r_front` ทุก layout | 0.25 m | `LIDAR_X_M` | design |
| — | กรอบตัวรถที่ตัดทิ้ง | 0.40 × 0.30 m (ครึ่ง) | `SELF_HALF_X_M`, `SELF_HALF_Y_M` | design (รถ 0.70 × 0.50 + 5 cm) |
| — | รัศมีตัดผู้ใช้ | 0.45 m | `PERSON_MASK_M` | design (ตัวคน 0.22 m + error UWB) |
| — | ครึ่งความกว้าง corridor | 0.35 m | `CORRIDOR_HALF_Y_M` | design (ครึ่งรถ 0.25 + 10 cm) |
| — | จุดห่างกันน้อยกว่านี้ = วัตถุเดียว | 0.2 m | `CLUSTER_GAP_M` | design |
| — | beam ข้าง ๆ ใกล้กว่านี้ = ขอบถูกบัง | 0.15 m | `OCCLUDER_M` | design |
| — | กลุ่มสั้นกว่านี้ = คน | 0.7 m | `PERSON_SIZE_M` | design |
| — | เทียบกับ scan เมื่อ | 1.0 s ก่อน | `STATIC_AGE_SEC` | tuning |
| — | ขยับเกินนี้ = เคลื่อนที่ | 0.15 m | `STATIC_MATCH_M` | tuning |

**จูนอะไรไปบ้าง**

| ค่า | เดิม → ใหม่ | ผล |
|---|---|---|
| ตัดจุดตัวรถ | ไม่ตัด → ตัดกรอบตัวรถ | เดิมข้างรถอ่านได้ ~0.20 m ตลอด ทิศหลบเลยแทบสุ่ม |
| ขอบถูกบัง (`OCCLUDER_M`) | นับทุกกลุ่ม → ไม่นับกลุ่มที่ขอบถูกของใกล้กว่าบัง | ชั้นวางถูกนับเป็นคนลด **26 → 4–5 ครั้งต่อรอบ** |

### 3.6 Breadcrumb + P-control

**เก็บรอยทาง:** วาง crumb ที่ p̂ ทุกครั้งที่ผู้ใช้ห่างจาก 5 crumb ล่าสุดเกิน 0.4 m · crumb ที่รถเข้าใกล้กว่า 0.35 m หรือเลยไปแล้วถูกลบ · เส้นทาง = รถ → crumb ที่เหลือ → ผู้ใช้ ยาว `L`

**ตัดสินใจยังไงว่าผ่าน crumb แล้ว** (`_update_trail` ทำทุกรอบ 20 Hz ตามลำดับนี้) — รถ**ไม่ได้ขับเข้าหา crumb ทีละอัน** แต่ลบ crumb ที่ผ่านแล้วทิ้ง แล้วเล็ง carrot ที่ห่าง 0.8 m บนเส้นทางที่เหลือ carrot จึงไหลไปตามรอยทางเอง

1. **วาง crumb ใหม่** ถ้าผู้ใช้ห่างจาก crumb 5 อันล่าสุดทุกอันอย่างน้อย 0.40 m (`RECENT_CRUMBS`, `CRUMB_SPACING_M`)
2. **ข้ามไป crumb ที่ใกล้รถที่สุด** ใน 20 อันแรก แล้วลบ crumb ที่อยู่ก่อนหน้ามันทิ้ง (`SKIP_SEARCH`) เผื่อรถตัดมุมไปนิดหน่อย
3. **ถึงแล้ว:** ลบ crumb แรกซ้ำไปเรื่อย ๆ ตราบที่ห่างรถไม่ถึง 0.35 m (`CRUMB_REACHED_M`)
4. **เลยไปแล้ว:** ถ้ารถผ่าน crumb แรกไปแล้วตามแนวรอยทาง คือ (รถ − c₀)·(c₁ − c₀) > 0 และ crumb ยังห่างรถไม่เกิน 1.0 m (`BEHIND_DROP_M`) ให้ลบทิ้ง ข้อนี้กันไม่ให้ carrot ไปอยู่หลังรถแล้วรถวนกลับ "เลยไปแล้ว" วัดตามทิศของรอยทาง ไม่ได้วัดตามทิศหัวรถ เพราะหัวรถเหวี่ยงไปมาตอนหมุนอยู่กับที่

เส้นทางที่เหลือคือ รถ → crumb ที่เหลือ → ผู้ใช้ และ carrot คือจุดบนเส้นนี้ที่ห่างจากรถ 0.8 m วัดตามเส้น (`point_along`) ถ้าเส้นสั้นกว่า 0.8 m ก็ใช้ตำแหน่งผู้ใช้เป็น carrot

**กฎการขับ:** ให้ `t` = จุดบนเส้นทางห่างจากรถ 0.8 m (carrot) และ `α = atan2(t_y, t_x)`

```
v = min(0.8, 0.6·(L − 1.0)) · max(0, cos α)      ถ้า L − 1.0 > 0.15   ไม่อย่างนั้น v = 0
ω = 1.5·α                                         จำกัด ±1.2 rad/s
v ≤ 0.8 / κ                                       κ = 2|y|/d² ของจุดที่ 0.8 และ 1.6 m บนเส้นทาง
v ≤ √(2·0.5·(d − 1.1))                            เบรกทันก่อนถึงผู้ใช้เสมอ
หยุดเมื่อ d < 1.2 m, ออกตัวอีกครั้งเมื่อ d > 1.6 m   (hysteresis)
```

| ตัวแปร | ความหมาย | ค่า | ชื่อในโค้ด | ที่มา |
|---|---|---|---|---|
| `L` | ความยาวเส้นทาง รถ → crumb → ผู้ใช้ | — | — | — |
| `d` | ระยะตรงรถถึงผู้ใช้ | — | — | — |
| `α` | มุมของ carrot เทียบหน้ารถ | — | — | — |
| `κ` | curvature ของเส้นทางไปยังจุดข้างหน้า | — | — | — |
| — | ระยะตามที่ต้องการ (ตามรอยทาง) | 1.0 m | `follow_dist` | design |
| — | gain ความเร็ว | 0.6 1/s | `kp_linear` | **tuning** |
| — | gain เลี้ยว | 1.5 1/s | `kp_heading` | **tuning** |
| — | ระยะ carrot | 0.8 m | `lookahead` | **tuning** |
| — | deadband | 0.15 m | `dead_zone` | tuning |
| — | หยุด / ออกตัว | 1.2 / 1.6 m | `close_enter` / `close_exit` | **tuning** |
| — | ความเร็วเลี้ยวตาม curvature สูงสุด | 0.8 rad/s | `curve_rate` | design (เหลือ 0.4 จาก 1.2 ไว้แก้ error) |
| — | ความหน่วงเบรก, ระยะหยุด | 0.5 m/s², 1.1 m | `stop_decel`, `stop_at` | safety (ครึ่งของที่ล้อทำได้ 1.0 m/s²) |
| — | ระยะวาง crumb ใหม่ | 0.40 m | `CRUMB_SPACING_M` | **tuning** (มากกว่า noise ~0.3 m) |
| — | ผ่าน crumb แล้ว | 0.35 m | `CRUMB_REACHED_M` | tuning |
| — | เช็คกับ crumb ล่าสุด | 5 อัน (~2 m) | `RECENT_CRUMBS` | design |
| — | crumb ที่เลยแล้วและใกล้เท่านี้นับว่าผ่าน | 1.0 m | `BEHIND_DROP_M` | design |
| — | หา crumb ใกล้สุดใน / เก็บสูงสุด | 20 / 200 อัน | `SKIP_SEARCH`, `MAX_CRUMBS` | design |

<p align="center"><img src="docs/media/eq_carrot.png" width="620" alt="Carrot on the trail example"></p>

**ตัวอย่าง (รูปบน):** L = 2.40 m, α = 0.38 rad → v = min(0.8, 0.84) × cos 22° = **0.74 m/s**, ω = 1.5 × 0.38 = **0.57 rad/s** · curvature κ = 0.93 → v ≤ 0.86 (ไม่บังคับ) · ระยะเบรก d = 2.21 → v ≤ 1.05 (ไม่บังคับ)

**ความหมายของแต่ละพจน์**
- `cos α` — carrot อยู่ข้างหรือหลัง รถหมุนอยู่กับที่ ไม่วิ่งหนี
- `0.8/κ` — ชะลอก่อนเข้าโค้ง
- `√(2a(d − 1.1))` — หลังเลี้ยวโค้ง L อาจยาวกว่าระยะตรงมาก พจน์นี้กันไม่ให้วิ่งเร็วเข้าหาผู้ใช้
- hysteresis 1.2 / 1.6 m — กันรถกระตุกหยุด-ออกตัวเพราะ noise

**จูนอะไรไปบ้าง:** gain P (`kp_linear` 0.6, `kp_heading` 1.5, `lookahead` 0.8) เลือกด้วยมือให้ตามคนเดิน 0.6 m/s ทันโดยไม่ชน speed limit ตลอดเวลา แล้วทดสอบใน Gazebo **ไม่ได้ optimize** แต่ใช้ LQR ตรวจทีหลัง ([3.9](#39-lqr-ทางเลือก)) ว่าใกล้ค่าที่เหมาะสุด สิ่งที่เปลี่ยนจริงคือโครงสร้างของ controller:

| สิ่งที่เปลี่ยน | เดิม → ใหม่ | ผล |
|---|---|---|
| เป้าที่เล็ง | วิ่งตรงเข้าหาผู้ใช้ (`direct`, ω = 0.6θ) → ตามรอยทาง (carrot 0.8 m, ω = 1.5α) | ฉาก `tight`: direct **ชนหัวชั้นวาง 1.1 s** → breadcrumb ห่างชั้นวางอย่างน้อย 0.28 m |
| ความเร็ว | `min(0.8, 0.6(d−1))` อย่างเดียว → + จำกัดตาม curvature + ระยะเบรก | ไม่พุ่งเข้าหาผู้ใช้หลังโค้ง |
| ทิศ | วิ่งหน้าแม้ผู้ใช้อยู่ข้างหลัง → คูณ `max(0, cos α)` | ไม่วิ่งหนีผู้ใช้ |

### 3.7 หลบสิ่งกีดขวาง

ใช้ `r_front` จาก 4.5 ผสมคำสั่งจาก 4.6 กับการหลบ

```
r_front ≥ 1.0 m:          ขับตาม 3.6
0.6 ≤ r_front < 1.0 m:    λ = 1 − (r_front − 0.6)/0.4
                          v' = (1 − λ)·v  (ไม่ต่ำกว่า 0.1 m/s ถ้า v เองเกิน)      ω' = (1 − λ)·ω + 1.8·λ·s
r_front < 0.6 m:          หยุดรอ 2 s → ยังขวาง: หมุนไปฝั่งรอยทาง (≥ 0.3 s, ≤ 90° ต่อครั้ง)
คน/ของใน caution zone (1.5 m หน้ากันชน, ±0.8 m):   v ≤ 0.3 m/s
ชั้นวางชิดข้างครึ่งหน้า < 0.12 m:   push = (0.12 − gap)/0.12,  ω += 0.8·push,  v ×= (1 − 0.5·push)
คนชิดข้างรถ < 0.30 m: v ≤ 0.3 m/s · < 0.12 m: หยุด (ไม่เลี้ยวหนี เพราะรถเลื่อนข้างไม่ได้)
```

| ตัวแปร | ความหมาย | ค่า | ชื่อในโค้ด | ที่มา |
|---|---|---|---|---|
| `λ` | weight ของการหลบ 0 → 1 | — | — | — |
| `s` | ฝั่งที่หลบ (+1 ซ้าย, −1 ขวา) ตามฝั่งที่รอยทางไป | — | — | — |
| — | เริ่มชะลอ / เริ่มหยุด | 1.0 / 0.6 m | `obstacle_slow_dist`, `obstacle_stop_dist` | **tuning** |
| — | ความเร็วเลี้ยวหลบเมื่อ λ = 1 | 1.8 rad/s | `AVOID_ANG_GAIN` | **tuning** |
| — | เดินหน้าขั้นต่ำในเขตชะลอ | 0.1 m/s | `crawl_speed` | **tuning** |
| — | รอก่อนหมุนหลบ | 2.0 s | `block_wait` | **tuning** |
| — | หมุนอย่างน้อย / มากสุดต่อครั้ง | 0.3 s / 90° | `AVOID_MIN_SEC`, `AVOID_MAX_TURN_RAD` | design |
| — | carrot เยื้องเกินนี้ เลือกหมุนไปฝั่งรอยทาง | 0.1 rad | `TRAIL_SIDE_RAD` | design |
| — | ขนาด caution zone | 1.5 m, ±0.8 m | `CAUTION_AHEAD_M`, `CAUTION_HALF_Y_M` | safety |
| — | ความเร็วเมื่อมีคนข้างหน้า | 0.3 m/s | `caution_speed` | safety (หยุดได้ใน ~5 cm) |
| — | ระยะเว้นข้างรถ | 0.12 m | `side_keep` | safety |
| — | อัตราหันออกจากชั้นวาง | 0.8 rad/s | `SIDE_PUSH_RATE` | **tuning** |
| — | คนข้างรถใกล้กว่านี้ → ≤ 0.3 m/s | 0.30 m | `SIDE_PERSON_SLOW_M` | safety |
| — | ขอบรถรวมล้อ, เขตข้างที่ตรวจ | 0.29 m, x 0–0.70 m | `CART_HALF_Y_M`, `SIDE_X_RANGE_M` | design |

**ตัวอย่าง:** r_front = 0.8 m → λ = 0.5 ถ้า 3.6 สั่ง v = 0.74, ω = 0.57 และรอยทางไปซ้าย → v' = 0.37 m/s, ω' = 0.29 + 0.90 = 1.19 rad/s

**จูนอะไรไปบ้าง**

| ค่า | เดิม → ใหม่ | เหตุผล / ผล |
|---|---|---|
| เขตชะลอ | ลด v ตาม λ ลงถึง 0 → เดินหน้าขั้นต่ำ **0.1 m/s** (`crawl_speed`) | เดิมรถหมุนอยู่กับที่ ไม่ถึงช่วงหยุดรอ |
| หมุนหลบ | หมุนทันที → **รอ 2 s** ก่อน (`block_wait`) | คนเดินผ่านมักพ้นไปเอง และหมุนอยู่กับที่เหวี่ยงมุมรถเข้าหาคน |
| เช็คว่าโล่งตอนหมุน | ทุก 1 s (หมุนเลยช่องไป ~69°) → ทุกรอบหลังหมุนครบ **0.3 s** | ไม่หมุนเลยช่องแคบ |
| มุมหมุนสูงสุด | ไม่จำกัด → **90°** ต่อครั้ง | หันหลังแล้วหลุดรอยทาง และท้ายรถเหวี่ยง |
| ด้านข้าง | หลบทุกอย่าง → ชั้นวาง: หันออก / คน: ชะลอหรือหยุด | เลี้ยวหนีคนแค่เหวี่ยงหน้ารถไปหาคนอื่น |
| caution zone | นับทุกอย่าง → ไม่นับชั้นวางยาวที่อยู่นิ่ง | รถไม่ช้าตลอดทางเดินแคบ |

ผลหลังจูนชุดนี้: ทดสอบซ้ำ 8 รอบ ไม่ชนทุกรอบ

### 3.8 Safety layer

`obstacle_stop_node` อยู่ระหว่าง `/cmd_vel_raw` กับ `/cmd_vel` **ลดความเร็วได้อย่างเดียว ไม่เลี้ยวเอง** ใช้ระยะที่ใกล้ที่สุด `r` จาก LiDAR (หน้า ±45°) และ ultrasonic

```
v_out = k(r)·v' ,   ω_out = k(r)·ω'

k(r) = 1.0   ถ้า r ≥ 1.50 m
       0.8   ถ้า r < 1.50 m
       0.5   ถ้า r < 0.80 m
       ห้ามเดินหน้า (ยังหมุน/ถอยได้)   ถ้า r < 0.40 m
```

| ตัวแปร | ความหมาย | ค่า | ชื่อในโค้ด | ที่มา |
|---|---|---|---|---|
| — | ขอบของ 3 โซน | 1.50, 0.80, 0.40 m | `CAUTION_ZONE_M`, `SLOW_ZONE_M`, `EMERGENCY_STOP_M` | safety |
| — | กรวย LiDAR หน้ารถ | ±45° | `FRONT_ARC_DEG` | design |
| — | วัดระยะจาก x นี้ทุก layout | 0.25 m | `REF_X_M` | design |
| — | ถอยได้เมื่อ ultrasonic หลังโล่งเกิน (`bumper`) | 0.30 m | `REAR_STOP_M` | safety |
| — | LiDAR เงียบเกินนี้ → หยุดนิ่งสนิท | 0.5 s | `SENSOR_TIMEOUT_SEC` | safety |
| — | ตรวจคำสั่งซ้ำ / คำสั่งเก่าเกินนี้ → หยุด | 0.05 s / 1.0 s | `CHECK_PERIOD_SEC`, `CMD_TIMEOUT_SEC` | safety |

**ตัวอย่าง:** follower สั่ง 0.60 m/s, ultrasonic เห็นของที่ 0.70 m (LiDAR เห็นโล่ง) → ใช้ 0.70 m → k = 0.5 → ล้อได้ 0.30 m/s

**จูนอะไรไปบ้าง**

| ค่า | เดิม → ใหม่ | เหตุผล |
|---|---|---|
| รวมเซนเซอร์ | LiDAR กับ ultrasonic เขียนทับกัน → เก็บแยก ใช้ค่าใกล้สุด | ultrasonic ที่เห็นโล่งเคยลบการสั่งหยุดของ LiDAR |
| เมื่อ LiDAR เงียบ | เข้ากรณี < 0.4 m (ยังหมุน/ถอยได้) → **หยุดนิ่งสนิท** | ไม่มี LiDAR ก็ไม่รู้ว่ารอบตัวมีอะไร |
| ตรวจเมื่อไร | เฉพาะตอนมีคำสั่งใหม่ → **ซ้ำทุก 0.05 s** | กดเดินหน้าครั้งเดียว รถเคยวิ่งชนผู้ใช้ |
| นาฬิกา | `time.monotonic()` → นาฬิกาของ node (sim time) | timeout ไม่เพี้ยนเมื่อ Gazebo ช้า |

### 3.9 LQR (ทางเลือก)

`follower:=lqr` ใช้ LQR ทั้ง**ตรวจว่า gain ของ P มาจากไหน** และลองขับจริง

**P ที่เล็ง carrot คือ state feedback:** ถ้ารอยทางตรงและ error เล็ก α ≈ −e_lat/L − e_head ดังนั้น

```
ω = kp·α = −K_P·[e_lat, e_head]          K_P = [kp/L, kp] = [1.5/0.8, 1.5] = [1.88, 1.50]
```

**LQR ของปัญหาเดียวกัน** (discrete, Δt = 0.05 s):

```
e_lat[k+1]  = e_lat[k] + Δt·v·e_head[k]          A(v) = [[1, Δt·v], [0, 1]]
e_head[k+1] = e_head[k] + Δt·u[k],  u = ω − v·κ    B = [[0], [Δt]]
J = Σ q_lat·e_lat² + q_head·e_head² + r·u²
P = AᵀPA − AᵀPB(R + BᵀPB)⁻¹BᵀPA                 (scipy solve_discrete_are)
K = (R + BᵀPB)⁻¹BᵀPA      →      ω = v·κ − K(v)·[e_lat, e_head]
```

| ตัวแปร | ความหมาย | ค่า | ชื่อในโค้ด | ที่มา |
|---|---|---|---|---|
| `e_lat` | ระยะที่รถเยื้องจากรอยทาง (ซ้าย +) | — | — | — |
| `e_head` | มุมรถ − มุมรอยทาง | — | — | — |
| `q_lat` | weight ของ e_lat | 4.0 | `lqr_q_lat` | **tuning** |
| `q_head` | weight ของ e_head | **0.25** | `lqr_q_head` | **tuning** |
| `r` | weight ของ u | 1.0 | `lqr_r` | **tuning** |
| `Δt` | รอบ control | 0.05 s | — | design (20 Hz) |
| `κ` | curvature ของรอยทาง (จำกัด เพราะ noise ของ crumb ทำให้ดูโค้งเกินจริง) | ≤ 2.0 1/m | `KAPPA_MAX` | design |
| — | ความเร็วที่คำนวณ K ล่วงหน้า (gain scheduling) | 0.1–0.8 m/s, 15 จุด | `V_GRID` | design |
| — | รอยทางเยื้องเกินนี้ใช้ P หันก่อน | 0.5 rad | `lqr_max_heading` | design |

**ผลเทียบ gain** (Q = diag(4, 1), R = 1):

| v (m/s) | K_LQR = [K_lat, K_head] | K_P |
|---|---|---|
| 0.2 | [1.93, 1.32] | [1.88, 1.50] |
| 0.4 | [1.92, 1.59] | [1.88, 1.50] |
| 0.6 | [1.91, 1.82] | [1.88, 1.50] |
| 0.8 | [1.90, 2.02] | [1.88, 1.50] |

K_lat แทบเท่ากัน ส่วน K_head ของ LQR โตตามความเร็ว **สรุป: gain P ที่จูนด้วยมืออยู่ใกล้ค่าที่เหมาะที่สุด** ถ้าจะปรับต่อ ควรเพิ่ม `kp_heading` ตามความเร็ว (P ที่ 0.8 m/s มี damping ζ = 0.61 ส่วน LQR รักษา ζ ≥ 0.82)

**จูนอะไรไปบ้าง**

| ค่า | เดิม → ใหม่ | ผล (offline ฉาก `tight`) |
|---|---|---|
| `lqr_q_head` | 1.0 → **0.25** | q_head = 1: ตามทัน 2/7 · q_head = 4, 16: 0/6 · **q_head = 0.25: 3/3** (ค่าเดียวที่ผ่านทุกครั้ง) |
| `lqr_max_heading` | ไม่มี → 0.5 rad | รอยทางหักแรงเกินช่วงที่ linearize ได้ ให้ P หันรถก่อน |

ใน Gazebo (q_lat 4, q_head 0.25, r 1) ตามทัน `tight` 3/3 ไม่แตะ แต่ชิดชั้นวางกว่า P (0.11–0.19 vs 0.20–0.23 m) เพราะ LQR วัด error ที่จุดใกล้สุดของรอยทาง ไม่ได้มองข้างหน้าแบบ carrot **จึงยังใช้ P เป็นค่าเริ่มต้น**

### 3.10 MPC (ทางเลือก)

`follower:=mpc` วางแผน `v, ω` ล่วงหน้า 2 s เป็น QP (OSQP) ใช้แค่คำสั่งแรก ทำใหม่ทุก 0.05 s ทุกอย่างอื่นเหมือน breadcrumb

```
Model (LTV):  e_lat[k+1]  = e_lat[k] + Δt·v_ref[k]·e_head[k]
              e_head[k+1] = e_head[k] + Δt·ω[k] − (θ[k+1] − θ[k])

Cost:  J = Σ w_lat·e_lat² + w_head·e_head²             (ก้าวสุดท้าย ×3)
         + Σ w_v·(v − v_ref)² + w_w·(ω − ω_ref)²
         + Σ w_dv·Δv² + w_dw·Δω²
         + Σ w_slack·s² + 2·w_slack·s                  s = ส่วนที่ล้ำ corridor (≥ 0)

Constraint:  0 ≤ v[k] ≤ v_limit[k]       |ω[k]| ≤ 1.2
             Δv ≤ 1.0·Δt                 |Δω| ≤ 2.0·Δt
             right[k] − s ≤ e_lat[k] ≤ left[k] + s
```

| ตัวแปร | ความหมาย | ค่า | ชื่อในโค้ด | ที่มา |
|---|---|---|---|---|
| `Δt`, `N` | เวลาต่อก้าว, จำนวนก้าว | 0.1 s, 20 (2 s ≈ 1.6 m) | `mpc_dt`, `mpc_horizon` | design |
| `w_lat`, `w_head` | weight ของ error | 6.0, 1.0 | `w_lat`, `w_head` | **tuning** |
| `w_v`, `w_w` | ให้ v ใกล้ v_ref และ ω ใกล้ ω ของรอยทาง | 2.0, 0.5 | `w_v`, `w_w` | **tuning** |
| `w_dv`, `w_dw` | ลงโทษการเปลี่ยนคำสั่งระหว่างก้าว | 0.5, **20.0** | `w_dv`, `w_dw` | **tuning** |
| `w_slack` | ลงโทษการออกนอก corridor (soft constraint) | 2000 | `w_slack` | design |
| `v_limit[k]` | speed limit ชุดเดียวกับ P คิดที่ตำแหน่งในก้าวนั้น | — | — | — |
| — | ความเร่งที่ล้อทำได้ | 1.0 m/s², 2.0 rad/s² | `ACCEL_LIMIT`, `ALPHA_LIMIT` | sensor (DiffDrive) |
| — | ใส่จุดชั้นวางในระยะนี้เข้า plan | 3.0 m | `OBSTACLE_RANGE_M` | design |
| — | carrot เยื้องเกินนี้ใช้ P หันก่อน | 0.5 rad | `mpc_max_heading` | design |

**จูนอะไรไปบ้าง** (จูน offline ด้วย [`mpc_offline.py`](scripts/experiments/mpc_offline.py) ซึ่งรัน node จริงโดยไม่มี Gazebo)

| ค่า | เดิม → ใหม่ | ผล |
|---|---|---|
| `w_dw` | 0.3 → **20** | เลี้ยวกระตุก \|dω/dt\| 0.8–0.9 → **0.24–0.31 rad/s²** (เท่า P ที่ 0.22–0.25) |
| `mpc_max_heading` | ไม่มี → **0.5 rad** | เดิมตรงหัวชั้นวาง MPC สั่งเลี้ยวผิดทาง (ω = −1.18 ขณะที่รอยทางไปซ้าย) เพราะ sin e ≈ e ผิดมากเมื่อมุม 70–120° หลังแก้ตามทันครบทุกฉาก |

เวลาแก้ QP: median 1.4 ms สูงสุด ~19 ms (loop มี 50 ms) ผลใน Gazebo ตามทันทุกฉากเท่า P แต่ฉาก `tight` แตะชั้นวาง 1 ใน 3 รอบ **จึงยังใช้ P เป็นค่าเริ่มต้น**

### 3.11 SUMMON (Bug algorithm)

ไม่มีรอยทางและไม่มีแผนที่ รู้แค่ทิศไปผู้ใช้ (UWB) กับ LiDAR จึงใช้ Bug algorithm: วิ่งตรงไปหาผู้ใช้ ชนชั้นวางแล้วเดินเลียบขอบจนออกได้ แล้ววิ่งตรงต่อ

| State | ทำอะไร | ออกเมื่อ |
|---|---|---|
| `GO` | หันหาผู้ใช้ (ผิดทิศเกิน 60° หมุนอยู่กับที่) แล้ววิ่งตรง ≤ 0.6 m/s | ชั้นวางข้างหน้า < 0.7 m → `WALL` · ห่างผู้ใช้ ≤ 1 m → `DONE` |
| `WAIT` | มีคนข้างหน้า หยุดรอ | คนไป → state เดิม · เกิน 4 s → นับเป็นของนิ่ง → `WALL` |
| `WALL_LEFT/RIGHT` | เลียบขอบห่าง 0.40 m ที่ 0.35 m/s | เงื่อนไขออกครบ → `GO` · วนกลับถึง H → ลองอีกข้าง |
| `DONE` / `FAILED` | หยุด สั่ง IDLE | — (FAILED = อ้อมครบ 2 ข้างไม่ถึง หรือเกิน 180 s) |

**เดินเลียบขอบ:** φ = ทิศของจุดขอบที่ใกล้สุด, side = +1 (ขอบอยู่ซ้าย) / −1

```
heading = (φ − side·π/2) + side·k_gap·(gap − gap_want)
ω = k_heading·heading
v = wall_speed·max(0, cos heading)
```

**ออกจากขอบเมื่อครบ 3 ข้อ** (และเลียบมาแล้ว ≥ 1.5 s): ใกล้ผู้ใช้กว่าตอนชน (H) ≥ 0.3 m (Bug2) · ทางไปผู้ใช้โล่ง 2 m กว้าง 0.9 m (DistBug) · ผู้ใช้อยู่ฝั่งที่เปิด

| ตัวแปร | ความหมาย | ค่า | ชื่อในโค้ด | ที่มา |
|---|---|---|---|---|
| — | ถึงผู้ใช้ | 1.0 m | `arrive_dist` | design |
| — | ความเร็ว GO / เลียบขอบ | 0.6 / 0.35 m/s | `summon_speed`, `wall_speed` | **tuning** |
| — | ชั้นวางใกล้เท่านี้ → WALL | 0.7 m | `wall_trigger` | **tuning** |
| `gap_want`, `k_gap`, `k_heading` | ระยะห่างขอบที่ต้องการ, gain | 0.40 m, 1.5, 1.5 | `wall_gap`, — | **tuning** |
| — | ใช้จุดขอบไม่เกิน | 1.5 m | `wall_see` | design |
| — | ข้างหน้าใกล้เท่านี้ (มุมใน) → หมุนอยู่กับที่ | 0.45 m | `front_turn` | safety |
| — | จุดขอบใหม่ต้องห่างจุดเดิมไม่เกิน | 0.5 m | `WALL_TRACK_M` | design |
| — | ต้องใกล้กว่าตอนชน H อย่างน้อย | 0.3 m | `leave_margin` | design (Bug2) |
| — | ทางโล่งยาว × ครึ่งกว้าง | 2.0 m × 0.45 m | `leave_free_m`, `LEAVE_HALF_M` | design (DistBug) |
| — | เลียบขอบอย่างน้อย | 1.5 s | `min_wall_sec` | tuning |
| — | อยู่บน m-line | ≤ 0.3 m | `mline_tol` | design |
| — | เดินขอบเกินนี้แล้วกลับถึง H = วน | 3.0 m | `loop_m` | design |
| — | รอคนก่อนอ้อม | 4.0 s | `person_wait` | **tuning** |
| — | ยอมแพ้ | 180 s | `max_time` | safety |
| — | กวาดหาทิศโล่ง | ทีละ 5°, ยาว 1.5 m | `choose_side` | design (TangentBug) |
| — | ระยะขั้นต่ำกับของอีกฝั่ง, จุดหมุน | 0.25 m, x = 0.25 m | `OTHER_KEEP_M`, `PIVOT_X` | safety |
| — | GO ผิดทิศเกินนี้หมุนอยู่กับที่ | 60° | `TURN_IN_PLACE_RAD` | design |

**จูนอะไรไปบ้าง** (ทุกข้อเป็นการแก้ logic ที่มาพร้อมค่าคงที่ใหม่ ไม่ได้เปลี่ยนค่าใน `SUMMON_TUNING`)

| สิ่งที่แก้ | เดิม → ใหม่ | ผล |
|---|---|---|
| ตามขอบเดิม (`WALL_TRACK_M` = 0.5 m) | จุดขอบใกล้สุดอันไหนก็ได้ → ต้องห่างจุดเดิม ≤ 0.5 m | ไม่กระโดดไปเกาะชั้นวางอีกฝั่งช่อง · `other_aisle` **120.9 → 56.4 s** |
| เลือกข้างที่อ้อม (`choose_side`) | เลี้ยวไปฝั่งที่ผู้ใช้อยู่ → กวาดหาทิศโล่งที่ใกล้ทิศผู้ใช้ก่อน (TangentBug) | `far` (EKF) **116.3 → 27.7 s** |
| ท้ายรถ (`OTHER_KEEP_M`, `PIVOT_X`) | หันหัวเข้าขอบเสมอ → ของอยู่ข้างท้าย: หันหัวออก | ท้ายรถไม่เฉี่ยวชั้นวางอีกฝั่ง (เดิมเหลือ 0.04 m) |
| ทางออกจากขอบ (`LEAVE_HALF_M` = 0.45 m) | corridor แคบ → กว้างครึ่งรถ + 20 cm | ไม่เฉี่ยวตอนเลี้ยวออก |

หลังแก้: ถึงผู้ใช้ **14/14 รอบ** ไม่แตะชั้นวางเลย ช้าสุด 58 s (ก่อนแก้แตะ 4 รอบ ช้าสุด 167 s)

<p align="center"><img src="docs/media/summon_other_aisle.png" width="620" alt="Summon from the other aisle"></p>

### 3.12 IMU + EKF

`localization:=ekf` ใช้ `robot_localization` รวม**ความเร็ว**จาก wheel odom (`vx, vy, ωz`) กับ gyro ของ IMU (`ωz`) ส่ง TF `odom → base_link` แทน DiffDrive

```
predict:  x⁻ = f(x, Δt),   P⁻ = F·P·Fᵀ + Q_process
update:   K  = P⁻Hᵀ(H·P⁻Hᵀ + R)⁻¹,   x ← x⁻ + K(z − h(x⁻)),   P ← (I − KH)P⁻

R ของ wheel:  σ_vx = 0.05,  σ_vy = 0.01,  σ_ωz = 0.15 + 0.3·|ω|      (เลี้ยวแรงยิ่งไม่เชื่อล้อ)
R ของ gyro:   σ_ωz = 0.01
lever arm:    vy = −0.25·ω      (จุดที่ไม่ไถลคือเพลาหน้า x = 0.25 m)
```

| ตัวแปร | ความหมาย | ค่า | ชื่อในโค้ด | ที่มา |
|---|---|---|---|---|
| IMU | ความถี่, gyro noise | 100 Hz, 0.005 rad/s | URDF | sensor |
| — | ความถี่ EKF, พื้น 2D | 30 Hz, true | `frequency`, `two_d_mode` | design |
| — | ไม่มีค่าใหม่นานเท่านี้ predict อย่างเดียว | 0.2 s | `sensor_timeout` | safety |
| σ ความเร็วล้อ | vx, vy | 0.05, 0.01 m/s | `wheel_vx_sd`, `wheel_vy_sd` | sensor |
| σ ω ล้อ | 0.15 + 0.3\|ω\| | 0.15 rad/s, 0.3 | `wheel_wz_sd`, `wheel_slip_gain` | **tuning** |
| σ gyro, accel | gyro 2 เท่าของ noise จำลอง เผื่อ bias / accel ไม่ได้ fuse | 0.01 rad/s, 0.1 m/s² | `gyro_sd`, `accel_sd` | sensor |
| — | lever arm | 0.25 m | `axle_x` | design |
| Q_process | process noise (แนวทแยง) | x, y 0.05 · yaw 0.06 · vx, vy 0.025 · vyaw 0.02 | [`ekf.yaml`](packages/smart_cart_gazebo/config/ekf.yaml) | design (ค่า default ของ `robot_localization`) |

**ไม่ fuse อะไร:** IMU orientation (IMU จริงไม่มี magnetometer จะ drift) และ accelerometer (integrate 2 ครั้ง drift เร็วกว่าล้อ)

**ผล** ([`measure_odom_drift.py`](scripts/experiments/measure_odom_drift.py) วิ่ง 19.4 m):

| พื้น / ชั้นขับ | wheel: ตำแหน่ง / มุมตอนจบ | EKF: ตำแหน่ง / มุมตอนจบ |
|---|---|---|
| gz, μ = 1.0 | 1.82 m / 46.0° | **0.02 m / 0.1°** |
| gz, μ = 0.3 (พื้นลื่น) | 3.81 m / 90.9° | **0.14 m / 2.0°** |
| ros2_control, μ = 1.0 | 0.56 m / 116.5° | **0.37 m / 0.4°** |

### 3.13 เกณฑ์ที่ใช้เลือก P แทน LQR และ MPC

เทียบ 3 แบบใน Gazebo ฉากเดียวกัน ([`compare_followers.py`](scripts/experiments/compare_followers.py)) วัดจาก ground truth ใช้ 4 เกณฑ์ เรียงตามความสำคัญ

1. **ตามทัน** — หยุดห่างผู้ใช้ไม่เกิน 1.6 m ตอนจบฉาก
2. **ไม่แตะชั้นวาง** — ระยะขอบรถถึงชั้นวางที่ใกล้สุด (ยิ่งมากยิ่งดี) และจำนวนรอบที่แตะ
3. **สม่ำเสมอ** — ผลเหมือนกันทุกรอบหรือไม่ (รถที่ตามคนต้องไม่ "บางรอบชน")
4. **เลี้ยวนุ่ม** — \|dω/dt\| (rad/s²) ยิ่งน้อยยิ่งนุ่ม (ใช้ตอนจูนแบบ offline)

| ฉาก (Gazebo) | ตามทัน P · LQR · MPC | ใกล้ชั้นวางสุด P | LQR | MPC |
|---|---|---|---|---|
| `uturn` | 3/3 · 1/1 · 1/1 | 0.14, 0.30, 0.33 m | 0.30 m | 0.23 m |
| `tight` (มุมแคบหัวชั้นวาง) | 2/2 · 3/3 · 3/3 | 0.20, 0.23 m | 0.15, 0.19, 0.11 m | 0.29, 0.20, **0.01 m (แตะ 0.9 s)** |
| `crossing`, UWB หาย 3 s, NLOS, `walkback` | P = MPC ตามทันทุกฉาก | 0.23–0.54 m | — | 0.20–0.72 m |

| เกณฑ์ (offline ฉาก `tight`) | P | LQR (q_head 0.25) | MPC |
|---|---|---|---|
| \|dω/dt\| (rad/s²) | **0.25** | 0.53–0.92 | 0.37 |

**ผลตัดสิน:** ทั้ง 3 แบบตามทันเท่ากัน (เกณฑ์ 1 เสมอ) จึงตัดสินที่เกณฑ์ 2–3 ในฉากที่ยากที่สุด (`tight`)
- **P** ไม่แตะเลย ห่างชั้นวาง 0.20–0.23 m ทุกรอบ และเลี้ยวนุ่มที่สุด
- **LQR** ไม่แตะ แต่ชิดกว่า P ทุกรอบ (0.11–0.19 m) เพราะวัด error ที่จุดใกล้สุดของรอยทาง รับ noise ของ crumb เข้าไปตรง ๆ จึงเลี้ยวแรงกว่า 2–4 เท่า
- **MPC** ดีที่สุดในบางรอบ (0.29 m) แต่**แตะชั้นวาง 1 ใน 3 รอบ** ไม่สม่ำเสมอ สาเหตุ: model เชิงเส้น (sin e ≈ e) ใช้ไม่ได้ที่มุมหัก, safety layer ลด ω โดยที่ MPC ไม่รู้, และจังหวะส่งต่อ P ↔ MPC

ค่าเริ่มต้นจึงเป็น P และเก็บ LQR, MPC ไว้เป็นตัวเลือกพร้อมผลเทียบ **ข้อควรระวัง:** แต่ละฉากรันแค่ 1–3 รอบ ตัวเลขบอกแนวโน้มได้ แต่ยังไม่พอจะสรุปความต่างเล็ก ๆ อย่างมีนัยสำคัญทางสถิติ

---

## 4. สรุป: จูนอะไรไปบ้าง

รวมทุกค่าที่เปลี่ยนจากค่าแรก พร้อมผลที่วัดได้ (รายละเอียดอยู่ในข้อ 3)

| ส่วน | ค่า | เดิม → ใหม่ | ผลที่วัดได้ | ข้อ |
|---|---|---|---|---|
| ล้อ | μ ล้อขับ / ล้อหลัง | 0.5 / 0.05 (ไม่บอกทิศ) → 1.0 / 0.02 | หมุนได้จริง 0.66 → 1.23 rad/s | [3.1](#31-kinematics-ของรถ) |
| Kalman | พิกัด + `PERSON_Q` | รถ, 0.05 → odom, **0.005** | error 0.30 → 0.17 m rms | [3.4](#34-kalman-filter) |
| Kalman | model | `rw` → ลอง `cv` | ตามหลัง 0.23 → 0.08 m แต่ชิดผู้ใช้ขึ้น (ไม่ใช้) | [3.4](#34-kalman-filter) |
| LiDAR | `OCCLUDER_M` | ไม่มี → 0.15 m | ชั้นวางนับเป็นคน 26 → 4–5 ครั้ง/รอบ | [3.5](#35-กรอง-lidar-และแยกคนกับชั้นวาง) |
| Follow | controller | direct → breadcrumb (`lookahead` 0.8, `kp_heading` 1.5) | `tight`: ชน 1.1 s → ห่าง ≥ 0.28 m | [3.6](#36-breadcrumb--p-control) |
| หลบ | `crawl_speed` | 0 → 0.1 m/s | ไม่หมุนค้างในเขตชะลอ | [3.7](#37-หลบสิ่งกีดขวาง) |
| หลบ | `block_wait` | 0 → 2.0 s | ไม่เหวี่ยงมุมรถเข้าหาคน | [3.7](#37-หลบสิ่งกีดขวาง) |
| หลบ | `AVOID_MIN_SEC` | เช็คทุก 1 s → 0.3 s | ไม่หมุนเลยช่องโล่ง | [3.7](#37-หลบสิ่งกีดขวาง) |
| หลบ | `AVOID_MAX_TURN_RAD` | ไม่จำกัด → 90° | ไม่หลุดรอยทาง | [3.7](#37-หลบสิ่งกีดขวาง) |
| Safety | ตรวจคำสั่ง | ตอนมีคำสั่งใหม่ → ทุก 0.05 s | ไม่วิ่งชนผู้ใช้จากคำสั่งค้าง | [3.8](#38-safety-layer) |
| LQR | `lqr_q_head` | 1.0 → **0.25** | `tight` offline 2/7 → 3/3 | [3.9](#39-lqr-ทางเลือก) |
| MPC | `w_dw` | 0.3 → **20** | \|dω/dt\| 0.8–0.9 → 0.24–0.31 rad/s² | [3.10](#310-mpc-ทางเลือก) |
| MPC / LQR | `mpc_max_heading`, `lqr_max_heading` | ไม่มี → 0.5 rad | ไม่เลี้ยวผิดทางที่หัวชั้นวาง | [3.10](#310-mpc-ทางเลือก) |
| SUMMON | `WALL_TRACK_M` | ไม่มี → 0.5 m | `other_aisle` 120.9 → 56.4 s | [3.11](#311-summon-bug-algorithm) |
| SUMMON | `choose_side` | ฝั่งผู้ใช้ → TangentBug | `far` (EKF) 116.3 → 27.7 s | [3.11](#311-summon-bug-algorithm) |
| SUMMON | `OTHER_KEEP_M`, `PIVOT_X` | ไม่มี → 0.25 m | ท้ายรถไม่เฉี่ยว (เดิม 0.04 m) | [3.11](#311-summon-bug-algorithm) |
| EKF | `wheel_wz_sd`, `wheel_slip_gain` | — → 0.15 rad/s, 0.3 | error 1.82 m → 0.02 m | [3.12](#312-imu--ekf) |

**ค่าที่ตั้งครั้งเดียวแล้วไม่ได้เปลี่ยน** (เลือกจากหลักการแล้วทดสอบใน Gazebo ผ่าน): `kp_linear` 0.6, `kp_heading` 1.5, `follow_dist` 1.0, `close_enter/exit` 1.2/1.6, `curve_rate` 0.8, `stop_decel` 0.5, `CRUMB_SPACING_M` 0.4, `obstacle_slow/stop_dist` 1.0/0.6, `AVOID_ANG_GAIN` 1.8, `caution_speed` 0.3, weight อื่นของ MPC และค่าใน `SUMMON_TUNING` ทั้งหมด

ตารางตัวแปรครบทุกตัว (รวมค่าคงที่ที่ไม่ได้จูน) อยู่ในข้อ 3 แต่ละหัวข้อ

---

## 5. ROS 2 Architecture: node, topic, service และ TF

<p align="center"><a href="Presentation/Smart_Cart_Architecture_A4.pdf"><img src="docs/media/architecture.png" width="900" alt="ROS 2 System Architecture"></a></p>

*เส้นเขียว = topic จากผู้ส่ง (จุด) ไปผู้รับ (หัวลูกศร) · เส้นประน้ำเงิน = service · กล่องเส้นทึบ = node ที่เขียนเอง · กล่องเส้นประ = node สำเร็จรูปหรือใช้ทดสอบ · กล่องพื้นเทา = มีเฉพาะใน sim (แก้ผังได้ใน [ROS2 Diagrammer](https://pboon09.github.io/ros2_diagrammer/) ด้วย [`architecture.rosdiag.json`](docs/architecture/architecture.rosdiag.json))*

### 5.1 Data flow ผ่าน topic (FOLLOW)

```
Gazebo ──/person/ground_truth──► uwb_simulator_node ──/uwb/distances (UwbRanges, 20 Hz)──┐
Gazebo ──/scan (LaserScan, 10 Hz)────────────────────────────────────────────────────────┤
Gazebo ──/tf  odom → base_link (หรือ ekf_filter_node)────────────────────────────────────┤
navigation_node ──/nav/current_mode (String, 2 Hz, heartbeat)───────────────────────────┤
                                                                                        ▼
                                             follow_me_breadcrumb_node  (ขั้น 1–6 ในข้อ 2)
                                                       │ /cmd_vel_raw (Twist, 20 Hz)
Gazebo ──/scan, /ultrasonic/left|right──►  obstacle_stop_node  (ขั้น 7)
                                                       │ /cmd_vel (Twist)
                                                       ▼
                                             Gazebo DiffDrive ──► ล้อ
```

ทุกโหมดส่งคำสั่งเข้า `/cmd_vel_raw` (follow node, `summon_node`, `cart_teleop_node`, `navigation_node` ตอน IDLE/STOP) แล้วผ่าน `obstacle_stop_node` เสมอ ไม่มีใครส่ง `/cmd_vel` ตรง

### 5.2 Nodes

| Node | Package | หน้าที่ | ทฤษฎีในข้อ |
|---|---|---|---|
| `uwb_simulator_node` | navigation | จำลองระยะ UWB 4 เส้น 20 Hz | 3.2 |
| `follow_me_breadcrumb_node` | behaviour | trilateration + Kalman + รอยทาง + P-control + หลบ (**ค่าเริ่มต้น**) | 3.3–3.7 |
| `follow_me_lqr_node` / `follow_me_mpc_node` | behaviour | subclass ของ breadcrumb เปลี่ยนเฉพาะการเลี้ยว | 3.9, 3.10 |
| `follow_me_node` | behaviour | แบบเดิม วิ่งตรงเข้าหาผู้ใช้ (`follower:=direct`) | — |
| `summon_node` | behaviour | subclass ของ breadcrumb ทำงานเฉพาะโหมด SUMMON | 3.11 |
| `obstacle_stop_node` | behaviour | safety layer | 3.8 |
| `navigation_node` | navigation | state machine ของโหมด + watchdog ของ UWB | 2 |
| `sensor_covariance_node` | navigation | ใส่ covariance + lever arm ให้ wheel odom และ IMU | 3.12 |
| `ekf_filter_node` | `robot_localization` | EKF รวม wheel + gyro ส่ง TF `odom → base_link` | 3.12 |
| `teleop_person_node`, `cart_teleop_node`, `random_person_node` ×3 | behaviour | คีย์บอร์ด ปุ่มรีโมต ขับเอง คนเดินสุ่ม | — |

### 5.3 Topics และ services หลัก

| ชื่อ | Type | ผู้ส่ง → ผู้รับ |
|---|---|---|
| `/uwb/distances` | `smart_cart_interfaces/UwbRanges` (header + ระยะ 4 ค่า) | uwb_simulator → follow node, summon, navigation |
| `/scan` | `sensor_msgs/LaserScan` | Gazebo → follow node, safety |
| `/ultrasonic/left`, `/right` (`/rear_*` แบบ bumper) | `sensor_msgs/LaserScan` | Gazebo → safety |
| `/cmd_vel_raw` | `geometry_msgs/Twist` | follow node, summon, teleop, navigation → safety |
| `/cmd_vel` (`/diff_drive_controller/cmd_vel` ถ้า ros2_control) | `Twist` (`TwistStamped`) | safety → ล้อ |
| `/nav/current_mode` | `std_msgs/String` | navigation → follow node, summon (heartbeat ทุก 0.5 s) |
| `/nav/status` | `smart_cart_interfaces/NavStatus` | navigation → ผู้ใช้ |
| `/summon/state` | `std_msgs/String` | summon → ผู้ใช้ (GO, WAIT, WALL_*, DONE, FAILED) |
| `/odom`, `/imu` → `/odom/wheel`, `/imu/data` → `/odometry/filtered` | `Odometry`, `Imu` | Gazebo → sensor_covariance → EKF (เฉพาะ `ekf`) |
| `/follow/breadcrumbs` | `visualization_msgs/Marker` | follow node → RViz |
| **`/nav/set_mode`** (service) | `smart_cart_interfaces/SetMode` | teleop (ปุ่ม 1–4), summon (IDLE เมื่อจบ), cart_teleop (MANUAL) → navigation |

`SetMode.srv`: request `string mode` · response `bool success`, `string message`, `string current_mode` รายการ topic ครบทุกตัวอยู่ใน [docs/README_full.md ข้อ 7](docs/README_full.md#7-system-architecture)

### 5.4 TF และ frames

<p align="center"><img src="docs/media/tf_frames.png" width="760" alt="TF tree and frames"></p>

| Frame | origin | ใครส่ง | ใช้ทำอะไร |
|---|---|---|---|
| `world` | กลางร้านใน Gazebo | Gazebo (`/<model>/ground_truth`) | ground truth เท่านั้น (จำลอง UWB, วัดผล) controller ไม่ใช้ |
| `map` | — | ไม่มี | ไม่ได้ทำ เพราะงานคือตามคน ไม่ใช่ไปจุดหมาย |
| `odom` | จุดที่รถเกิด | parent ของ `odom → base_link` | รอยทาง (crumb), Kalman ของผู้ใช้, ประวัติ LiDAR |
| `base_link` | กลางรถ, +x หน้า, +y ซ้าย (REP-103) | DiffDrive / diff_drive_controller / EKF | ตำแหน่งผู้ใช้จาก UWB, คำสั่ง (v, ω), corridor ของ LiDAR |
| `lidar_link`, ultrasonic, anchor, ล้อ | ตาม URDF | `robot_state_publisher` | `frame_id` ของข้อมูลเซนเซอร์ |

follow node อ่าน `lookup_transform('odom', 'base_link', t)` ได้ `c, ψ` แล้วแปลง `z = c + R(ψ)·p` (ข้อ 3.3) ถ้า TF เก่ากว่า 0.5 s รถหยุด ตำแหน่ง LiDAR บนรถก็อ่านจาก TF (`base_link → lidar_link`) ไม่ได้เขียนตายในโค้ด ย้ายเซนเซอร์ใน URDF แล้วโค้ดยังถูก

### 5.5 หลักการ ROS 2 ที่ใช้และเหตุผล

| หลักการ | ใช้ตรงไหน | ทำไม |
|---|---|---|
| Node = 1 หน้าที่ | estimation + control / safety / โหมด / จำลองเซนเซอร์ แยก node | เปลี่ยน follower ได้โดยไม่แตะ safety node หนึ่งล่ม อีกตัวยังหยุดรถได้ |
| Topic | UWB, LiDAR, คำสั่งความเร็ว, โหมด | stream ต่อเนื่องที่ค่าใหม่ทับค่าเก่า ผู้ส่งไม่ต้องรอผู้รับ |
| Service | `/nav/set_mode` | เปลี่ยนโหมดต้องรู้ทันทีว่าสำเร็จไหม และปฏิเสธได้ (FOLLOW ตอนไม่มี UWB) topic เดิมหายเงียบถ้าส่งก่อน discovery เสร็จ |
| Action | ไม่ใช้ | เหมาะกับงานยาวที่มีจุดจบ การตามคนไม่มีจุดจบ |
| Custom interface | `UwbRanges.msg`, `NavStatus.msg`, `SetMode.srv` | มี `header.stamp` ให้ Kalman กรองครั้งเดียวต่อค่าใหม่ ไม่ต้อง parse String |
| Executor + timer | callback `/uwb/distances` ทำ trilateration + Kalman · control loop `create_timer(0.05)` | คำสั่งออก 20 Hz คงที่ single-threaded จึงไม่มี race condition |
| Inheritance ของ node | LQR, MPC, SUMMON สืบทอดจาก breadcrumb | ใช้ Kalman, TF, กรอง LiDAR, watchdog ชุดเดียวกัน เทียบกันได้ยุติธรรม |
| Parameter (YAML) | `config/follower.yaml` (wildcard `/**`), `SUMMON_TUNING`, `ekf.yaml` | จูนได้โดยไม่ build ใหม่ ปรับตอนรันด้วย `ros2 param set` |
| URDF + TF2 | `robot_state_publisher`, `odom → base_link` | geometry อยู่ที่เดียว ใช้ทั้ง Gazebo, TF, RViz |
| `use_sim_time` / `/clock` | ทุก node | timeout ไม่เพี้ยนเมื่อ Gazebo ช้ากว่าเวลาจริง |
| ros2_control | `gz_ros2_control` → `controller_manager` → `diff_drive_controller` | แยก controller จาก hardware สลับไปบอร์ดจริงได้โดยเปลี่ยนแค่ hardware plugin |
| Heartbeat / watchdog | `/nav/current_mode` ขาด 1.5 s, UWB หาย 1 s / 5 s, LiDAR เงียบ 0.5 s | node ล่มหรือเซนเซอร์เงียบต้องไม่ทำให้รถค้างคำสั่งเดิม |
| Layered command | `/cmd_vel_raw` → safety → `/cmd_vel` | ชั้นสุดท้ายลดความเร็วได้อย่างเดียว กันบั๊กใน controller |
| QoS | default (reliable, keep last 10) | เครื่องเดียว 10–20 Hz ไม่มีปัญหา ถ้าทำรถจริงผ่าน WiFi ควรใช้ `qos_profile_sensor_data` กับเซนเซอร์ |

---

## 6. ผลการทดสอบ (สรุป)

ทดสอบใน Gazebo แบบ headless ด้วยสคริปต์ใน [`scripts/experiments/`](scripts/experiments/) วัดทุกค่าจาก ground truth ของ Gazebo (ไม่ใช่ odom ของรถ) ตามทัน = หยุดห่างผู้ใช้ไม่เกิน 1.6 m ระยะชั้นวางวัดจากขอบรถ

```bash
python3 scripts/experiments/compare_followers.py breadcrumb mpc --route tight --no-random
python3 scripts/experiments/summon_test.py other_aisle --launch localization:=ekf
```

| การทดสอบ | ผล |
|---|---|
| FOLLOW ฉาก `crossing` (คนเดินตัดหน้า) | 5/5 ไม่ชน ใกล้คนอื่นสุด 0.49–0.67 m |
| FOLLOW ฉาก `uturn` / `tight` (เลี้ยวรอบหัวชั้นวาง) | ตามทันทุกรอบ ยกเว้น `tight` 1 รอบที่หยุดห่าง 1.61 m (เกินเกณฑ์ 1 cm) ไม่ชนเลย |
| breadcrumb vs direct (`tight`) | direct **ชนหัวชั้นวาง 1.1 s** · breadcrumb ห่าง ≥ 0.28 m |
| P vs LQR vs MPC (`tight`) | ตามทันทุกรอบ ใกล้ชั้นวางสุด P 0.20–0.23 · LQR 0.11–0.19 · MPC 0.01–0.29 m |
| UWB หายตรงหัวมุม | 3 s: ตามทัน 2/2 · 4 s: ไม่ทัน 0/2 (ไม่ชน) |
| UWB ถูกชั้นวางบัง (NLOS 0.3 m) | ตามทันทั้ง breadcrumb และ mpc |
| ผู้ใช้เดินกลับหลังผ่านรถ (`walkback`) | ตามทัน รถหมุนกลับแล้วตาม |
| STOP / FOLLOW / IDLE | STOP → `/cmd_vel` = 0 ภายใน 1 ms |
| `navigation_node` ล่ม | follower หยุดเองภายใน 1.3 s |
| SUMMON 7 ฉาก × (wheel, EKF) | **14/14** ไม่แตะชั้นวาง ช้าสุด 58 s |
| IMU + EKF | error ตำแหน่งหลังวิ่ง 19 m: 1.82 → 0.02 m |
| Unit test | 65 ข้อ `colcon test` ผ่านหมด |

ตารางผลทุกรอบ รูปเส้นทาง และการทดลองเรื่องตำแหน่งเซนเซอร์ อยู่ใน [docs/README_full.md ข้อ 6](docs/README_full.md#6-ผลการทดสอบ)

<p align="center"><img src="docs/media/follower_compare_tight_norandom.png" width="820" alt="direct vs breadcrumb, tight corner"></p>

*ซ้าย: วิ่งตรงเข้าหาผู้ใช้ ตัดมุมชนหัวชั้นวาง · ขวา: ตามรอยทาง เลี้ยวตามทางที่ผู้ใช้เดิน (เส้นประฟ้า = ผู้ใช้, เส้นส้ม = รถ)*

---

## 7. ข้อจำกัดที่รู้แล้ว

| ปัญหา | ผล | สิ่งที่ลองแล้ว / ทางแก้ต่อ |
|---|---|---|
| UWB หาย 4 s ตรงหัวมุม | ตามไม่ทัน (ไม่ชน) | ไม่มีรอยทางช่วงนั้น ลองรีเซ็ต Kalman แล้วแย่ลง ต้องมี local planner |
| ปลายชั้นวางสั้นถูกนับเป็นคน | ชะลอสั้น ๆ 4–5 ครั้ง/รอบ, SUMMON รอ 4 s ก่อนอ้อม | LiDAR 2D แยกปลายชั้นวางกับคนยืนนิ่งไม่ได้ |
| ตำแหน่งผู้ใช้ตามหลัง ~0.2 m | — | `person_filter:=cv` ลดเหลือ 0.08 m แต่รถชิดผู้ใช้ขึ้น |
| MPC ไม่สม่ำเสมอที่มุมแคบ | แตะชั้นวาง 1/3 รอบ | ควร linearize ด้วยมุมจริง (SQP) และให้ MPC รู้ factor ของ safety |
| ของวางทับรอยทาง (`lowbox`) | ตามไม่ทัน | carrot ดึงรถกลับเข้าหาของ ต้องมี local planner |
| LiDAR ในตะกร้าถูกสินค้าบัง | ข้างรถเห็น 29 %, ท้าย 0 % | `sensor_layout:=bumper` แก้ด้านหน้าและของเตี้ย ข้างรถยังต้องเพิ่มเซนเซอร์ |
| SUMMON | ใช้ได้ในระยะ UWB 10 m, ทดสอบกับผู้ใช้ยืนนิ่ง | ต้องมีแผนที่ถ้าจะเรียกจากไกล |

รายการเต็ม 12 ข้อและสิ่งที่ควรทำต่ออยู่ใน [docs/README_full.md](docs/README_full.md#ปัญหาที่ยังติดอยู่)

---

## 8. ติดตั้งและรัน

ทดสอบกับ **Ubuntu 24.04, ROS 2 Jazzy, Gazebo Harmonic, Python 3.12**

### 8.1 ติดตั้ง

```bash
sudo apt update
sudo apt install -y \
  ros-jazzy-ros-gz ros-jazzy-xacro \
  ros-jazzy-robot-state-publisher ros-jazzy-rviz2 \
  ros-jazzy-ros2-control ros-jazzy-ros2-controllers ros-jazzy-gz-ros2-control \
  ros-jazzy-robot-localization \
  python3-numpy python3-scipy
pip3 install --break-system-packages osqp    # ใช้เฉพาะ follower:=mpc
```

ใช้ numpy จาก apt (1.x) เพราะ numpy 2.x ใช้กับ ROS 2 Jazzy ไม่ได้ `robot-localization` ใช้เฉพาะ `localization:=ekf` ส่วน ros2_control ใช้เฉพาะ `drive:=ros2_control`

### 8.2 Build

```bash
git clone git@github.com:babyshark42/follow-me-robot.git
cd follow-me-robot
source /opt/ros/jazzy/setup.bash
colcon build --base-paths packages --symlink-install
source install/setup.bash
```

ทุก terminal ใหม่ต้อง `source /opt/ros/jazzy/setup.bash` และ `source install/setup.bash` ก่อน

### 8.3 เปิดระบบ

```bash
# terminal 1: Gazebo + ทุก node + RViz (รอ ~12 s จนขึ้น READY รถเริ่มที่ IDLE)
ros2 launch smart_cart_behaviour start_all.launch.py

# terminal 2: คีย์บอร์ดบังคับผู้ใช้ + ปุ่มรีโมต
ros2 run smart_cart_behaviour teleop_person_node
```

| ปุ่ม | ทำอะไร |
|---|---|
| `W` `S` `A` `D` / `SPACE` | ผู้ใช้เดินหน้า ถอย หมุนซ้าย หมุนขวา / หยุด |
| `+` `-` `R` | เพิ่ม ลด รีเซ็ตความเร็วผู้ใช้ |
| `1` `2` `3` `4` | **STOP**, **FOLLOW**, **IDLE**, **SUMMON** |

ขับรถเอง: `ros2 run smart_cart_behaviour cart_teleop_node` (เข้า MANUAL ให้เอง) · สั่งโหมดจาก terminal: `ros2 service call /nav/set_mode smart_cart_interfaces/srv/SetMode "{mode: FOLLOW}"`

### 8.4 Launch argument ที่ใช้บ่อย

| Argument | ค่าเริ่มต้น | ตัวเลือก |
|---|---|---|
| `follower` | `breadcrumb` | `breadcrumb` (P-control) · `lqr` · `mpc` · `direct` (วิ่งตรงเข้าหาผู้ใช้ ไว้เทียบ) |
| `localization` | `wheel` | `wheel` (นับรอบล้อ) · `ekf` (wheel + IMU) |
| `drive` | `gz` | `gz` (plugin DiffDrive) · `ros2_control` |
| `sensor_layout` | `basket` | `basket` (LiDAR ในตะกร้า) · `bumper` (LiDAR ที่กันชน + ultrasonic หลัง) |
| `gui` / `random_people` | `true` / `true` | `false` = headless / ไม่มีคนเดินสุ่ม |
| `nlos` | `0.0` | ระยะ UWB ที่ยาวขึ้น (m) เมื่อชั้นวางบัง |
| `person_filter` | `rw` | `rw` (random walk) · `cv` (constant velocity, ทดลอง) |
| `cart_x/y/yaw`, `person_x/y/yaw` | `-8,0,0` / `-6,0,0` | ตำแหน่ง spawn ในพิกัด world |

**ปรับค่าจูน:** แก้ [`config/follower.yaml`](packages/smart_cart_behaviour/config/follower.yaml) แล้วเปิดใหม่ หรือปรับตอนรัน เช่น `ros2 param set /follow_me_breadcrumb_node caution_speed 0.25`

---

## 9. โครงสร้าง repository

```
packages/
  smart_cart_interfaces/    UwbRanges.msg, NavStatus.msg, SetMode.srv
  smart_cart_description/   URDF/xacro ของรถ (+ ros2_control)
  smart_cart_gazebo/        world, model คน, bridge, ekf.yaml, controllers.yaml, RViz
  smart_cart_navigation/    navigation_node, uwb_simulator_node, sensor_covariance_node,
                            person_filter.py (Kalman + ANCHORS), world_boxes.py
  smart_cart_behaviour/     follow_me_breadcrumb/lqr/mpc_node, summon_node, obstacle_stop_node,
                            teleop, launch/start_all.launch.py, config/follower.yaml, test/
scripts/experiments/        compare_followers.py, summon_test.py, mpc_offline.py,
                            measure_odom_drift.py, measure_slip.py, scan_coverage.py, check_modes.py
scripts/demo/               record_demo.py (อัดวิดีโอ)
docs/media/                 รูปและวิดีโอ
docs/figures/               สคริปต์สร้างรูปสมการ
docs/README_full.md         README ฉบับละเอียด (ผลทุกรอบ, ประวัติการแก้, FAQ)
```

ไฟล์ที่เปิดดูบ่อย: [`follow_me_breadcrumb_node.py`](packages/smart_cart_behaviour/smart_cart_behaviour/follow_me_breadcrumb_node.py) (ขั้น 1–6), [`obstacle_stop_node.py`](packages/smart_cart_behaviour/smart_cart_behaviour/obstacle_stop_node.py) (ขั้น 7), [`summon_node.py`](packages/smart_cart_behaviour/smart_cart_behaviour/summon_node.py), [`person_filter.py`](packages/smart_cart_navigation/smart_cart_navigation/person_filter.py), [`follower.yaml`](packages/smart_cart_behaviour/config/follower.yaml)

---

## 10. ผู้จัดทำและที่มา

| ชื่อ - นามสกุล | รหัสนักศึกษา |
|---|---|
| นายวัฒนชัย ผาคำ | 68340700401 |

ต่อยอดจาก **Smart Cart With ROS** (Coursework 2, PDE4435 Robotic System Integration, Middlesex University) ทีมต้นฉบับ: Ashwin Murali Thanalapati, Mohammed Shalaby, Jayashanka Anushan, Vignesh Lakshmanasamy ส่วนที่นำมาใช้คือ model รถ (แก้แรงเสียดทานล้อ) แผนที่ซูเปอร์มาร์เก็ต model คน และโครง node ส่วน controller แบบ breadcrumb, LQR, MPC, SUMMON, EKF, ชุดทดสอบ, วิดีโอ และเอกสาร ทำใหม่ทั้งหมด รายการสิ่งที่แก้จากโค้ดตั้งต้นอยู่ใน [docs/README_full.md ข้อ 8](docs/README_full.md#8-สิ่งที่ปรับปรุงจากโค้ดตั้งต้น)
