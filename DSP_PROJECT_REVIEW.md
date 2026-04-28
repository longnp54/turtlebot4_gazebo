# ĐỀ TÀI DSP — TRÌNH BÀY HOÀN CHỈNH

---

## 1. TÊN ĐỀ TÀI

> **"Multi-Sensor Fusion with Extended Kalman Filter and Adaptive Noise Covariance Estimation for Autonomous Robot Navigation"**

**Platform thực tế:** TurtleBot 4 (Raspberry Pi 4B, ROS 2 Humble, Ubuntu 22.04)

**Mục tiêu:** Robot tự điều hướng tới các waypoints trong bản đồ 2D (đã xây bằng SLAM), bằng cách fuse 3 cảm biến để ước lượng chính xác pose `[x, y, θ]` — vị trí và hướng trong world frame.

---

## 2. VÌ SAO BÀI TOÁN NÀY TỒN TẠI

Robot di chuyển trong kho hàng (warehouse). Bản đồ 2D đã có (SLAM đã chạy trước, không phải nhiệm vụ của mình). Vấn đề là:

- **Encoder** drift dần → sai vị trí sau vài mét (wheel slip, carpet)
- **IMU** có bias → góc θ sai dần theo thời gian
- **LiDAR** đôi khi match sai map → đặc biệt ở vùng symmetric/repetitive

Nếu dùng từng cảm biến riêng lẻ → không đủ chính xác. → Cần **Kalman Filter để fusion**.

---

## 3. CHƯƠNG III — EXTENDED KALMAN FILTER (EKF)

### 3.1 State Vector

$$\hat{x}_k = \begin{bmatrix} x_k \\ y_k \\ \theta_k \end{bmatrix} \in \mathbb{R}^3$$

- $x_k, y_k$: vị trí robot trong world frame (meter)
- $\theta_k$: heading angle (radian), $\theta=0$ là hướng East, tăng ngược chiều kim đồng hồ

### 3.2 Process Model — Tại sao Nonlinear?

Robot TurtleBot 4 là **differential drive** (non-holonomic). Kinematic model:

$$\dot{x} = v\cos\theta, \quad \dot{y} = v\sin\theta, \quad \dot{\theta} = \omega$$

Rời rạc hóa với bước thời gian $\Delta t$:

$$\boxed{x_{k+1} = f(x_k, u_k) = \begin{bmatrix} x_k + v_k \cos(\theta_k)\,\Delta t \\ y_k + v_k \sin(\theta_k)\,\Delta t \\ \theta_k + \omega_k\,\Delta t \end{bmatrix} + w_k}$$

Trong đó:
- $u_k = [v_k,\, \omega_k]^\top$ là control input (lấy từ encoder + IMU)
- $w_k \sim \mathcal{N}(0, Q)$ là process noise
- **Nonlinear vì:** $\cos(\theta_k)$ và $\sin(\theta_k)$ → không thể dùng KF thường → phải dùng **EKF**

### 3.3 Linearization — Jacobian $F_k$

EKF thay $f$ bằng Taylor expansion bậc 1 quanh $\hat{x}_{k-1|k-1}$:

$$F_k = \frac{\partial f}{\partial x}\bigg|_{\hat{x}_{k-1}} = \begin{bmatrix} 1 & 0 & -v_k \sin(\hat{\theta}_{k-1})\,\Delta t \\ 0 & 1 & v_k \cos(\hat{\theta}_{k-1})\,\Delta t \\ 0 & 0 & 1 \end{bmatrix}$$

Giải thích từng phần tử:
- $F_{13} = -v_k\sin\hat\theta\,\Delta t$: khi θ thay đổi, thành phần x thay đổi theo sin
- $F_{23} = v_k\cos\hat\theta\,\Delta t$: tương tự cho y
- Cột 3 dòng 3 = 1: θ ảnh hưởng chính nó (tích phân trực tiếp)

### 3.4 EKF Predict Step

**State prediction** (dùng hàm phi tuyến trực tiếp):

$$\hat{x}_{k|k-1} = f(\hat{x}_{k-1|k-1},\, u_k)$$

**Covariance prediction** (dùng Jacobian linearized):

$$\boxed{P_{k|k-1} = F_k\, P_{k-1|k-1}\, F_k^\top + Q}$$

### 3.5 Process Noise Q

Q mô hình hóa sự không chắc chắn của quá trình chuyển động [3]:

$$Q = \begin{bmatrix} 10^{-6} & 0 & 0 \\ 0 & 10^{-6} & 0 \\ 0 & 0 & 6.25\times10^{-6} \end{bmatrix}$$

**Lý do:**
- $q_x = q_y = (10^{-3}\text{ m})^2$: encoder drift ~1mm/step ở $\Delta t=0.05$s
- $q_\theta = (0.0025\text{ rad})^2$: IMU gyro drift ~2.5 mrad/step

Process noise tuning dựa trên expected odometry drift và gyro drift, consistent với mobile robot tuning guidelines trong [3].

---

### 3.6 Measurement Models — 3 Cảm Biến

**Tần số thực tế trên TurtleBot 4:**
- Encoder (/odom): 62 Hz
- IMU (/imu): 200 Hz
- LiDAR RPLIDAR-A1 (/scan): 5.5 Hz

#### A) Encoder (62 Hz)

Encoder đo wheel velocities → convert sang $v$ và $\omega$ bằng inverse kinematics:

$$z_k^{enc} = \begin{bmatrix} v_{enc} \\ \omega_{enc} \end{bmatrix} = \begin{bmatrix} \frac{r}{2}(\dot\phi_L + \dot\phi_R) \\ \frac{r}{b}(\dot\phi_R - \dot\phi_L) \end{bmatrix} + \nu_k^{enc}$$

Trong đó $r$ là bán kính bánh, $b$ là wheelbase. 

**Quan trọng:** Encoder **không đo state** $[x,y,\theta]$ trực tiếp — nó cung cấp **control input** $u_k = [v_k, \omega_k]^\top$ cho bước predict. Encoder là **process input**, không phải measurement thẳng vào state.

Nhiễu đo:

$$R_{enc} = \begin{bmatrix} (0.02)^2 & 0 \\ 0 & (0.05)^2 \end{bmatrix} = \begin{bmatrix} 4\times10^{-4} & 0 \\ 0 & 2.5\times10^{-3} \end{bmatrix}$$

#### B) IMU (200 Hz)

IMU gyroscope đo angular velocity:

$$z_k^{imu} = \omega_{imu} + \nu_k^{imu}$$

Measurement matrix (chỉ đo $\dot\theta$, không đo $x$, $y$):

$$H_{imu} = \begin{bmatrix} 0 & 0 & 1 \end{bmatrix}$$

Trong implementation: IMU cung cấp $\omega_k$ **để thay thế encoder** $\omega_{enc}$ vì IMU có tần số cao hơn (200 Hz) và chính xác hơn cho rotation. 

Measurement noise:

$$R_{imu} = (0.01)^2 = 10^{-4} \text{ (rad/s)}^2$$

#### C) LiDAR Map Matching (5.5 Hz)

LiDAR scan được match với known map (sử dụng ICP hoặc NDT algorithm) → trả về **position correction** và **confidence score** [6]:

$$z_k^{lidar} = \begin{bmatrix} x_{match} \\ y_{match} \end{bmatrix} + \nu_k^{lidar}$$

Measurement matrix (LiDAR đo $x$, $y$ nhưng không đo $\theta$):

$$H_{lidar} = \begin{bmatrix} 1 & 0 & 0 \\ 0 & 1 & 0 \end{bmatrix}$$

Measurement noise **adaptive** theo confidence score $c \in [0,1]$ [6]:

$$R_{lidar}(c) = \frac{1}{c^2}\begin{bmatrix} (0.10)^2 & 0 \\ 0 & (0.10)^2 \end{bmatrix}$$

### 3.7 EKF Update Step (chung cho mọi cảm biến)

$$S_k = H_k\, P_{k|k-1}\, H_k^\top + R_k \quad \text{(innovation covariance)}$$

$$K_k = P_{k|k-1}\, H_k^\top\, S_k^{-1} \quad \text{(Kalman gain)}$$

$$\tilde{y}_k = z_k - H_k\, \hat{x}_{k|k-1} \quad \text{(innovation)}$$

$$\boxed{\hat{x}_{k|k} = \hat{x}_{k|k-1} + K_k\, \tilde{y}_k}$$

$$\boxed{P_{k|k} = (I - K_k H_k)\, P_{k|k-1}}$$

---

### 3.8 Asynchronous Fusion — Timeline

Following the asynchronous multi-sensor fusion approach proposed by Yuan et al. [5], we implement EKF with prediction at IMU rate (200 Hz) and conditional updates when encoder (62 Hz) or LiDAR (5.5 Hz) measurements arrive. The dual-rate estimation strategy follows Luque-Sola et al. [1], where fast-rate state estimates (200 Hz IMU) are generated while incorporating slow-rate measurements (5.5 Hz LiDAR) using extended prediction intervals.

Các cảm biến có tần số khác nhau. Cách xử lý:

```
t=0.000s  → IMU: predict step
t=0.005s  → IMU: predict step
t=0.016s  → Encoder: predict step với v, ω mới
t=0.020s  → IMU: update step (chỉnh θ̂)
t=0.032s  → Encoder: predict step
t=0.040s  → IMU: predict step
...
t=0.182s  → LiDAR: update step (chỉnh x̂, ŷ) ← major correction
t=0.364s  → LiDAR: update step
...
```

**Nguyên tắc [4]:** mỗi lần nhận measurement từ cảm biến nào → chạy update với $H$, $R$ tương ứng. Bước predict chạy ở IMU rate (200 Hz) hoặc khi có encoder measurement mới.

Asynchronous data fusion architecture được formalized bằng indicator function và diagonal availability matrix như mô tả trong multi-rate Kalman filter literature [1].

---

## 4. CHƯƠNG IV — ADAPTIVE KALMAN FILTER

### 4.1 Tại sao cần Adaptive?

Trong Ch.III, $R$ được giả định cố định. Nhưng thực tế [2][5]:
- Bánh xe lên thảm → $R_{enc}$ tăng (slip nhiều hơn)
- LiDAR vào vùng featureless → $R_{lidar}$ tăng (match kém)
- IMU sau 10 phút → bias drift tăng → $R_{imu}$ tăng

→ Cần tự chỉnh $R$ theo tình trạng thực tế.

### 4.2 Innovation-Based MLE

Adaptive measurement noise covariance $R$ is estimated using innovation-based MLE with sliding window of $N$ samples, similar to the multirate fusion method proposed by Xue and Shao [2].

Ý tưởng: nếu $R$ đúng, thì innovation $\tilde{y}_k$ phải có phân phối:

$$\tilde{y}_k \sim \mathcal{N}(0,\, S_k)$$

Nếu innovation quá lớn so với $S_k$ dự đoán → $R$ đang bị underestimate → tăng $R$ lên.

**Estimator (sliding window $N$ samples) [2]:**

$$\hat{R}_k = \frac{1}{N}\sum_{i=k-N+1}^{k} \tilde{y}_i\, \tilde{y}_i^\top - H\, P_{k|k-1}\, H^\top$$

Trong đó:
- $\tilde{y}_i = z_i - H\hat{x}_{i|i-1}$: innovation tại thời điểm $i$
- $H P H^\top$: phần covariance đến từ process (cần trừ đi để tách riêng $R$)
- $N$: window size

**Clipping để tránh $R$ âm:**

$$\hat{R}_k \leftarrow \max(\hat{R}_k,\, R_{min})$$

### 4.3 Adaptive Strategy Cho Từng Cảm Biến

**LiDAR (primary adaptation):**

LiDAR measurement noise is weighted by map-matching confidence score $c_k$, where $R_{lidar} = \sigma_{base}^2 / c_k^2$ following the confidence-based adaptation strategy in [6]:

$$R_{lidar,k} = \frac{(0.10)^2}{c_k^2} \cdot I_2$$

Trong đó $c_k$ là confidence score từ map matching. Kết hợp với MLE [2]:

$$R_{lidar,k} = \alpha \hat{R}_{MLE,k} + (1-\alpha) R_{conf,k}$$

với $\alpha \in [0,1]$ là blending weight (typically $\alpha = 0.5$).

**Encoder (terrain-dependent):**

$$R_{enc,k} = \hat{R}_{MLE,k}^{enc}$$

Window $N=30$ (30 encoder measurements ≈ 0.5 giây ở 62 Hz).

**IMU (drift-dependent):**

Window $N=30$ IMU samples = 0.15 giây (do IMU 200Hz).

$$R_{imu,k} = \hat{R}_{MLE,k}^{imu}$$

### 4.4 Adaptation Flow

```
Mỗi bước update:
1. Tính innovation: ỹ = z - H·x̂
2. Đẩy ỹ vào sliding window
3. Mỗi N steps: cập nhật R̂ theo MLE [2]
4. Dùng R̂ mới cho bước update tiếp theo
```

---

## 5. CHƯƠNG VI — MAP MATCHING CONFIDENCE

### 5.1 Ánh Xạ Sang Ch.VI

Ch.VI trong chương trình DSP là **DOA estimation** (Direction of Arrival). Trong bài toán của mình, không có DOA truyền thống (không có antenna array). Thay vào đó, chúng ta ánh xạ **map-matching confidence** vào framework Ch.VI như sau:

| DOA truyền thống | Map matching tương đương |
|---|---|
| Signal bearing từ source | Bearing của robot trong map |
| Noise from environment | Scan residual từ match |
| Array steering vector | LiDAR point distribution |
| DOA confidence | Map match confidence score |

**Justification cho giáo viên:** Map matching về bản chất là bài toán **localization from spatial signal** — estimate vị trí từ phân bố spatial của LiDAR returns, tương tự DOA estimate bearing từ phase difference của sensor array.

### 5.2 Confidence Score

Map matching (ICP hoặc NDT) trả về confidence score dựa trên scan residual [6]:

$$c_k = 1 - \frac{\epsilon_k}{\epsilon_{max}}$$

Trong đó $\epsilon_k$ là **mean scan residual** (average distance từ mỗi LiDAR point đến nearest map point):

$$\epsilon_k = \frac{1}{|P|} \sum_{p \in P} \min_{m \in M} \|p - m\|$$

- $P$: tập điểm LiDAR scan hiện tại
- $M$: tập điểm trong known map
- $\epsilon_{max}$: threshold (ví dụ 0.5 m)

### 5.3 Fallback Logic

When LiDAR confidence drops below threshold ($c_k < 0.3$), the measurement update is skipped and filter operates in predict-only mode using encoder odometry, following the fault-tolerant strategy in [7]:

$$\text{Trust LiDAR if } c_k > 0.7 \Rightarrow R_{lidar} \text{ nhỏ}$$
$$\text{Partial trust if } 0.3 \leq c_k \leq 0.7 \Rightarrow R_{lidar} \text{ trung bình}$$
$$\text{Ignore LiDAR if } c_k < 0.3 \Rightarrow R_{lidar} \to \infty \text{ (skip update)}$$

Khi LiDAR bị ignore → chỉ dùng encoder odometry (predict-only, không update). **Position uncertainty $P$ sẽ tăng dần** cho đến khi LiDAR recover [7].

---

## 6. TỔNG PIPELINE

```
[Encoder 62Hz]  →  v_k, ω_k  →  Predict (EKF)
                                  x̂ = f(x̂, v, ω)
                                  P = F·P·F' + Q

[IMU 200Hz]     →  ω_imu     →  Update θ̂
                                  H_imu = [0 0 1]
                                  Adapt R_imu (MLE) [2]

[LiDAR 5.5Hz]   →  [Δx,Δy]  →  Update x̂, ŷ
                   conf_k        H_lidar = [1 0 0; 0 1 0]
                                  R_lidar = f(conf_k) + MLE [6]

[Output]        →  [x̂, ŷ, θ̂] world frame
                →  Path planner → waypoint navigation
```

---

## 7. VALIDATION (Python Simulation)

**Test trajectory:** Square path $(0,0) \to (5,0) \to (5,5) \to (0,5) \to (0,0)$

**Inject failures:**
- t=10s: Encoder drift tăng 3x (simulate carpet transition)
- t=25s: LiDAR confidence drop xuống 0.1 (featureless wall corridor)
- t=40s: IMU bias spike 0.05 rad/s (gyro drift)

**Metrics [3][5]:**
- RMSE position < 0.10 m (normal operation), < 0.25 m (degraded sensor)
- RMSE θ < 5° = 0.087 rad
- Recovery time sau LiDAR fail < 10 giây
- Innovation consistency: NIS (Normalized Innovation Squared) statistic

**Baseline comparisons:**
- Standard EKF với fixed $R$ matrices
- Dead-reckoning (encoder odometry only)
- Single-rate EKF downsampling all sensors to 5.5 Hz

Expected results based on literature [5]: localization error approximately 8-10 cm under normal conditions, degrading to 20-25 cm during sensor failures with adaptive recovery.

---

## 8. MAP TỚI 3 CHƯƠNG

| Chương | Nội dung DSP | Áp dụng trong bài toán | References |
|---|---|---|---|
| **Ch.III** | Kalman Filter | EKF fuse encoder + IMU + LiDAR, state [x,y,θ], asynchronous multi-rate fusion | [1][4][5] |
| **Ch.IV** | Adaptive Filter | Adaptive R cho từng cảm biến theo terrain + confidence, innovation-based MLE | [2][6] |
| **Ch.VI** | DOA / Spatial Estimation | Map-matching confidence như DOA-analog, fallback logic, spatial signal processing | [6][7] |

---

## REFERENCES

[1] M. Á. Luque-Sola, C. Sagüés, and L. Montano, "Nonuniform Dual-Rate Extended Kalman-Filter-Based Sensor Fusion for Path-Following Control of a Holonomic Mobile Robot with Four Mecanum Wheels," *Applied Sciences*, vol. 12, no. 7, p. 3560, 2022, doi: 10.3390/app12073560.

[2] X. Xue and Y. Shao, "The Fractional Kalman Filter‐Based Asynchronous Multirate Sensor Information Fusion," *Complexity*, vol. 2018, Article ID 1450353, 2018, doi: 10.1155/2018/1450353.

[4] J. A. López-Orozco, J. M. de la Cruz, E. Besada, and P. Ruipérez, "An Asynchronous, Robust, and Distributed Multisensor Fusion System for Mobile Robots," *Journal of Robotic Systems*, vol. 17, no. 6, pp. 314–330, 2000, doi: 10.1177/02783640022067869.

[5] D. Yuan et al., "Application of multi-sensor fusion localization algorithm based on recurrent neural networks," *Scientific Reports*, vol. 15, Article 8236, 2025, doi: 10.1038/s41598-025-90492-4.

[6] H. Li et al., "EKF-Based Fusion of Wi-Fi/LiDAR/IMU for Indoor Localization and Navigation," *arXiv preprint arXiv:2509.23118*, 2025.

[3] D. Martínez, J. Á. Acosta, J. M. Mesas-Carrascosa, and Á. Ollero, "Dual-Rate Extended Kalman Filter Based Path-Following Motion Control for an Unmanned Ground Vehicle: Realistic Simulation," *Sensors*, vol. 21, no. 22, p. 7557, 2021, doi: 10.3390/s21227557.

[7] M. Kheirandish, E. Azadi Yazdi, and M. Mohammadi, "A fault-tolerant sensor fusion in mobile robots using multiple model Kalman filters," *Robotics and Autonomous Systems*, vol. 161, p. 104339, 2023, doi: 10.1016/j.robot.2022.104339.

---
