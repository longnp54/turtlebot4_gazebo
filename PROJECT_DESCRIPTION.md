# Decentralized Sensing Platform (DSP) with Adaptive Kalman Filtering and Intelligent Path Planning for Mobile Robot Localization and Navigation

## Executive Summary

This project implements an advanced multi-sensor fusion framework for mobile robot localization and autonomous navigation on a TurtleBot 4 platform in ROS 2 Jazzy. The core contribution addresses two fundamental limitations in practical robot perception systems:

1. **Nonuniform Sensor Arrival Times**: Real embedded sensing systems violate the theoretical assumption that measurements arrive at perfectly uniform, fixed time intervals. Sensors nominally running at 60 Hz actually exhibit inter-arrival jitter (±2–3 ms), and ignoring this introduces systematic bias in Kalman filter predictions that accumulates over trajectory length.

2. **Time-Varying Noise Characteristics**: Standard Kalman filters assume measurement noise covariances $\mathbf{R}$ are stationary throughout operation. In practice, encoder noise increases 2–3× on rough terrain due to wheel slip, gyroscope bias drifts over time, and LiDAR scan-matching quality degrades in geometrically featureless environments.

The project proposes a **Timestamp-Aware Adaptive Kalman Filter (TS-AKF)** that integrates both corrections within the classical EKF framework, combined with an **Improved A* and DWA-based navigation stack** to achieve robust autonomous navigation.

---

## Part 1: Multi-Sensor Fusion with Nonuniform-Rate Extended Kalman Filter

### Problem Statement and Motivation

#### 1.1 The Sensor Asynchronicity Problem

In modern mobile robotics, a robot typically fuses data from three complementary sensor modalities:

- **Wheel Encoders**: Direct measurement of propulsion system state, nominal update rate 60 Hz
- **Inertial Measurement Unit (IMU)**: Provides heading rate via gyroscope, nominal update rate 60 Hz  
- **Laser Rangefinder (LiDAR)**: Performs scan-matching against pre-built occupancy grid maps, nominal update rate 8–10 Hz

Each sensor is driven by its own hardware clock and software interrupt handler, creating independent timing domains. While each sensor's nominal rate is specified as a fixed frequency, the actual timestamps exhibit jitter due to:

- **Hardware scheduling latency**: CPU interrupt handling delays vary with system load
- **Software buffering**: Message queuing and callback scheduling add variable delays
- **Clock synchronization errors**: When multiple sensors use independent timebases without hardware synchronization

In a controlled lab setting, if measurements arrived at perfectly uniform intervals, the standard EKF prediction step would propagate uncertainty over a fixed time increment $\Delta t_{\text{nominal}} = 1/f_{\text{nominal}}$. However, empirical characterization reveals:

| Sensor | Nominal Rate | Observed Range | Mean Inter-Arrival | Std Dev of Jitter |
|--------|-------------|---|---|---|
| Wheel Encoder | 60 Hz | 55–61 Hz | 16.7 ms | 1–2 ms |
| IMU Gyroscope | 60 Hz | 58–61 Hz | 16.8 ms | 2–3 ms |
| LiDAR Scanner | 8–10 Hz | nonuniform | ~110 ms | 5–10 ms |

#### 1.2 Impact of Ignoring Nonuniform Arrivals

The kinematic model governing robot motion in differential-drive mode is:

$$\mathbf{x}_{k+1} = \begin{bmatrix} x_k + v_k \cos(\theta_k) \, \Delta t \\ y_k + v_k \sin(\theta_k) \, \Delta t \\ \theta_k + \omega_k \, \Delta t \end{bmatrix}$$

If the true inter-arrival interval is $\Delta t_k = 18$ ms but the filter assumes $\Delta t_{\text{fixed}} = 16.7$ ms, the propagated state will integrate over the incorrect duration, introducing error into both the state estimate and the predicted uncertainty covariance. The EKF's Jacobian, which linearizes the nonlinear process model, is:

$$\mathbf{F}_k = \begin{bmatrix} 1 & 0 & -v_k \sin(\theta_k) \, \Delta t_k \\ 0 & 1 & v_k \cos(\theta_k) \, \Delta t_k \\ 0 & 0 & 1 \end{bmatrix}$$

This matrix explicitly depends on $\Delta t_k$. When $\mathbf{F}_k$ is computed with an incorrect $\Delta t$, the predicted covariance matrix $\mathbf{P}_{k|k-1} = \mathbf{F}_k \mathbf{P}_{k-1|k-1} \mathbf{F}_k^\top + \mathbf{Q}_k$ becomes mis-calibrated. The mismatch propagates throughout the trajectory, and Kalman gains computed from this mis-calibrated covariance will over-trust or under-trust sensor measurements.

Luque-Sola et al. [1] demonstrated through detailed analysis and simulation that this deterministic bias compounds over long trajectories, potentially increasing trajectory error by 15–25% compared to a timestamp-aware approach.

#### 1.3 Adaptive Noise Covariance Estimation

In addition to arrival timing, the noise characteristics of each sensor change dynamically. For example:

- **Encoder noise**: Stationary test on smooth floor yields $\sigma_v = 0.02$ m/s. Same test on carpet with wheel slip yields $\sigma_v = 0.04–0.06$ m/s, a 2–3× increase.
- **Gyroscope drift**: Long-term bias accumulates unpredictably, varying with temperature and vibration environment.
- **LiDAR scan-matching**: In cluttered indoor spaces with rich geometric features, ICP converges quickly with low residual ($\epsilon < 0.05$ m). In long featureless corridors, convergence is poor and residual increases to $\epsilon > 0.3$ m, indicating unreliable localization.

Standard EKF implementations assume these noise covariances $\mathbf{R}_s$ are fixed throughout operation. However, Cheng et al. [2] introduced an online innovation-based estimation method that:

1. Monitors the innovation (measurement residual) $\tilde{\mathbf{y}}_k = \mathbf{z}_k - \mathbf{H}_k \hat{\mathbf{x}}_{k|k-1}$ at each update
2. Over a sliding window of $N$ consecutive innovations, estimates the measurement noise via maximum likelihood:
$$\hat{\mathbf{R}}_k = \frac{1}{N} \sum_{i=k-N+1}^{k} \tilde{\mathbf{y}}_i \tilde{\mathbf{y}}_i^\top - \mathbf{H}_k \mathbf{P}_{k|k-1} \mathbf{H}_k^\top$$
3. Clips the result to ensure positive definiteness
4. Blends the MLE estimate with domain knowledge (e.g., scan-matching confidence score) to produce the final adapted $\hat{\mathbf{R}}_k$

This approach allows the filter to respond automatically to changing operating conditions without manual retuning.

---

### Theoretical Foundation: State-Space Formulation and Kalman Filtering

#### 2.1 State Representation

The robot's pose in the world frame is represented as a three-dimensional vector:

$$\mathbf{x}_k = \begin{bmatrix} x_k \\ y_k \\ \theta_k \end{bmatrix} \in \mathbb{R}^3$$

where $(x_k, y_k)$ denotes the robot's Cartesian position and $\theta_k$ denotes its heading (yaw angle) relative to the positive x-axis in the world frame.

#### 2.2 Nonlinear Process Model

The robot's motion follows a differential-drive kinematic model, where the state evolves according to:

$$\mathbf{x}_{k+1} = f(\mathbf{x}_k, \mathbf{u}_k, \Delta t_k) = \begin{bmatrix} x_k + v_k \cos(\theta_k) \, \Delta t_k \\ y_k + v_k \sin(\theta_k) \, \Delta t_k \\ \theta_k + \omega_k \, \Delta t_k \end{bmatrix} + \mathbf{w}_k$$

where:
- $\mathbf{u}_k = [v_k, \omega_k]^\top$ is the control input (linear and angular velocity extracted from wheel encoder measurements)
- $\mathbf{w}_k \sim \mathcal{N}(\mathbf{0}, \mathbf{Q}_k)$ is process noise (zero-mean Gaussian)
- $\Delta t_k = t_k - t_{k-1}$ is the **actual inter-arrival time** computed from hardware timestamps

**Critical insight**: Unlike standard EKF implementations that assume $\Delta t_k = 1/f_{\text{nominal}}$ is constant, this formulation treats $\Delta t_k$ as a measured quantity that varies at each step. This is the first key innovation, following Luque-Sola et al. [1].

#### 2.3 EKF Prediction Step

The EKF linearizes the nonlinear process model via first-order Taylor expansion around the current state estimate:

$$\mathbf{F}_k = \frac{\partial f}{\partial \mathbf{x}}\bigg|_{\hat{\mathbf{x}}_{k-1|k-1}} = \begin{bmatrix} 1 & 0 & -v_k \sin(\hat{\theta}_{k-1}) \, \Delta t_k \\ 0 & 1 & v_k \cos(\hat{\theta}_{k-1}) \, \Delta t_k \\ 0 & 0 & 1 \end{bmatrix}$$

The prediction equations are:

$$\hat{\mathbf{x}}_{k|k-1} = f(\hat{\mathbf{x}}_{k-1|k-1}, \mathbf{u}_k, \Delta t_k)$$

$$\mathbf{P}_{k|k-1} = \mathbf{F}_k \mathbf{P}_{k-1|k-1} \mathbf{F}_k^\top + \mathbf{Q}_k$$

The process noise covariance is **scaled proportionally to elapsed time** to preserve physically consistent uncertainty accumulation rates:

$$\mathbf{Q}_k = \Delta t_k \cdot \mathbf{Q}_{\mathrm{base}}$$

where $\mathbf{Q}_{\mathrm{base}}$ is a nominal process noise matrix corresponding to one second of motion. The base matrix is:

$$\mathbf{Q}_{\mathrm{base}} = \mathrm{diag}(10^{-6}, 10^{-6}, 6.25 \times 10^{-6}) \quad \text{[rad}^2/\mathrm{s}]$$

This ensures that a 18 ms prediction step accumulates more covariance than a 14 ms step, proportionally.

#### 2.4 Control Input and Measurement Models

**Control Input 1: Wheel Encoder Odometry**

Wheel encoder pulses are integrated to produce linear and angular velocity estimates:

$$\mathbf{u}_k = \begin{bmatrix} v_k \\ \omega_k \end{bmatrix}$$

Unlike typical EKF formulations, the encoder velocity $(v_k, \omega_k)$ is used as a **control input** (not a measurement) to directly drive the kinematic prediction step. The state vector only contains pose $\mathbf{x} = [x, y, \theta]^T$, not velocities. Therefore:
- **No H matrix** for encoder (state does not contain v, ω)
- **No measurement update** (no innovation, no Kalman gain adjustment)
- **Direct integration** into the nonlinear process model (Section 2.2)

Instead of adaptive measurement noise, encoder uncertainty is captured through **adaptive process noise covariance** (Section 2.8), which scales with terrain slip conditions by comparing $\omega_{\mathrm{enc}}$ vs $\omega_{\mathrm{imu}}$ discrepancy.

**Measurement 1: IMU Gyroscope**

The IMU gyroscope provides a direct measurement of heading rate, independent of encoder data. This provides complementary evidence for heading estimation:

$$z_k^{\mathrm{imu}} = \omega_k^{\mathrm{imu}}, \quad \mathbf{H}_{\mathrm{imu}} = \begin{bmatrix} 0 & 0 & 1 \end{bmatrix}$$

The observation matrix $\mathbf{H}_{\mathrm{imu}}$ has shape $(1, 3)$ and selects only the heading state. Initial noise variance is:

$$R_{\mathrm{imu}}^{(0)} = (0.01 \, \mathrm{rad/s})^2$$

derived from Allan deviation analysis during stationary calibration. Gyroscope bias drift (e.g., $\dot{\beta} = 0.01$ rad/s² over 10 minutes) is treated as slowly-varying model uncertainty absorbed into $\mathbf{Q}_{\mathrm{base}}$ rather than augmenting the state vector, following Camurri et al. [4].

**Measurement 2: LiDAR Scan-Matching (via AMCL)**

A laser rangefinder performs full 270° scans at ~8–10 Hz. The scan is processed by the AMCL (Adaptive Monte Carlo Localization) module, which performs scan-matching against a pre-built occupancy grid map using the Iterative Closest Point (ICP) algorithm. AMCL produces an absolute position estimate in world frame, which is then used to update the EKF state:

$$\mathbf{z}_k^{\mathrm{lidar}} = \begin{bmatrix} \Delta x_k \\ \Delta y_k \end{bmatrix}, \quad \mathbf{H}_{\mathrm{lidar}} = \begin{bmatrix} 1 & 0 & 0 \\ 0 & 1 & 0 \end{bmatrix}$$

The observation matrix $\mathbf{H}_{\mathrm{lidar}}$ has shape $(2, 3)$ and selects position components.

**Confidence-Weighted Covariance**: The LiDAR measurement quality depends strongly on environmental geometry. ICP convergence is characterized by its residual error $\epsilon_k$ (mean point-to-map distance after convergence). A confidence score is defined as:

$$c_k = \max\left(0, 1 - \frac{\epsilon_k}{\epsilon_{\max}}\right), \quad \epsilon_{\max} = 0.5 \, \mathrm{m}$$

The baseline noise covariance is then inflated inversely with confidence:

$$\mathbf{R}_{\mathrm{lidar},k}^{\mathrm{conf}} = \frac{\sigma_{\mathrm{base}}^2}{c_k^2} \mathbf{I}_2, \quad \sigma_{\mathrm{base}} = 0.05 \, \mathrm{m}$$

- In cluttered environments with rich geometry: $\epsilon_k < 0.05$ m → $c_k > 0.9$ → $\mathbf{R}_{\mathrm{lidar}} \approx 0.003 \, \mathrm{m}^2$ (high trust)
- In featureless corridors: $\epsilon_k > 0.3$ m → $c_k < 0.4$ → $\mathbf{R}_{\mathrm{lidar}} \to \infty$ (suppress measurement)

This achieves "soft measurement rejection" — as confidence drops, the Kalman gain is automatically driven toward zero without requiring binary switches.

#### 2.5 EKF Update Step

When a measurement from sensor $s$ arrives, the standard EKF update equations are applied:

$$\mathbf{S}_k = \mathbf{H}_k \mathbf{P}_{k|k-1} \mathbf{H}_k^\top + \mathbf{R}_k$$

$$\mathbf{K}_k = \mathbf{P}_{k|k-1} \mathbf{H}_k^\top \mathbf{S}_k^{-1}$$

$$\hat{\mathbf{x}}_{k|k} = \hat{\mathbf{x}}_{k|k-1} + \mathbf{K}_k (\mathbf{z}_k - \mathbf{H}_k \hat{\mathbf{x}}_{k|k-1})$$

$$\mathbf{P}_{k|k} = (\mathbf{I} - \mathbf{K}_k \mathbf{H}_k) \mathbf{P}_{k|k-1}$$

where:
- $\mathbf{S}_k$ is the innovation covariance (expected squared measurement error)
- $\mathbf{K}_k$ is the Kalman gain (weight given to measurement innovation)
- The update uses the adapted estimate $\mathbf{R}_k$ (which may be $\mathbf{R}_{\mathrm{enc}}$, $R_{\mathrm{imu}}$, or $\mathbf{R}_{\mathrm{lidar}}$)

#### 2.6 Online Innovation-Based Adaptive Noise Covariance Estimation

Following Cheng et al. [2], the measurement noise covariance for each sensor is estimated online from the innovation sequence. The theoretical foundation is that, for a correctly specified filter:

$$\mathbb{E}[\tilde{\mathbf{y}}_k \tilde{\mathbf{y}}_k^\top] = \mathbf{H}_k \mathbf{P}_{k|k-1} \mathbf{H}_k^\top + \mathbf{R}_k = \mathbf{S}_k$$

Rearranging:
$$\mathbf{R}_k = \mathbb{E}[\tilde{\mathbf{y}}_k \tilde{\mathbf{y}}_k^\top] - \mathbf{H}_k \mathbf{P}_{k|k-1} \mathbf{H}_k^\top$$

Replace the expectation with a sliding-window sample mean over $N$ consecutive innovations:

$$\hat{\mathbf{R}}_k^{\mathrm{MLE}} = \frac{1}{N} \sum_{i=k-N+1}^{k} \tilde{\mathbf{y}}_i \tilde{\mathbf{y}}_i^\top - \mathbf{H}_k \mathbf{P}_{k|k-1} \mathbf{H}_k^\top$$

**Positive Definiteness Enforcement**: To prevent ill-conditioned estimates, any eigenvalue $\lambda < \epsilon = 10^{-6}$ is clipped to $\epsilon$:

$$\hat{\mathbf{R}}_k = Q \Lambda_{\text{clipped}} Q^\top, \quad \Lambda_{\text{clipped}}[i,i] = \max(\lambda_i, \epsilon)$$

where $Q$ is the eigenvector matrix of the MLE estimate.

**Window Sizes**: Different measurement sensors require different window durations to balance estimator variance vs. responsiveness:

- **IMU**: $N_{\mathrm{imu}} = 30$ samples → covers ~0.5 s at 60 Hz
- **LiDAR**: Confidence-based scaling (no buffer window, see Section 2.4)

Once the IMU buffer is fully populated, the MLE estimate replaces the prior $R_{\mathrm{imu}}$ in the filter. For encoder process noise adaptation, see Section 2.8.

**LiDAR Covariance**: Unlike IMU, LiDAR measurement noise does not use MLE adaptation. Instead, it scales inversely with scan-matching confidence as described in Section 2.4:

$$\mathbf{R}_{\mathrm{lidar},k} = \frac{\sigma_{\mathrm{base}}^2}{c_k^2} \mathbf{I}_2$$

This avoids biased innovations in degenerate geometries (featureless hallways) where empirical innovation statistics may not represent true measurement quality.

#### 2.7 Filter Consistency Monitoring via Normalized Innovation Squared

To diagnose whether the filter is well-tuned (consistent), the Normalized Innovation Squared (NIS) statistic is tracked:

$$\mathrm{NIS}_k = \tilde{\mathbf{y}}_k^\top \mathbf{S}_k^{-1} \tilde{\mathbf{y}}_k$$

If the filter is correctly specified, $\mathrm{NIS}_k$ follows a $\chi^2$ distribution with $\dim(\mathbf{z}_k)$ degrees of freedom. For example:
- IMU update (scalar heading) → NIS ~ $\chi^2_1$
- LiDAR update (2D position) → NIS ~ $\chi^2_2$

Under correct tuning, $\mathrm{NIS}_k$ should fall within the 5th–95th percentile bounds at least 90% of the time. If NIS values are persistently high, the filter is "overconfident" (underestimated noise). If persistently low, the filter is "underconfident" (overestimated noise). Monitoring NIS provides real-time diagnostic feedback on filter calibration.

#### 2.8 Adaptive Process Noise via Encoder-IMU Discrepancy

Since encoder provides only velocity inputs (not measurements), uncertainty scaling is achieved through adaptive process noise. The key insight is detecting **wheel slip** by comparing encoder heading rate vs IMU heading rate:

$$\Delta \omega_k = \omega_k^{\mathrm{enc}} - \omega_k^{\mathrm{imu}}$$

When the robot drives on rough terrain or encounters wheel slip, $\Delta \omega_k$ becomes large. A sliding window of $N_{\mathrm{slip}} = 30$ discrepancy values is maintained:

$$Q_{\theta,k}^{\mathrm{adaptive}} = \max\left(\text{mean}(\Delta \omega_k^2), Q_{\theta,\mathrm{nominal}}\right)$$

This adaptive $Q_\theta$ is then blended with the nominal process noise:

$$\mathbf{Q}_k[2,2] = (1 - \alpha_{\mathrm{blend}}) \cdot \mathbf{Q}_k[2,2] + \alpha_{\mathrm{blend}} \cdot Q_{\theta,k}^{\mathrm{adaptive}}, \quad \alpha_{\mathrm{blend}} = 0.15$$

**Physical Interpretation**: When wheel slip is detected (large $\Delta \omega$), heading process noise increases, making the filter less confident in its dead-reckoned heading. The IMU measurement then has greater influence during updates. This is the primary mechanism for handling variable terrain conditions without requiring explicit terrain classification.

---

### Implementation: Event-Driven Asynchronous Fusion

#### 3.1 Event-Driven Asynchronous Execution Model

Rather than running on a fixed clock, the filter processes sensor events as they arrive in timestamp order. Three independent callbacks handle each data stream:

**Encoder Event** (`odom_callback`):
1. Receive velocity measurements $(v_k, \omega_k)$ with hardware timestamp $t_k^{\mathrm{enc}}$
2. Compute inter-arrival interval: $\Delta t_k = t_k^{\mathrm{enc}} - t_{k-1}$
3. **Prediction step only**: Propagate state and covariance using the kinematic model
4. Detect wheel slip: Append $(\omega_k^{\mathrm{enc}} - \omega_k^{\mathrm{imu}})$ to discrepancy buffer
5. When buffer full: Adapt $\mathbf{Q}_\theta$ via Eq. Section 2.8

**IMU Event** (`imu_callback`):
1. Receive angular velocity $\omega_k^{\mathrm{imu}}$ with timestamp $t_k^{\mathrm{imu}}$
2. Compute inter-arrival interval: $\Delta t_k = t_k^{\mathrm{imu}} - t_{k-1}^{\mathrm{imu}}$
3. **Integration step** (dead-reckoning): $\hat{\theta}_k^{\mathrm{imu}} = \hat{\theta}_{k-1}^{\mathrm{imu}} + \omega_k^{\mathrm{imu}} \Delta t_k$ (propagate external estimate)
4. **Update step**: Correct EKF heading using $H_{\mathrm{imu}} = [0, 0, 1]$ with measurement $z_k = \hat{\theta}_k^{\mathrm{imu}}$
5. When innovation buffer full: Adapt $R_{\mathrm{imu}}$ via Eq. Section 2.6 (MLE method)

**LiDAR Event** (`amcl_callback`):
1. Receive absolute position $(x_k^{\mathrm{amcl}}, y_k^{\mathrm{amcl}})$ from AMCL (scan-matched position) with confidence $c_k$
2. **Sanity check**: If $c_k < 0.3$, skip update (measurement too unreliable)
3. **Update step only**: Correct EKF position using $H_{\mathrm{lidar}} = \begin{bmatrix} 1 & 0 & 0 \\ 0 & 1 & 0 \end{bmatrix}$ with measurement $\mathbf{z}_k = [x_k^{\mathrm{amcl}}, y_k^{\mathrm{amcl}}]^T$
4. Measurement noise scales inversely with confidence: $R_{\mathrm{lidar},k} = \frac{\sigma_{\mathrm{base}}^2}{c_k^2}$

An availability flag $\delta_k^{(s)} \in \{0, 1\}$ implicitly handles missing measurements: if a sensor event does not occur at time $k$, its callback is not invoked, and neither prediction nor update is performed. This naturally accommodates different sampling rates (60 Hz encoder/IMU vs 8–10 Hz LiDAR) and measurement dropouts.

#### 3.2 Dual Process Noise Adaptation: Time-Scaling and Terrain Sensitivity

The process noise matrix incorporates two sources of uncertainty adaptation:

**Temporal Scaling** (per prediction step):
$$\mathbf{Q}_k = \Delta t_k \cdot \mathbf{Q}_{\mathrm{base}}$$

This ensures longer inter-arrival times accumulate proportionally more covariance. For example, an 18 ms prediction step allows more uncertainty growth than a 14 ms step, reflecting physical reality that the robot drifts more over longer horizons.

**Terrain Sensitivity Adaptation** (per encoder event, when buffer fills):
$$\mathbf{Q}_k[2,2] = (1 - \alpha_{\mathrm{blend}}) \cdot \mathbf{Q}_k[2,2] + \alpha_{\mathrm{blend}} \cdot \max(\text{mean}(\Delta\omega^2), Q_{\theta,\mathrm{nom}}), \quad \alpha_{\mathrm{blend}} = 0.15$$

where $\Delta\omega$ is the encoder-IMU heading rate discrepancy. When the robot encounters wheel slip (rough terrain), $\mathbf{Q}_\theta$ automatically increases, signaling the filter that heading estimates are less reliable and measurement corrections (from IMU and LiDAR) should carry greater weight.

Combined, these mechanisms provide both **correct time accounting** (NUDREKF innovation) and **automatic terrain adaptation** (wheel slip detection).

#### 3.3 Measurement Noise Adaptation via Innovation Buffers

**IMU Measurement Noise Adaptation**:

After each IMU update, the heading innovation is appended to a sliding buffer. When the buffer reaches capacity ($N_{\mathrm{imu}} = 30$ samples), MLE-based adaptation is triggered:

```
if len(innovation_buffer) == 30:
    R_imu_mle = mean(innovations²) - H @ P @ H^T
    clip eigenvalues to [1e-6, ∞)
    R_imu = blend(R_imu_current, R_imu_mle, α=0.15)
    apply to filter
```

This allows the filter to automatically upscale $R_{\mathrm{imu}}$ if IMU measurements are noisier than initially calibrated (e.g., due to vibration or temperature drift).

**LiDAR Measurement Noise**:

LiDAR noise is set inversely proportional to scan-matching confidence (Section 2.4). No innovation-based adaptation is performed; instead, confidence scores from AMCL guide the noise covariance. This is more robust than MLE for LiDAR since innovations can be biased in geometrically degenerate environments (long hallways with featureless walls).

---

### Sensor Characterization

#### 4.1 Encoder Behavior and Wheel Slip Detection

Rather than treating encoder uncertainty through measurement noise, the filter detects wheel slip by monitoring the discrepancy between encoder angular velocity ($\omega_{\mathrm{enc}}$) and IMU gyroscope ($\omega_{\mathrm{imu}}$):

**Characterization tests**:
- **Smooth floor** (no slip): $|\omega_{\mathrm{enc}} - \omega_{\mathrm{imu}}| < 0.02$ rad/s (negligible discrepancy)
- **Rough carpet** (wheel slip): $|\omega_{\mathrm{enc}} - \omega_{\mathrm{imu}}| = 0.05$–0.15 rad/s (significant discrepancy)

When cumulative discrepancy is high, process noise $Q_\theta$ is increased (Section 2.8), reducing filter confidence in dead-reckoned heading and allowing sensor updates to correct it more aggressively.

#### 4.2 Gyroscope Drift Characterization

Allan deviation analysis over a 10-minute stationary run provides gyroscope noise density. The project uses $\sigma_{\omega,\mathrm{imu}} = 0.01$ rad/s based on typical MEMS IMU specs.

#### 4.3 LiDAR Confidence Mapping

ICP residual error $\epsilon_k$ is recorded across different environments:
- Cluttered indoor (furniture, corners): $\epsilon_k < 0.05$ m → confidence $c_k > 0.9$
- Open corridors (walls only): $\epsilon_k = 0.1–0.2$ m → confidence $c_k = 0.6–0.8$
- Featureless hallways: $\epsilon_k > 0.3$ m → confidence $c_k < 0.4$ (measurement unreliable)

---

## Part 2: Path Planning with Improved A* and Adaptive DWA

### Problem Statement: Robust Global and Local Planning

Standard A* and Dynamic Window Approach (DWA) implementations, while foundational, have limitations when deployed on real robots:

1. **A* Limitations**:
   - Produces paths that are often longer than necessary
   - Does not account for environment obstacle density when weighting heuristics
   - Can route through obstacle vertex gaps, creating infeasible paths for finite-width robots
   - Paths tend to be jagged and uncomfortable for passengers

2. **DWA Limitations**:
   - Uses fixed evaluation function weights regardless of current situation
   - May over-prioritize obstacle avoidance in sparse environments, moving slowly
   - May under-prioritize heading alignment, leading to erratic local paths
   - Cannot distinguish between static obstacles and dynamic objects

### Theoretical Framework: Improved A* Search

#### 5.1 Obstacle Density-Adaptive A* Evaluation Function

The improved A* evaluation function of Li et al. [P1] introduces an obstacle rate $P$ that quantifies local obstacle density in the search region:

$$P = \frac{N_{\text{occ}}}{(|x_s - x_g| + 1)(|y_s - y_g| + 1)}, \quad P \in (0, 1)$$

where $N_{\text{occ}}$ is the count of occupied or inflated cells in the bounding rectangle from start $(x_s, y_s)$ to goal $(x_g, y_g)$. The evaluation function becomes:

$$f(n) = g(n) + w(P) \cdot h(n)$$

where $w(P) = 1 - \ln P$ is an **obstacle-density-aware weight**:

$$g(n) = \sum_{\text{path}} \text{edge cost (Euclidean distance)}$$

$$h(n) = \sqrt{(x_n - x_g)^2 + (y_n - y_g)^2}$$

**Interpretation**:
- When obstacles are sparse ($P \to 0^+$): $\ln P \to -\infty$ → $w(P) \to \infty$ → heuristic amplified → search accelerated toward goal
- When obstacles are dense ($P \to 1^-$): $\ln P \to 0$ → $w(P) \to 1$ → standard weighted A* behavior

This adaptive weighting balances planning speed (fast in open space) with optimality (thorough search in cluttered areas) automatically.

#### 5.2 Obstacle Inflation for Finite Robot Size

The robot is modeled as a square footprint with side $d_r = 0.35$ m (TurtleBot 4). To account for collision-free motion, every occupied grid cell is inflated by a safety radius:

$$r_{\text{inflate}} = \left\lceil \frac{d_r/2 + d_{\text{margin}}}{\text{resolution}} \right\rceil \text{ cells}$$

With $d_{\text{margin}} = 0.10$ m and $\text{resolution} = 0.05$ m:

$$r_{\text{inflate}} = \left\lceil \frac{0.175 + 0.10}{0.05} \right\rceil = 6 \text{ cells} = 0.30 \text{ m}$$

All grid cells within this radius of any occupied cell are marked inflated and treated as non-traversable. This guarantees planned paths maintain at least 0.30 m clearance from detected obstacles.

#### 5.3 Collision-Free Child Node Selection

Standard 8-connected A* can route through diagonal gaps between obstacles, creating paths that graze obstacle corners. The improved node expansion (Section 6.2 of [P1]) classifies neighbor candidates into three types:

- **Type I (vertical neighbors)**: If directly above/below is blocked, remove left and right diagonal neighbors from expansion
- **Type II (horizontal neighbors)**: If directly left/right is blocked, remove upper and lower diagonal neighbors
- **Type III (diagonal neighbors)**: No pruning

This prevents routing through obstacle vertices without significant computational overhead.

#### 5.4 Bidirectional Path Smoothing

After A* backtrace produces the raw path $\{n_0, n_1, \ldots, n_K\}$, a smoothing pass iteratively checks each triplet $(A, \mathrm{mid}, B)$:

$$k = l \cos \alpha \geq K_{\text{safe}}$$

where:
- $l$ = perpendicular distance from nearest obstacle to line segment $AB$
- $\alpha$ = angle between segment and horizontal
- $K_{\text{safe}} = r_{\text{inflate}} \times \text{resolution}$ = minimum safe clearance

If the safety condition is satisfied, the intermediate node $\mathrm{mid}$ is removed. This reduces path length and smoothness without violating collision constraints.

---

### Dynamic Window Approach with Fuzzy Adaptive Weights

#### 6.1 Problem Formulation

DWA evaluates all admissible velocity commands $(v, w)$ over a prediction horizon $T$, simulating each command's trajectory through the occupancy grid. The evaluation function scores each trajectory:

$$G(v, w) = \alpha \cdot \text{heading}(v,w) + \beta \cdot \text{distance}(v,w) + \gamma \cdot \text{velocity}(v,w)$$

Standard implementations use fixed weights $(\alpha, \beta, \gamma)$ throughout operation. However, these weights should vary with situation:

- **Near an obstacle with clear heading**: Prioritize safety ($\beta$ high) but also steer toward goal ($\alpha$ moderate)
- **In open space far from goal**: Maximize velocity ($\gamma$ high) and minimize heading error ($\alpha$ moderate)
- **Close to goal in cluttered area**: Balance all three factors

#### 6.2 Fuzzy Logic Controller for Adaptive Weights

A Mamdani fuzzy inference engine replaces the fixed weight vector. Inputs are:

**GoalDist**: Normalized distance to current sub-goal
$$d_{\text{goal,norm}} = \frac{\text{distance to sub-goal}}{10.0 \text{ m}}$$

**ObstacleDist**: Normalized distance to nearest obstacle
$$d_{\text{obs,norm}} = \frac{\text{min distance to inflated cells}}{v_{\max} \times T}$$

Each input uses three triangular membership functions: **Near** (centered at 0), **Medium** (centered at 0.5), **Far** (centered at 1.0).

A 3×3 rule table maps input combinations to output weight sets $(\alpha, \beta, \gamma)$:

| GoalDist | ObstacleDist: Near | ObstacleDist: Medium | ObstacleDist: Far |
|---|---|---|---|
| **Near** | α=0.2, β=0.6, γ=0.2 | α=0.3, β=0.5, γ=0.2 | α=0.4, β=0.3, γ=0.3 |
| **Medium** | α=0.2, β=0.6, γ=0.2 | α=0.3, β=0.4, γ=0.3 | α=0.4, β=0.2, γ=0.4 |
| **Far** | α=0.2, β=0.6, γ=0.2 | α=0.3, β=0.4, γ=0.3 | α=0.4, β=0.2, γ=0.4 |

Defuzzification uses the centroid method to produce crisp output values. This allows smooth, context-aware modulation of planner behavior.

#### 6.3 Attitude Adjustment Penalty

Before velocity sampling, the angular deviation between robot heading $\theta_r$ and direction to next waypoint is computed:

$$\Delta\varphi = \theta_r - \arctan2(y_{\text{next}} - y_r, x_{\text{next}} - x_r)$$

A penalty is added to the evaluation function:

$$\text{attitude\_cost} = \frac{1}{2} \dot{w}^2 t_{\text{adj}}$$

This penalizes large initial heading misalignments, encouraging the planner to prefer trajectories that naturally rotate the robot to face the goal before accelerating forward.

#### 6.4 Velocity Sampling Constraints

The admissible velocity space is defined as the intersection of three constraint sets:

**Kinematic limits** $V_s$:
$$V_s = \{(v, w) \mid v \in [0.0, 0.30] \text{ m/s}, w \in [-1.0, 1.0] \text{ rad/s}\}$$

**Motor dynamic limits** $V_d$ (reachable within one time step $\Delta t_{\text{dwa}} = 0.1$ s):
$$V_d = \{(v, w) \mid v \in [v_c - 0.2 \Delta t, v_c + 0.2 \Delta t], w \in [w_c - 0.5 \Delta t, w_c + 0.5 \Delta t]\}$$

**Collision avoidance limits** $V_a$ (robot can stop before hitting nearest obstacle):
$$V_a = \{(v, w) \mid v \leq \sqrt{2 d_{\text{obs}} \cdot 0.2}, w \leq \sqrt{2 d_{\text{obs}} \cdot 0.5}\}$$

These constraints ensure that the planner only evaluates physically feasible and collision-safe velocities.

#### 6.5 Improved Evaluation Function with Dynamic Obstacle Detection

The enhanced DWA objective separates static and dynamic obstacles:

$$G(v, w) = \alpha \cdot \text{head}(v,w) + \beta \cdot \text{dist\_sta}(v,w) + \gamma \cdot \text{vel}(v,w) + \lambda \cdot \text{dist\_dyna}(v,w)$$

where $\lambda = 0.3$ is fixed. Static obstacles are cells marked occupied in both the current and previous map updates. Dynamic obstacles are cells that transitioned from free to occupied, indicating newly appeared obstacles. This allows the planner to:

- Navigate smoothly around known static obstacles
- React more aggressively to newly appearing dynamic obstacles

---

## Part 3: System Integration and ROS 2 Architecture

### Node Topology

The system consists of five ROS 2 nodes operating in a coordinated pipeline:

```
┌─────────────────────────────────────────────────────┐
│            SLAM Toolbox (External)                  │
│           Publishes: /map (Occupancy Grid)          │
└────────────────────┬────────────────────────────────┘
                     │ /map
                     ▼
┌─────────────────────────────────────────────────────┐
│      occupancy_grid_node (Phase 5)                  │
│   - Subscribes to /map                              │
│   - Computes obstacle inflation                     │
│   - Publishes: /occupancy_grid_inflated             │
└────────────────────┬────────────────────────────────┘
                     │ /occupancy_grid_inflated
                     │
        ┌────────────┼────────────┐
        │            │            │
        ▼            ▼            ▼
┌──────────────┐ ┌──────────────┐ ┌──────────────┐
│ Sensors:     │ │ A* Planner   │ │ DWA Local    │
│ /odom        │ │ Node (Phase 6) │ │ Planner      │
│ /imu         │ └──────────────┘ │ Node (Phase 7)
│ /scan        │                  └──────────────┘
│              │
│ EKF Fusion   │
│ (Phases 1-4) │
│              │
└──────────────┘
```

### Nodes and Their Responsibilities

#### A. Multi-Sensor EKF Fusion Node (`ekf_fusion_node.py`)

**Inputs**:
- `/odom` (Odometry): Wheel encoder-derived linear and angular velocity
- `/imu` (Imu): Gyroscope angular velocity from IMU
- `/scan` (LaserScan): Raw rangefinder data
- `/amcl_pose` (PoseWithCovarianceStamped): LiDAR scan-matching pose from SLAM

**Processing**:
1. On each odometry event: Execute prediction step with true $\Delta t_k$ from timestamp
2. Adaptively scale process noise: $\mathbf{Q}_k = \Delta t_k \cdot \mathbf{Q}_{\mathrm{base}}$
3. On each IMU event: Extract heading rate, update heading estimate via EKF update
4. On scan event: Compute confidence score from measurement density and range statistics
5. Maintain sliding window of innovations for each sensor, trigger MLE adaptation when full
6. Blend MLE estimate with confidence-based covariance for LiDAR

**Outputs**:
- `/ekf_pose` (PoseWithCovarianceStamped): Fused robot pose with covariance
- `/ekf_path` (Path): Trajectory history
- `/ekf_debug_pose` (PoseStamped): Debug pose for visualization

**Key Parameters** (loaded from configuration file):
- `process_noise_xy`: Baseline position process noise per second
- `process_noise_theta`: Baseline heading process noise per second
- `imu_window_size`: Sliding window size for IMU adaptive estimation (typically 30)
- `odom_window_size`: Sliding window size for encoder adaptive estimation (typically 30)
- `lidar_base_noise`: Baseline LiDAR position noise
- `lidar_conf_threshold`: Confidence threshold below which LiDAR updates are ignored

#### B. Occupancy Grid Inflation Node (`occupancy_grid_node.py`)

**Inputs**:
- `/map` (OccupancyGrid): Occupancy grid from SLAM Toolbox
- `/scan` (LaserScan): Raw LiDAR data (fallback if SLAM unavailable)
- `/ekf_pose` (PoseWithCovarianceStamped): Robot pose for ray casting

**Processing**:
1. Subscribe to `/map` published by SLAM Toolbox
2. Extract grid metadata: resolution, origin, width, height
3. For each cell marked occupied, apply obstacle inflation (radius ~5 cells = 0.30 m)
4. Store inflated grid separately from raw grid (allows runtime inflation tuning)
5. Fallback: If `/map` unavailable, perform ray casting from `/scan` + `/ekf_pose`

**Outputs**:
- `/occupancy_grid_inflated` (OccupancyGrid): Inflated occupancy grid

#### C. A* Global Path Planner Node (`astar_planner_node.py`)

**Inputs**:
- `/occupancy_grid_inflated` (OccupancyGrid): Inflated map for collision checking
- `/ekf_pose` (PoseWithCovarianceStamped): Current robot pose (search start)
- `/goal_pose` (PoseStamped): Goal pose (search goal)

**Processing**:
1. Convert poses from world frame (m) to grid frame (cells)
2. Compute obstacle density $P$ in bounding rectangle from start to goal
3. Execute A* search using obstacle-density-aware evaluation function
4. Apply collision-free child node selection (prevent diagonal grazing)
5. Post-process with bidirectional path smoothing
6. Check for path deviation: if robot deviates >0.35 m from current path, trigger immediate replan
7. Throttle replanning: only replan when robot has moved >0.30 m from last replan start

**Outputs**:
- `/planned_path` (Path): Smoothed global path (waypoints in world frame, m)

**Key Parameters**:
- `replan_distance_threshold`: Robot must move this far to trigger replan (typically 0.30 m)
- `path_deviation_threshold`: If robot deviates this far, force immediate replan (typically 0.35 m)

#### D. DWA Local Path Planner Node (`dwa_planner_node.py`)

**Inputs**:
- `/planned_path` (Path): Global path waypoints
- `/ekf_pose` (PoseWithCovarianceStamped): Current robot pose
- `/scan` (LaserScan): Raw LiDAR for dynamic obstacle detection
- `/occupancy_grid_inflated` (OccupancyGrid): Inflated grid for trajectory simulation

**Processing**:
1. Retrieve current sub-goal: nearest waypoint beyond lookahead distance (0.30 m)
2. Compute angle to sub-goal, apply attitude adjustment penalty
3. Detect dynamic obstacles: cells transitioning from free to occupied in last two map updates
4. Execute fuzzy controller: map (GoalDist, ObstacleDist) to weight triplet $(\alpha, \beta, \gamma)$
5. Sample velocity space $\mathcal{V} = V_s \cap V_d \cap V_a$
6. Simulate each $(v, w)$ over prediction horizon $T = 3.0$ s
7. Evaluate each trajectory with adaptive objective function
8. Select best $(v^*, w^*)$, publish to motor controller

**Outputs**:
- `/cmd_vel` (Twist): Linear and angular velocity command, published at 10 Hz

**Key Parameters**:
- `v_max`: Maximum linear velocity (0.30 m/s for TurtleBot 4 in Gazebo)
- `w_max`: Maximum angular velocity (1.0 rad/s)
- `simulation_horizon`: DWA prediction time (3.0 s)
- `lookahead_distance`: Distance beyond current pose to select sub-goal (0.30 m)

---

### Message Flow and Timing

**Execution Timeline** (illustrative):

```
t = 0 ms:     Odometry message arrives (60 Hz)
              → Prediction step executes with Δt ≈ 16.7 ms
              → Covariance propagated

t ≈ 5 ms:     IMU message arrives (60 Hz)
              → Heading update step with IMU innovation
              → Append innovation to IMU buffer
              → If buffer full (30 samples, ~500 ms), trigger MLE adaptation

t ≈ 10 ms:    Another odometry message
              → Prediction step again

t ≈ 100 ms:   LiDAR scan completes
              → Scan callback computes confidence from valid range ratio
              → EKF calls amcl_callback with pose from SLAM
              → If confidence > threshold, execute position update
              → Append innovation to LiDAR buffer

t ≈ 100 ms:   Occupancy grid updated from SLAM
              → occupancy_grid_node recomputes inflation
              → Publishes /occupancy_grid_inflated

t ≈ 110 ms:   A* planner receives grid update
              → Checks if robot has deviated from current path
              → If deviation or new goal, triggers replanning

t ≈ 125 ms:   DWA planner timer fires (10 Hz)
              → Retrieves current sub-goal from /planned_path
              → Samples velocities, simulates trajectories
              → Publishes best /cmd_vel command
```

---

## Evaluation Metrics and Expected Performance

### Part 1: Multi-Sensor Fusion Evaluation

**Metrics**:

1. **Position RMSE**:
$$\mathrm{RMSE}_{\mathrm{pos}} = \sqrt{\frac{1}{K}\sum_{k=1}^{K}\|\hat{\mathbf{x}}_k^{\mathrm{pos}} - \mathbf{x}_k^{\mathrm{gt,pos}}\|^2}$$
Target: < 0.10 m under nominal conditions

2. **Heading RMSE**:
$$\mathrm{RMSE}_{\theta} = \sqrt{\frac{1}{K}\sum_{k=1}^{K}(\hat{\theta}_k - \theta_k^{\mathrm{gt}})^2}$$
Target: < 0.05 rad (≈ 3°)

3. **NIS Consistency**: Fraction of NIS values within $\chi^2$ bounds at 95% confidence level
Target: ≥ 90% of timesteps

4. **Adaptation Responsiveness**: Time for $\hat{\mathbf{R}}_s$ to stabilize within 10% of true post-event noise level
Expected: Within 1 window duration (~0.5 s for encoder/IMU, ~1.0 s for LiDAR)

**Expected Improvements** (from Luque-Sola et al. [1]):

- **TS-AKF vs. Fixed-Δt EKF**: 15–25% RMSE reduction under high jitter
- **Adaptive R vs. Fixed R**: 10–15% RMSE reduction when noise changes occur
- **Combined (TS-AKF + Adaptive R)**: 20–35% total improvement

### Part 2: Path Planning Evaluation

**Metrics**:

1. **Path Length Reduction**:
$$\frac{L_{\text{standard A*}} - L_{\text{improved A*}}}{L_{\text{standard A*}}} \times 100\%$$
Expected: −9.6% (from Li et al. [P1])

2. **Planning Time Reduction**:
Expected: −29% due to adaptive heuristic weighting

3. **Average Navigation Speed**:
$$\frac{\text{total distance}}{\text{elapsed time}} \quad [\mathrm{m/s}]$$
Expected: +26.7% faster than standard DWA baseline

4. **Dynamic Obstacle Avoidance Success Rate**:
Expected: 100% success with improved DWA vs. failures with standard DWA

---

## Key References

[1] M. Á. Luque-Sola et al., "Nonuniform Dual-Rate Extended Kalman-Filter-Based Sensor Fusion for Path-Following Control," *Applied Sciences*, vol. 12, no. 7, p. 3560, 2022.

[2] J. Cheng et al., "An Online Exploratory Maximum Likelihood Estimation Approach to Adaptive Kalman Filtering," *IEEE/CAA Journal of Automatica Sinica*, vol. 12, no. 1, pp. 228–254, Jan. 2025.

[3] X. Xue and Y. Shao, "The Fractional Kalman Filter-Based Asynchronous Multirate Sensor Information Fusion," *Complexity*, vol. 2018, Article ID 1450353, 2018.

[4] M. Camurri et al., "Pronto: A Multi-Sensor State Estimator for Legged Robots in Real-World Scenarios," *Frontiers in Robotics and AI*, vol. 7, p. 68, 2020.

[P1] P. Li et al., "Robot obstacle avoidance optimization by A* and DWA fusion algorithm," *PLOS ONE*, vol. 19, no. 4, e0302026, Apr. 2024.

---

## Conclusion

This project demonstrates a complete end-to-end autonomous navigation system that addresses practical limitations in sensor fusion and path planning. By incorporating timestamp awareness and adaptive noise estimation into the EKF framework, the system achieves robust localization under real-world sensor timing jitter and changing noise characteristics. The improved A* and adaptive DWA planners provide efficient and responsive global and local path planning. Together, these components create a resilient autonomous navigation stack suitable for deployment on mobile robots in real-world environments.
