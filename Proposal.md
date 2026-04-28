# Multi-Sensor Fusion with Extended Kalman Filter and Adaptive Noise Covariance Estimation for Autonomous Robot Navigation

## ABSTRACT

Adaptive filters such as the Extended Kalman Filter (EKF) and Unscented Kalman Filter (UKF) have been widely employed for mobile robot state estimation and sensor fusion. These classical methods operate under the assumption that sensor noise covariances remain constant and that all sensors provide measurements synchronously. In practical autonomous navigation, however, mobile robots are equipped with heterogeneous sensors operating at drastically different sampling rates: wheel encoders at 62 Hz, inertial measurement units (IMU) at 200 Hz, and LiDAR range finders at 5.5 Hz [1]. The asynchronous nature of these measurements violates the standard Kalman filter assumption of uniform sampling, and the time-varying characteristics of sensor noise—caused by terrain changes, wheel slippage, and environment-dependent LiDAR scan quality—further degrade estimation accuracy. Because conventional EKF implementations rely on fixed noise covariances and synchronous update schedules, their capacity to handle multi-rate, asynchronous data streams with adaptive noise modeling is inherently limited [4]. When operating conditions change—for example, when a robot transitions from smooth floor to carpet, or enters a featureless corridor where LiDAR map-matching degrades—the filter performance may deteriorate, resulting in position drift or unsafe navigation decisions.

This project proposes a multi-rate Extended Kalman Filter framework with adaptive noise covariance estimation designed to overcome these limitations. Rather than relying on a single-rate, fixed-covariance filtering structure, the proposed approach leverages asynchronous sensor fusion techniques—specifically dual-rate EKF formulations [1] and innovation-based maximum likelihood estimation (MLE) [2]—to handle measurements arriving at different frequencies while adapting measurement noise covariances R in real-time. The encoder provides fast-rate odometry updates, the IMU corrects angular drift at high frequency, and the LiDAR supplies absolute position corrections at slow rate with confidence-weighted noise adaptation [6]. During inference, the adaptive filter acts as a real-time state estimation module capable of maintaining localization accuracy across varying terrain and sensor degradation without manual re-tuning. The project will evaluate the proposed framework against fixed-covariance EKF baselines using position root-mean-square error (RMSE), heading error, innovation consistency, and computational throughput on representative navigation trajectories executed on a TurtleBot 4 platform in both simulation and real-world indoor environments.

---

## IMPLEMENTATION

### Phase 1: Theoretical Foundation and Filter Architecture

The first phase establishes the mathematical framework that connects classical Kalman filtering theory with multi-rate, asynchronous sensor fusion and adaptive noise estimation. The project begins with a formal review of the standard EKF prediction-update recursion, the nonlinear motion model for differential-drive robots, and the linearization process using Jacobian matrices to identify the structural constraints when sensors operate at different rates. From this analysis, three core algorithmic components are formulated:

**1. Multi-Rate Extended Kalman Filter (MR-EKF):**  
Following the dual-rate EKF approach proposed by Luque-Sola et al. [1] and the asynchronous fusion architecture described by López-Orozco et al. [4], a multi-rate structure is designed to handle measurements arriving at different timestamps. The prediction step is executed at the fastest sensor rate (200 Hz IMU), while update steps are conditionally triggered by encoder (62 Hz) and LiDAR (5.5 Hz) measurement arrivals. 

The state vector is defined as $\mathbf{x}_k = [x, y, \theta]^\top$ representing robot pose (position and heading) in world frame. The nonlinear process model follows differential-drive kinematics:

$$
\mathbf{x}_{k+1} = f(\mathbf{x}_k, \mathbf{u}_k) = \begin{bmatrix} x_k + v_k \cos(\theta_k) \Delta t \\ y_k + v_k \sin(\theta_k) \Delta t \\ \theta_k + \omega_k \Delta t \end{bmatrix} + \mathbf{w}_k
$$

where control input $\mathbf{u}_k = [v_k, \omega_k]^\top$ (linear and angular velocities) is derived from encoder measurements, and process noise $\mathbf{w}_k \sim \mathcal{N}(0, \mathbf{Q})$ accounts for model uncertainty. The Jacobian matrix $\mathbf{F}_k$ is computed via linearization around the predicted state. Three measurement models are specified: encoder odometry (62 Hz), IMU gyroscope (200 Hz), and LiDAR map-matching (5.5 Hz), each with corresponding observation matrices $\mathbf{H}_{enc}$, $\mathbf{H}_{imu}$, $\mathbf{H}_{lidar}$ and initial noise covariances $\mathbf{R}_{enc}$, $\mathbf{R}_{imu}$, $\mathbf{R}_{lidar}$.

**2. Adaptive Noise Covariance Estimation:**  
An innovation-based MLE algorithm is introduced to adaptively estimate measurement noise covariance $\mathbf{R}$ for each sensor, following the multirate fusion method proposed by Xue and Shao [2]. The innovation sequence $\tilde{\mathbf{y}}_k = \mathbf{z}_k - \mathbf{H}_k \hat{\mathbf{x}}_{k|k-1}$ is monitored over a sliding window of $N$ samples. The adaptive estimator computes:

$$
\hat{\mathbf{R}}_k = \frac{1}{N} \sum_{i=k-N+1}^{k} \tilde{\mathbf{y}}_i \tilde{\mathbf{y}}_i^\top - \mathbf{H}_k \mathbf{P}_{k|k-1} \mathbf{H}_k^\top
$$

with clipping to ensure positive definiteness. For LiDAR, the adaptation is further augmented by a confidence score $c_k \in [0,1]$ derived from map-matching residual error [6], resulting in confidence-weighted noise:

$$
\mathbf{R}_{lidar,k} = \frac{\sigma_{base}^2}{c_k^2} \mathbf{I}_2
$$

This dual-adaptation strategy combines statistical innovation consistency with domain-specific confidence metrics.

**3. Asynchronous Fusion Timeline:**  
The filter execution schedule is designed to handle measurements arriving at different timestamps [1][4]. At each IMU arrival (5 ms intervals), the prediction step is executed. Encoder updates occur every ~16 ms (62 Hz), and LiDAR updates every ~182 ms (5.5 Hz). The update step is conditionally triggered only when a measurement is available, using the corresponding $\mathbf{H}$ and $\mathbf{R}$ matrices. This asynchronous architecture is formalized using indicator functions and diagonal availability matrices as described in multi-rate Kalman filter literature [1].

Each component is specified in terms of matrix dimensions, initialization procedures, adaptation window sizes ($N_{enc}=30$, $N_{imu}=30$, $N_{lidar}=10$), and the corresponding loss function (innovation squared Mahalanobis norm) used for validation.

---

### Phase 2: Sensor Characterization and Noise Modeling

The second phase addresses sensor calibration, noise profiling, and synthetic data generation for controlled simulation experiments. Real sensor characteristics are measured from the TurtleBot 4 platform equipped with wheel encoders, RPLIDAR A1 LiDAR, and onboard IMU:

**Encoder Noise:**  
Wheel encoder measurements are converted to linear velocity $v$ and angular velocity $\omega$ via inverse kinematics. Encoder noise is characterized by performing static and constant-velocity tests on different terrains (smooth tile, carpet, rough surface). The measurement noise covariance is modeled as:

$$
\mathbf{R}_{enc} = \begin{bmatrix} \sigma_v^2 & 0 \\ 0 & \sigma_\omega^2 \end{bmatrix}
$$

with baseline values $\sigma_v = 0.02$ m/s and $\sigma_\omega = 0.05$ rad/s on smooth floor, increasing by factor of 2-3 on carpet due to wheel slip.

**IMU Noise:**  
IMU gyroscope bias drift is measured during stationary periods and slow rotation tests. The angular velocity measurement noise is modeled as $\mathbf{R}_{imu} = \sigma_{\omega,imu}^2 = (0.01 \text{ rad/s})^2$. Long-term bias drift is included in the process noise $\mathbf{Q}$.

**LiDAR Map-Matching Noise:**  
LiDAR scan-to-map matching is performed using Iterative Closest Point (ICP) or Normal Distributions Transform (NDT) algorithms [6]. The matching residual error $\epsilon_k$ (mean point-to-point distance) is computed for each scan, and a confidence score is derived as $c_k = 1 - \epsilon_k / \epsilon_{max}$ where $\epsilon_{max} = 0.5$ m is a threshold. High-quality matches ($c_k > 0.7$) in feature-rich environments yield $\mathbf{R}_{lidar} \approx (0.05 \text{ m})^2 \mathbf{I}_2$, while degraded matches in featureless corridors ($c_k < 0.3$) result in $\mathbf{R}_{lidar} \to \infty$ (measurement rejection).

**Process Noise:**  
The process noise covariance is set based on expected model uncertainty, following mobile robot tuning guidelines in [7]:

$$
\mathbf{Q} = \text{diag}(10^{-6}, 10^{-6}, 6.25 \times 10^{-6})
$$

corresponding to 1 mm position drift and 2.5 mrad heading drift per timestep.

**Synthetic Data Generation:**  
A ground-truth trajectory generator produces reference paths (straight lines, squares, figure-8) with known poses. Noisy measurements are synthesized by adding Gaussian noise with the characterized covariances. Terrain-dependent noise scaling and LiDAR dropout events are injected at specified intervals to simulate real-world conditions. The dataset is partitioned into training (for tuning adaptation parameters $N$, $\alpha$) and test subsets for performance evaluation.

---

### Phase 3: Software Simulation and Algorithm Implementation

The third phase implements the full software pipeline for multi-rate EKF simulation, adaptation logic, and performance benchmarking. All algorithms are developed in Python using NumPy and SciPy for numerical computation, with optional GPU acceleration via CuPy for large-scale Monte Carlo simulations. The implementation consists of:

**Core MR-EKF Module:**  
A Python class `MultiRateEKF` encapsulates the state vector, covariance matrix, process/measurement models, and prediction/update methods. The prediction step is called at IMU rate (200 Hz), computing $\hat{\mathbf{x}}_{k|k-1} = f(\hat{\mathbf{x}}_{k-1|k-1}, \mathbf{u}_k)$ and $\mathbf{P}_{k|k-1} = \mathbf{F}_k \mathbf{P}_{k-1|k-1} \mathbf{F}_k^\top + \mathbf{Q}$. The update step is conditionally executed when encoder, IMU, or LiDAR measurements arrive, computing innovation $\tilde{\mathbf{y}}_k$, Kalman gain $\mathbf{K}_k$, and updated state $\hat{\mathbf{x}}_{k|k}$ and covariance $\mathbf{P}_{k|k}$.

**Adaptive Noise Module:**  
A separate `AdaptiveNoiseEstimator` class maintains sliding windows of innovations for each sensor [2]. When the window is full ($N$ samples), the MLE update is triggered to recompute $\hat{\mathbf{R}}_k$. For LiDAR, the confidence score $c_k$ is extracted from the map-matching output and combined with MLE estimate via weighted average [6]:

$$
\mathbf{R}_{lidar,k} = \alpha \hat{\mathbf{R}}_{MLE,k} + (1-\alpha) \mathbf{R}_{conf,k}
$$

with $\alpha = 0.5$ providing balanced adaptation.

**Simulation Framework:**  
A discrete-event simulator manages the asynchronous sensor timeline [1]. At each simulation timestep (1 ms resolution), the scheduler checks which sensors have pending measurements and triggers the corresponding filter operations. Ground-truth pose is used to generate synthetic measurements with realistic noise and dropout patterns.

**Baseline Implementations:**  
For comparison, three baseline filters are implemented: (1) Standard EKF with fixed $\mathbf{R}$ matrices, (2) Single-rate EKF downsampling all sensors to 5.5 Hz, (3) Dead-reckoning using encoder odometry only. All baselines use identical process models to isolate the effect of multi-rate fusion and adaptation.

**Code Modularity:**  
The codebase follows object-oriented design with separate modules for kinematics, sensor models, filter algorithms, adaptation logic, and visualization. Unit tests verify numerical correctness of Jacobian computation, matrix inversions, and innovation statistics. Configuration files allow parameter sweeps for $N$, $\alpha$, $\mathbf{Q}$, and initial $\mathbf{R}$ values.

---

### Phase 4: Performance Evaluation and Result Analysis

The fourth phase conducts a systematic comparison of the proposed adaptive multi-rate EKF against baseline methods across multiple evaluation axes:

**Primary Metrics:**
- **Position RMSE:** $\sqrt{\frac{1}{K}\sum_{k=1}^{K} \|[\hat{x}_k, \hat{y}_k]^\top - [x_k^{gt}, y_k^{gt}]^\top\|^2}$ where $gt$ denotes ground truth
- **Heading RMSE:** $\sqrt{\frac{1}{K}\sum_{k=1}^{K} (\hat{\theta}_k - \theta_k^{gt})^2}$ in radians
- **Innovation Consistency:** Normalized Innovation Squared (NIS) statistic $\tilde{\mathbf{y}}_k^\top \mathbf{S}_k^{-1} \tilde{\mathbf{y}}_k$ should follow $\chi^2$ distribution if $\mathbf{R}$ is correct
- **Adaptation Responsiveness:** Time to converge to correct $\mathbf{R}$ after terrain change or sensor degradation event

**Test Scenarios:**
1. **Nominal Operation:** Square path 5m × 5m on smooth floor, all sensors operating normally → target RMSE < 0.10 m [5]
2. **Encoder Degradation:** Inject 3× noise increase at $t=10$s to simulate carpet → adaptive filter should detect and increase $\mathbf{R}_{enc}$
3. **LiDAR Failure:** Set $c_k < 0.3$ during $t=20$s to $t=30$s (featureless wall) → filter should reject LiDAR updates and rely on odometry
4. **IMU Bias Drift:** Add slowly increasing bias to gyroscope after $t=40$s → adaptive $\mathbf{R}_{imu}$ should increase

**Statistical Validation:**  
Each scenario is repeated 50 times with different random seeds. Performance distributions are compared using paired t-tests (if Gaussian) or Wilcoxon signed-rank tests (if non-Gaussian). Significance level $\alpha = 0.05$.

**Computational Complexity:**  
Wall-clock execution time and floating-point operations per update are measured on both CPU (Intel i7) and embedded platform (Raspberry Pi 4B). Real-time feasibility requires update rates ≥ 200 Hz for IMU processing.

**Visualization:**  
Results are presented through:
- Trajectory plots: estimated vs. ground-truth paths
- Error time-series: position and heading errors over time
- Covariance evolution: $\mathbf{P}_{k|k}$ diagonal elements and adaptive $\mathbf{R}$ values
- Innovation plots: $\tilde{\mathbf{y}}_k$ sequences and NIS statistics
- Bland-Altman plots: agreement between adaptive and fixed-covariance methods

**Discussion:**  
The analysis section interprets trade-offs between adaptation window size $N$ (responsiveness vs. noise), computational cost of adaptive estimation, failure modes when all sensors degrade simultaneously, and generalization to other robot platforms and sensor suites. Limitations such as reliance on accurate process model and known map for LiDAR matching are discussed. Future work directions include multi-robot cooperative localization with decentralized adaptive fusion and integration with SLAM for map-building in unknown environments.

Expected results based on literature [5]: localization error approximately 8-10 cm under normal conditions, degrading to 20-25 cm during sensor failures with adaptive recovery.

---

## REFERENCES

[1] M. Á. Luque-Sola, C. Sagüés, and L. Montano, "Nonuniform Dual-Rate Extended Kalman-Filter-Based Sensor Fusion for Path-Following Control of a Holonomic Mobile Robot with Four Mecanum Wheels," *Applied Sciences*, vol. 12, no. 7, p. 3560, 2022, doi: 10.3390/app12073560.

[2] X. Xue and Y. Shao, "The Fractional Kalman Filter‐Based Asynchronous Multirate Sensor Information Fusion," *Complexity*, vol. 2018, Article ID 1450353, 2018, doi: 10.1155/2018/1450353.

[4] J. A. López-Orozco, J. M. de la Cruz, E. Besada, and P. Ruipérez, "An Asynchronous, Robust, and Distributed Multisensor Fusion System for Mobile Robots," *Journal of Robotic Systems*, vol. 17, no. 6, pp. 314–330, 2000, doi: 10.1177/02783640022067869.

[5] D. Yuan et al., "Application of multi-sensor fusion localization algorithm based on recurrent neural networks," *Scientific Reports*, vol. 15, Article 8236, 2025, doi: 10.1038/s41598-025-90492-4.

[6] H. Li et al., "EKF-Based Fusion of Wi-Fi/LiDAR/IMU for Indoor Localization and Navigation," *arXiv preprint arXiv:2509.23118*, 2025.

[7] D. Martínez, J. Á. Acosta, J. M. Mesas-Carrascosa, and Á. Ollero, "Dual-Rate Extended Kalman Filter Based Path-Following Motion Control for an Unmanned Ground Vehicle: Realistic Simulation," *Sensors*, vol. 21, no. 22, p. 7557, 2021, doi: 10.3390/s21227557.