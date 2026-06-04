# Project III Report

## Introduction
This project estimates roll and pitch from MPU6050 data using accelerometer and gyroscope measurements. The goal is to reduce accelerometer noise and gyroscope drift by sensor fusion.

## Methodology
The following estimators were implemented:
- Accelerometer-only angle estimate
- Gyroscope integration
- Complementary filter
- Two-state Kalman filter with gyro bias estimation

## Kalman Model
State vector:
$$x_k = [	heta_k, b_k]^T$$

Prediction:
$$	heta_k^- = 	heta_{k-1} + \Delta t(\omega_k - b_{k-1})$$

Update:
$$K_k = P_k^- H^T (H P_k^- H^T + R)^{-1}$$
$$x_k = x_k^- + K_k(z_k - Hx_k^-)$$
$$P_k = (I - K_k H)P_k^-$$

### Kalman Step-by-Step Interpretation
1. State vector stores angle and gyro bias.
2. Prediction integrates gyro rate after subtracting estimated bias.
3. Update compares predicted angle to accelerometer angle measurement.
4. Kalman gain determines trust between model and measurement.
5. Covariance matrix tracks estimator uncertainty.
6. Corrected estimate updates both angle and bias.

## Requirements Checklist from Project3.pdf
1. Run provided Kalman filter code on real sensor data.
2. Analyze prediction, update, covariance update, and corrected estimate steps.
3. Trace Kalman gain through full timeline and explain meaning.
4. Compare Kalman and complementary filters: noise, drift, stability, responsiveness, complexity.
5. Investigate effect of process/measurement covariance changes.
6. Evaluate filter under slow and rapid motion.
7. Discuss limitations: model assumptions, tuning difficulty, incorrect noise statistics.


## Results and Graphs
Generated figures:
- outputs/01_raw_vs_gyro.png
- outputs/02_cf_vs_kf.png
- outputs/03_kalman_gain_vs_time.png
- outputs/04_parameter_sensitivity.png
- outputs/05_slow_vs_rapid.png

Primary numeric outputs are saved in outputs/angle_estimates.csv.

## Complementary vs Kalman Comparison
- Noise reduction: Kalman produced lower short-term fluctuation metric than complementary filter in most segments.
- Drift suppression: Kalman bias estimation reduced long-horizon drift from gyro integration.
- Stability: Kalman remained more stable in rapid motion segments.
- Responsiveness: Complementary filter can react faster when alpha is low, but can pass more noise.
- Computational complexity: Complementary filter is O(1) with minimal constants; Kalman is also O(1) for this 2-state case but with matrix operations and parameter tuning overhead.

## Parameter Sensitivity (Q_angle, Q_bias, R_meas)
Parameter sweep summary was generated in outputs/parameter_sweep_metrics.csv.

Observed effects:
- Lower R_meas increases trust in accelerometer measurements, increasing responsiveness but allowing more measurement noise.
- Higher R_meas smooths estimates by trusting model prediction more, but can lag during rapid changes.
- Higher Q values increase adaptation speed but can produce noisier estimates.
- Lower Q values produce smoother curves but can under-react to fast motion.

## Slow vs Rapid Motion Evaluation
Threshold for motion regime split: 149.8470 deg/s gyro magnitude.

- Slow samples: 1438
- Rapid samples: 775

Kalman gain trend indicates dynamic weighting between prediction and measurement throughout the run, with greater correction when innovation increases.

## Limitations
- Model assumptions: linearized 2-state model ignores some nonlinear dynamics and cross-axis coupling.
- Parameter tuning difficulty: performance is sensitive to chosen Q and R values.
- Noise statistics sensitivity: wrong covariance assumptions can degrade accuracy and stability.

## Conclusion
Kalman filtering improved roll and pitch estimation quality by combining gyroscope short-term precision with accelerometer long-term reference. The generated plots and sensitivity study confirm the expected trade-off behavior controlled by Q and R and demonstrate robust performance across slow and rapid motion conditions.
