# Vibration-detection-and-rejection-from-IMU-data-in-Omni-wheeled-robots
Filtering using  Kalman filters  can help reject or smooth out vibration noise, improving pose estimation accuracy by separating true motion signals from vibration artifacts. Objectives: Vibration Noise Suppression Accurate Pose Estimation
Here is a ready-to-use GitHub project description for your EKF-based 3-wheel omni robot localization and vibration simulation project:

***

## 3-Wheel Omni Robot EKF Localization and Synthetic IMU Data Generation

This project demonstrates robust localization for a 3-wheel omni-directional robot using an Extended Kalman Filter (EKF). It features realistic synthetic data generation, including IMU sensor readings with time-varying noise, bias, and vibration, making it ideal for research and benchmarking vibration rejection or sensor fusion algorithms.

### Features

- **Synthetic Data Generation**: Simulates a figure-8 trajectory with time-varying speeds, generating ground truth positions alongside ideal and noisy IMU signals.
- **Realistic IMU Simulation**: Includes true accelerations, angular rates, sensor bias, multi-frequency vibration, and Gaussian noise to closely mimic real-world IMU data.
- **Labelled Outputs**: Exports IMU readings, ground truth poses, and vibration labels in time-synchronized datasets for objective evaluation.
- **EKF Localization**: Implements an EKF using the proper 3-wheel omni robot motion model, fusing wheel odometry and IMU data to estimate the robot’s pose.
- **Easy Customization**: Robot parameters, noise levels, and trajectories can be quickly adjusted to fit other robots or sensor setups.

### Applications

- Research on mobile robot localization with IMU and odometry
- Vibration rejection and signal processing from realistic data
- Testing state estimators, sensor fusion, and fault detection

## 3-Wheel Omni Robot Localization with EKF and Synthetic IMU

This project implements a localization pipeline for a 3-wheel omni-directional robot using the Extended Kalman Filter (EKF). It features both realistic synthetic IMU/wheel data generation and EKF-based state estimation using the robot’s true kinematic model.

**Key features:**

- **Figure-8 trajectory simulation:** The robot path follows a dynamically changing figure-8, stressing estimation with both turns and variable speeds.
- **IMU & odometry synthesis:** True accelerations and angular velocities are computed from trajectory dynamics, then corrupted with bias, Gaussian noise, and multi-frequency vibration for realistic IMU signals.
- **Rich, labeled data:** Each data sample includes timestamps, ground truth pose, noisy IMU readings, and vibration “event” labels for evaluation.
- **Robot-model EKF:** The EKF state estimator uses the actual 3-wheel omni robot equations, fusing wheel odometry and IMU (gyro) to track $$x, y, \theta$$ (pose).
- **Robust to vibration:** The pipeline supports development and benchmarking of vibration rejection and sensor-fusion algorithms.

**Applications:**  
- Mobile robot localization research  
- Synthetic IMU dataset generation  
- State estimation benchmarking  
- Sensor fusion/Vibration suppression

## 3-Wheel Omni Robot EKF Localization & Synthetic IMU Simulation

This project demonstrates localization of a 3-wheel omni-directional robot using an Extended Kalman Filter (EKF). It includes simulation and sensor modeling to create realistic datasets for state estimation research.

**Features:**
- Simulates a robot moving in a figure-8 path with changing speed
- Generates synthetic IMU accelerometer and gyroscope data based on true robot dynamics
- Adds real-world effects: bias, Gaussian noise, and multi-frequency vibration to measured IMU data
- Provides synchronized timestamps, raw IMU readings, ground truth robot pose, and vibration event labels
- Implements an EKF using the omni-robot kinematic model to estimate and track the robot’s pose from noisy sensor inputs

**Applications:**
- Localization and sensor fusion algorithm development
- Vibration rejection research and benchmarking
- Synthetic data generation for machine learning and testing

## 3-Wheel Omni Robot Localization with Synthetic IMU

This project simulates and estimates the position of a 3-wheel omni-directional robot using Extended Kalman Filter (EKF) and realistic synthetic IMU data.

**Features:**
- Simulates a figure-8 robot movement with changing speeds
- Generates true IMU acceleration and angular velocity signals based on robot dynamics
- Adds biases, Gaussian noise, and multi-frequency vibration to create realistic sensor data
- Produces datasets containing noisy IMU, ground truth pose, and vibration labels for algorithm evaluation
- Implements EKF using the actual kinematic model to fuse wheel odometry and IMU readings

**Applications:**
- Mobile robot localization research with simulated but realistic data
- Testing and validation of vibration rejection algorithms
- Sensor fusion method development and benchmarking
