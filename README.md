<h1 align="center">🎯 AI Multi-Object Trajectory & Speed Estimator</h1>

<p align="center">
  A Computer Vision traffic & surveillance analytics engine featuring Centroid Multi-Object Tracking, Temporal Trajectory Breadcrumbs, Calibrated Speed Trap Gates, and Real-Time Heatmaps.
</p>

<p align="center">
  <a href="https://kiran10299.github.io/speed-trap.html"><img alt="Live Browser Lab" src="https://img.shields.io/badge/Live%20Browser%20Lab-Try%20Speed%20Radar-f59e0b?style=for-the-badge&logo=googlechrome&logoColor=white"/></a>
  <img alt="Python" src="https://img.shields.io/badge/Python-3.9+-3776AB?style=for-the-badge&logo=python&logoColor=white"/>
  <img alt="OpenCV" src="https://img.shields.io/badge/OpenCV-Computer%20Vision-5C3EE8?style=for-the-badge&logo=opencv&logoColor=white"/>
  <img alt="Tracking" src="https://img.shields.io/badge/Tracking-Centroid%20%26%20Trajectory-22D3EE?style=for-the-badge"/>
  <img alt="Speed" src="https://img.shields.io/badge/Velocity-Calibrated%20Gates-orange?style=for-the-badge"/>
</p>

> **Try it in your browser with zero install:** Calibrate virtual speed gates, toggle JET traffic heatmaps, and clock speeders at **[kiran10299.github.io/speed-trap.html](https://kiran10299.github.io/speed-trap.html)**!

---

## 🚀 Overview

This computer vision application tracks moving objects (vehicles, pedestrians, lab equipment) across continuous video frames, estimating real-world velocity vectors and spatial density:
* **Euclidean Distance Centroid Tracking:** Assigns persistent unique IDs across frames and handles transient occlusions.
* **Calibrated Virtual Speed Trap:** Measures time-of-flight ($\Delta t$) across calibrated distance gates ($\Delta d$) to compute accurate velocity in **km/h**.
* **Temporal Motion Trails:** Visualizes acceleration and heading vectors with fading gradient tails.
* **Spatial Traffic Heatmap:** Accumulates pixel occupancy to reveal high-traffic congestion corridors.
* **Dual Source Mode:** Works with your **live webcam** OR a built-in **synthetic multi-lane traffic simulator** for instant demonstration.

---

## 🌟 Key Features

* **Instant Demo Mode:** Press `SPACE` to run a fully synthesized 4-lane highway with multi-speed vehicles and directional lanes (no external video download required).
* **Speed Calculation Pipeline:**
  $$v = \frac{\Delta d}{\Delta t} \times 3.6 \quad [\text{km/h}]$$
* **Directional Classification:** Distinguishes Northbound vs Southbound / Inbound vs Outbound flow.
* **Heatmap Overlay:** Press `H` to render a JET colormap density distribution of all traversed paths.

---

## 🎮 Controls

| Key | Action |
| :--- | :--- |
| **SPACE** | **Toggle Input Source** (Switch between Live Webcam and Synthetic Traffic Simulator) |
| **H** | **Toggle Heatmap Overlay** (View accumulated traffic density) |
| **C** | **Clear Tracker** (Reset object IDs, velocity statistics, and heatmap) |
| **Q** | **Quit Application** |

---

## 🛠️ Quick Start & Installation

1. **Clone the repository:**
   ```bash
   git clone https://github.com/kiran10299/AI-Trajectory-Speed-Estimator.git
   cd AI-Trajectory-Speed-Estimator
   ```

2. **Install dependencies:**
   ```bash
   pip install opencv-python numpy
   ```

3. **Run the estimator:**
   ```bash
   python speed_estimator.py
   ```

---

## 👨‍💻 Author

**Kiran Shivakumar**  
*Application Engineer | LabVIEW, Robotics (ROS) & Computer Vision*  
* 🌐 **Portfolio Website:** [kiran10299.github.io](https://kiran10299.github.io)  
* 💼 **LinkedIn:** [linkedin.com/in/kiranshivakumar](https://www.linkedin.com/in/kiranshivakumar)  
* 🐙 **GitHub:** [@kiran10299](https://github.com/kiran10299)
