# Game Physics Simulation

**Game Physics Simulation** is a collection of real-time physics systems implemented entirely in **C++**, focusing on accurate and efficient behavior for potential use in games and interactive environments.

The project demonstrates custom implementations of physical modeling, numerical integration, and collision handling — all built **from scratch** without external physics engines.

---

## 🧩 Simulation Modules
### 🪢 Mass–Spring System
- Simulates cloth and elastic body dynamics using Hooke’s Law.
- Supports user interaction through a custom **mouse-to-3D mapping** system that allows direct manipulation of simulation points in real time.
- Implemented both **explicit** and **semi-implicit Euler integration** for numerical stability.

### 🧱 Rigid-Body Collision System
- Implements **3D collision detection** between dynamic and static objects.
- Calculates **impulse responses** for physically accurate post-collision motion.
- Uses bounding volumes and projection tests for efficient intersection handling.

### 🌊 Diffusion Solver
- 2D diffusion simulation using both **explicit** and **implicit** finite difference schemes.
- Demonstrates stability–performance trade-offs between numerical solvers.
- Visualizes the spread of scalar quantities across a grid over time.

---

## ⚙️ Technical Overview
- **Language:** C++  
- **Graphics API:** DirectX  
- **Numerical Methods:** Explicit/Semi-Implicit Euler, Finite Difference (Explicit & Implicit)  
- **Physics Concepts:** Hooke’s Law, Impulse Resolution, Collision Detection  
- **Input Handling:** Custom 2D-to-3D mouse position mapping

---
