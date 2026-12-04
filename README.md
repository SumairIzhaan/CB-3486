# Crop Drop Bot — Autonomous Agricultural Logistics Robot

An autonomous line-following and pick-and-place logistics robot developed in simulation (**CoppeliaSim**) and deployed on **STM32** hardware. The robot navigates complex arena transitions using **Reinforcement Learning + PID control**, classifies color-coded crates via a **TCS 3200 RGB sensor**, and transports payloads to target zones using an electromagnetic actuator—completing the full run in **1 minute 15 seconds** (against a 7-minute competition limit).

## Demo Videos
* **Full Run & Project Demo:** [Watch Demo Video]([ADD_YOUR_VIDEO_LINK_HERE](https://youtu.be/DaT9DhwCmvw))

## Key Technical Highlights
* **Hybrid Navigation & Control:** Combined **PID control** with **Reinforcement Learning** (C/Python) to process real-time IR sensor array feedback and handle sharp turns and line transitions reliably.
* **Optical Classification & Actuation:** Integrated a **TCS 3200 RGB color sensor** with an **electromagnet** to detect, pick up, sort, and drop color-coded crates at designated drop zones.
* **Sim-to-Real Workflow:** Validated navigation, sensing, and task scheduling inside **CoppeliaSim** before flashing and tuning firmware on the **STM32** microcontroller.

## Tech Stack & Hardware
| Category | Components / Tools |
| :--- | :--- |
| **Microcontroller & IDE** | STM32, STM32CubeIDE |
| **Languages** | C, Python |
| **Simulation** | CoppeliaSim |
| **Sensors & Actuators** | IR Sensor Array, TCS 3200 RGB Color Sensor, N20 Motors, Electromagnet |
| **Algorithms** | PID Control, Reinforcement Learning |
