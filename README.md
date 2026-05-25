# Burn Robot

Dual-arm robotic burn-treatment simulation project based on Isaac Sim.

This project is a presentation-oriented MVP for a robotic burn-treatment system. It demonstrates the concept of using visual recognition, coordinate localization, robotic motion planning, and modular end-effectors to assist burn wound treatment in a simulated surgical environment.

## Project Overview

The system follows a closed-loop workflow:

1. Burn wound image acquisition
2. Burn severity classification and target localization
3. Coordinate mapping from vision space to robot workspace
4. Dual-arm robotic motion planning
5. End-effector approach and treatment simulation
6. Visualization and animation for academic presentation

The project focuses on concept validation and visual demonstration rather than clinical deployment.

## Main Features

- Surgical bed scene modeling
- Dual UR5e robotic arm simulation
- Top vision camera module
- Burn wound simulation blocks
- Modular robotic end-effector design
- Treatment nozzle / drug delivery module
- Pressure suction cup for skin fixation
- Gripper module for auxiliary tool handling
- Numerical IK-based treatment-tip positioning
- Trajectory animation generation
- Presentation-ready screenshots and GIF outputs

## System Architecture

The overall system can be described as:

```text
Burn wound image
        ↓
Visual detection and classification
        ↓
Target coordinate estimation
        ↓
Coordinate mapping
        ↓
Inverse kinematics / motion planning
        ↓
Dual-arm coordinated treatment
        ↓
Treatment-tip approach and execution
