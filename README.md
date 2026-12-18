<div align="center">

# Simplified Tyre Dynamics Model

### A MATLAB & Simulink Simulation Study of Four-Wheel Tyre Dynamics

![Project Status](https://img.shields.io/badge/Status-COMPLETED-brightgreen)
![Platform](https://img.shields.io/badge/Platform-MATLAB%20%7C%20Simulink-blue)

**Simplified Four-Wheel Tyre Dynamics and Vehicle Response Model**

</div>

---

## Project Overview

This project focuses on the mathematical modelling, simulation and analysis of automotive tyre dynamics using MATLAB and Simulink.

The objective is to develop a modular four-wheel tyre dynamics model to investigate tyre force generation, slip behaviour, transient response and the influence of dynamic normal loads.

The model integrates individual wheel rotational dynamics, Pacejka-based tyre force generation, transient tyre relaxation and simplified vehicle-level dynamics.

### Main Modelling Areas

- Longitudinal and lateral tyre force generation.
- Slip ratio and slip angle calculations.
- Pacejka Magic Formula tyre model.
- Combined-slip friction limitation and camber effects.
- Transient longitudinal and lateral tyre relaxation.
- Four independent wheel rotational dynamics.
- Vehicle longitudinal, lateral and yaw dynamics.
- Simplified sprung-body pitch and roll dynamics.
- Dynamic four-corner normal-load estimation.

## Simulation Scenarios

The model has been simulated under three driving manoeuvres:

- **Acceleration:** Longitudinal tyre forces and rearward load transfer.
- **Braking:** Braking forces and forward load transfer.
- **Steering:** Lateral tyre forces, yaw response and lateral load transfer.

## Simulation Results

### Acceleration
![Acceleration Results](Figures/acceleration_results.png)

### Braking
![Braking Results](Figures/braking_results.png)

### Steering
![Steering Results](Figures/steering_results.png)

---

> **Project Status:** The current simplified tyre dynamics model has been implemented and simulated for acceleration, braking and steering scenarios. Numerical consistency checks have been performed. Experimental validation against measured tyre or vehicle data remains future work.
