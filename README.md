# Data-Driven Identification and LQR Control of Fixed-Wing UAV Roll Dynamics

A MATLAB implementation of **Dynamic Mode Decomposition with control (DMDc)** for identifying fixed-wing unmanned aerial vehicle (UAV) roll dynamics from input–state data, designing a discrete-time Linear Quadratic Regulator (LQR), and comparing its performance against a conventional PID controller.

This repository was developed collaboratively by two students as a term project for a Data-Driven Control course at Istanbul Technical University (ITU). It includes the modeling, identification, controller design, simulation, robustness evaluation, and physical animation stages of the study.

## Overview

## Simulation Demo

<p align="center">
  <img src="animations/UAV_LQR_vs_PID.gif" width="850" alt="UAV Roll Control Animation">
</p>

<p align="center">
  <em>DMDc-based LQR vs conventional PID under multiple-step roll reference commands.</em>
</p>

The objective is to investigate whether a model identified from simulated input–state measurements can provide a suitable foundation for feedback control without using the physical state-space matrices directly in the LQR design.

The workflow is:

```mermaid
flowchart TD
    A[Physical roll dynamics] --> B[RK4 and data generation]
    B --> C[Training, validation and test trajectories]
    C --> D[DMDc identification and rank selection]
    D --> E[Discrete-time LQR design]
    A --> F[Conventional PID design]
    E --> G[Nominal closed-loop comparison]
    F --> G
    G --> H[Robustness analysis]
    H --> I[Data-driven physical animation]
```

The DMDc estimator, Riccati iteration, PID controller, RK4 integrator, and performance metrics are implemented explicitly in MATLAB rather than relying on dedicated system identification or control design solvers.

## System model

The reduced-order roll model uses the roll angle $\phi$, roll rate $p$, and aileron deflection $\delta_a$:

$$
\dot{\phi}=p,\qquad \dot{p}=a_p p+b_a\delta_a+d.
$$

Here, $d$ is an additive external roll acceleration disturbance. The continuous-time physical model is integrated using fourth-order Runge–Kutta (RK4) with a zero-order-held control input.

| Parameter | Nominal value |
| --- | ---: |
| Roll damping, $a_p$ | −11.5277 s⁻¹ |
| Control effectiveness, $b_a$ | 61.2479 s⁻² |
| Sampling period | 0.02 s |
| Sampling frequency | 50 Hz |
| Nominal airspeed | 25 m/s |
| Wingspan | 2.8956 m |
| Aileron deflection limit | ±20° |
| Roll angle limit (evaluated, not clamped) | ±45° |
| Reference angle limit | ±30° |

DMDc estimates the discrete-time matrices $\hat A$ and $\hat B$ from snapshot matrices $X$, $X_+$ and input matrix $U$:

$$
X_+\approx \hat A X+\hat B U.
$$

A truncated SVD of the augmented snapshot matrix is used to identify the model. Independent validation trajectories are used to select the rank; independent test trajectories assess one-step prediction and free-run performance. The selected rank is **3**.

## Controller design

- **DMDc-LQR:** Discrete-time state feedback using the identified model. The discrete algebraic Riccati equation is solved by iterative updates.
- **PID baseline:** Conventional PID with derivative action on the measured roll rate and conditional integration for anti-windup. Gains are selected using the nominal physical model and pole placement.
- **Tuning:** A grid search evaluates LQR weighting matrices and PID pole combinations against tracking and control effort criteria. The selected gains remain fixed in all subsequent robustness tests.

## Results

### Nominal reference tracking

A 30° step command over a 5 s simulation produced the following results:

| Metric | DMDc-LQR | PID |
| --- | ---: | ---: |
| Tracking RMSE (°) | **5.6136** | 5.6483 |
| 2% settling time (s) | **0.62** | 0.66 |
| Overshoot (%) | **≈ 0** | 0.9550 |
| Final absolute error (°) | **≈ 0** | 0.2041 |
| Quadratic control effort (rad²·s) | 0.028841 | **0.027787** |

### Robustness evaluation

The study includes **32 cases per controller (64 closed-loop simulations)**:

| ID | Scenario |
| --- | ---: |
| S0 | Nominal tracking |
| S1 | Roll damping uncertainty (±20%) |
| S2 | Control effectiveness uncertainty (±20%) |
| S3 | Combined parameter uncertainty (four corners) |
| S4 | Constant disturbance (+1.5 rad/s², 5–60 s) |
| S5 | Temporary disturbance (−3 rad/s², 4–4.5 s) |
| S6 | Measurement noise (0.3° and 1.5°/s standard deviations) |
| S7 | Multiple-step reference tracking |

Key observations:

- LQR achieved lower tracking RMSE in all nine tested parameter configurations, while PID consistently required less quadratic control effort in those configurations.
- PID integral action substantially reduced the constant-disturbance tracking error. The standard LQR did not return to the ±0.5° error band under that persistent disturbance.
- Across 20 paired measurement-noise trials, LQR produced approximately 33% less mean control input total variation than PID.
- Both controllers satisfied the sampled roll-angle and applied aileron constraints in all 64 robustness simulations.


## Repository structure

```text
.
├── setup_project.m
├── run_all.m
├── README.md
├── scripts/
│   ├── generate_data.m
│   ├── identify_model.m
│   ├── run_model_validation.m
│   ├── run_controller_tuning.m
│   ├── run_lqr_design.m
│   ├── run_pid_comparison.m
│   ├── run_robustness_analysis.m
│   └── run_uav_animation.m
├── src/
│   ├── controller/
│   │   ├── lqr_design.m
│   │   ├── pid_controller.m
│   │   └── evaluate_controller.m
│   ├── identification/
│   │   ├── generate_dataset.m
│   │   ├── dmdc_iden.m
│   │   └── validate_model.m
│   ├── plant/
│   │   ├── parameters.m
│   │   ├── roll_dynamics.m
│   │   └── rk4_step.m
│   ├── simulation/
│   │   ├── tracking_metrics.m
│   │   ├── simulate_closed_loop.m
│   │   └── robustness_metrics.m
│   └── utils/
│       ├── deg2rad.m
│       └── rad2deg.m
├── tests/
│   ├── test_rk4.m
│   └── test_roll_dynamics.m
├── data/          # Generated datasets
├── results/       # Identified models, controllers, metrics, and figures/
├── animations/    # Generated MP4 / GIF
└── docs/          # Project documentation,
```

The output directories are created by `setup_project.m` when needed. Generated files do not have to be committed to reproduce the study.

## Getting started

### Requirements

- A recent version of MATLAB supporting `tiledlayout`, tables, `hgtransform`, `getframe`, and `VideoWriter`.
- A graphical MATLAB session for rendering and capturing animation frames.
- Optional: [FFmpeg](https://ffmpeg.org/) with the `libx264` encoder, available on the system PATH, for automatic H.264 MP4 conversion.

No dedicated identification or optimal-control solver is required by the implemented algorithms. MATLAB's standard numerical and graphics functions are used throughout.

### Setup

Clone the repository using the URL shown under GitHub's **Code** menu, or download and extract its ZIP archive. Open MATLAB in the repository root and execute:

```matlab
setup_project
```

This registers the source, script, and test directories on the MATLAB path and creates the required output directories. Keep the working directory at the project root so relative file paths resolve correctly.

### Run the project

```matlab
run_all
```

This runs the configured end-to-end pipeline. Existing generated results and animation files may be overwritten.

To execute the main analysis stages individually, without repeating the controller grid search:

```matlab
setup_project
generate_data
identify_model
run_model_validation
run_lqr_design
run_pid_comparison
run_robustness_analysis
run_uav_animation
```

The final controller design scripts contain the selected tuning parameters. The search can therefore be skipped for routine runs. To reproduce the original controller tuning, run `run_controller_tuning` after model validation and before final controller design. If modifying the tuning grid, the selected parameters in the final design scripts must be updated consistently before running the comparison.

### Preliminary tests

```matlab
setup_project
test_roll_dynamics
test_rk4
```

These scripts check the physical dynamics and numerical integration independently of the identification and controller design stages.

## Generated outputs

| Path | Description |
| --- | --- |
| `data/uav_roll_datasets.mat` | Independent training, validation and test trajectories |
| `results/dmdc_model.mat` | Identified DMDc model |
| `results/dmdc_validated_model.mat` | Validated model and rank selection results |
| `results/lqr_controller.mat` | LQR gain, weighting matrices and design diagnostics |
| `results/lqr_nominal_simulation.mat` | Nominal LQR simulation |
| `results/pid_controller.mat` | PID gains |
| `results/controller_comparison.mat` | Nominal LQR–PID comparison |
| `results/controller_tuning.mat` | Optional grid-search results |
| `results/robustness_results.mat` | Full robustness simulation data and metrics |
| `results/robustness_summary.csv` | All robustness case metrics |
| `results/noise_monte_carlo_summary.csv` | Noise trial statistics |
| `results/multiple_step_summary.csv` | Per-step tracking metrics |
| `animations/UAV_LQR_vs_PID.avi/.gif/.mp4` | Generated animations |

## Physical animation

The reference sequence is:

**0° → +20° → −25° → +15° → 0°**

The current export settings use a nominal 1000 × 636 figure at 20 FPS. MATLAB creates a Motion JPEG AVI first. If FFmpeg is installed and enabled, the script converts it to H.264 MP4 using CRF 23 and the `slow` preset. The AVI is retained if conversion fails.

Set `keep_AVI = false` in `scripts/run_uav_animation.m` to remove the intermediate AVI only after successful automatic MP4 conversion. GIF export is controlled by `save_GIF`.

## Limitations and future work

- The plant is a linear, reduced-order, roll-only model at nominal constant airspeed; pitch, yaw, lateral coupling, and full flight dynamics are not represented.
- Identification data are generated by the simulator. Near-machine-precision identification errors in noise-free data should not be interpreted as real-world identification accuracy.
- The actuator model includes amplitude saturation but not actuator dynamics or slew-rate limits. Input variation is a command activity metric, not a measured mechanical wear or energy-consumption value.
- The noise and disturbance profiles are illustrative simulation conditions, not measured sensor or flight specifications.

## Authors

This project was developed jointly by:

- **Hasan Pul**
- **Zeynep Azra Doğan**

Academic term project — Data-Driven Control, 2026.

## References

- Proctor, J. L., Brunton, S. L., & Kutz, J. N. (2016). *Dynamic Mode Decomposition with Control*. SIAM Journal on Applied Dynamical Systems, 15(1), 142–161. [doi:10.1137/15M1013857](https://doi.org/10.1137/15M1013857).
- R. W. Beard and T. W. McLain, Small Unmanned Aircraft: Theory and Practice. Princeton University Press, 2012.
- [MathWorks MATLAB Documentation](https://www.mathworks.com/help/matlab/).
- [FFmpeg Documentation](https://ffmpeg.org/documentation.html).
