%% DMDc-Based UAV Roll Control

setup_project;

% 1. Generate Datasets
generate_data;

% 2. DMDc Model Identification
identify_model;

% 3. Model Validation
run_model_validation;

% 4. Controller Tuning
run_controller_tuning;

% 5. LQR Controller Design
run_lqr_design;

% 6. PID Controller Comparasion
run_pid_comparison;

% 7. Robustness Analysis
run_robustness_analysis;

% 8. Animations
run_uav_animation;

fprintf('All project stages completed.\n');