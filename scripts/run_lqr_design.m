%% Data-Driven LQR Controller Design

parameters;

load('results/dmdc_validated_model.mat', 'Model');

assert(Model.rank == 3);
assert(abs(Model.Ts - P.Ts) < 1e-12);

A = Model.A;
B = Model.B;

% L and Q matrices
phi_error_scale = deg2rad(10);
p_scale = deg2rad(60);
u_scale = deg2rad(20);

% Baseline weights
Q0 = diag([1/phi_error_scale^2, 1/p_scale^2]);
R0 = 1/u_scale^2;

% Selected multipliers from grid search
alpha_phi = 2;
alpha_p = 0.5;
alpha_u = 2;

% Optimized weighting matrices
Q = diag([alpha_phi*Q0(1,1), alpha_p*Q0(2,2)]);
R = alpha_u*R0;

% Design LQR Controller
[K, S, info] = lqr_design(A, B, Q, R);

% controller informations
fprintf('\nLQR Controller Design Results\n');
disp('Q matrix:');
disp(Q);
disp('R matrix:');
disp(R);
disp('Riccati solution:');
disp(S);
disp('LQR feedback gain:');
disp(K);
fprintf('Controllability rank: %d\n', info.controllability_rank);
fprintf('Riccati iterations: %d\n', info.iterations);
fprintf('Relative Riccati residual: %.6e\n', info.relative_residual);
disp('Open-loop poles:');
disp(info.open_loop_poles);
disp('Closed-loop poles:');
disp(info.closed_loop_poles);
fprintf('Closed-loop spectral radius: %.6f\n', info.spectral_radius);

% closed-loop simulation settings

T_end = 5;
N = round(T_end/P.Ts);
t = (0:N)*P.Ts;
phi_ref = 30*pi/180;
assert(abs(phi_ref) <= P.phi_ref_max+1e-12);
x_ref = [phi_ref;0];
x0 = [0;0];

% simulation variables

X = zeros(2,N+1);
X(:,1) = x0;
U_command = zeros(1,N);
U_applied = zeros(1,N);

%% Closed-loop simulation

for k = 1:N

    % State tracking error
    e = X(:,k) - x_ref;

    % LQR control law
    U_command(k) = -K*e;

    % Apply actuator saturation
    U_applied(k) = max(-P.delta_a_max, min(P.delta_a_max,U_command(k)));

    % Simulate the physical UAV
    X(:,k+1) = rk4_step( X(:,k),U_applied(k),P,0);

end

phi_deg = rad2deg(X(1,:));
p_deg = rad2deg(X(2,:));
ref_deg = rad2deg(phi_ref);
u_deg = rad2deg(U_applied);
u_command_deg = rad2deg(U_command);

% Tracking performance

tracking_error = ref_deg - phi_deg;
rmse = sqrt(mean(tracking_error.^2));
final_error = abs(tracking_error(end));
overshoot = max(0, (max(phi_deg)-ref_deg)/ref_deg*100);

settling_band = 0.02*abs(ref_deg); % 2 percent band

last_outside = find( ...
    abs(tracking_error) > settling_band, ...
    1,'last');

if isempty(last_outside)
    settling_time = 0;
elseif last_outside == length(t)
    settling_time = inf;
else
    settling_time = t(last_outside+1);
end

% constraint verification
roll_violations = sum(abs(X(1,:)) > P.phi_max);
input_violations = sum(abs(U_applied) > P.delta_a_max+1e-12);
saturation_count = sum(abs(U_command) > P.delta_a_max+1e-12);

% Display tracking performance

fprintf('\nNominal Tracking Performance\n');
fprintf('Reference angle: %.2f deg\n',ref_deg);
fprintf('Final roll angle: %.6f deg\n', ...
    phi_deg(end));
fprintf('Final roll rate: %.6e deg/s\n', ...
    p_deg(end));
fprintf('Final tracking error: %.6e deg\n', ...
    final_error);
fprintf('Tracking RMSE: %.6f deg\n',rmse);
fprintf('Overshoot: %.4f %%\n',overshoot);
fprintf('Settling time: %.4f s\n', ...
    settling_time);
fprintf('Maximum applied input: %.4f deg\n', ...
    max(abs(u_deg)));
fprintf('Roll angle violations: %d\n', ...
    roll_violations);
fprintf('Applied input violations: %d\n', ...
    input_violations);
fprintf('Saturated control samples: %d\n', ...
    saturation_count);

% store controller and simulation results

Controller.K = K;
Controller.S = S;
Controller.Q = Q;
Controller.R = R;
Controller.Ts = Model.Ts;
Controller.info = info;

Sim.t = t;
Sim.X = X;
Sim.U = U_applied;
Sim.U_command = U_command;
Sim.reference = phi_ref*ones(size(t));

Metrics.rmse = rmse;
Metrics.final_error = final_error;
Metrics.overshoot = overshoot;
Metrics.settling_time = settling_time;
Metrics.roll_violations = roll_violations;
Metrics.input_violations = input_violations;
Metrics.saturation_count = saturation_count;

save('results/lqr_controller.mat','Controller');

save('results/lqr_nominal_simulation.mat', ...
    'Sim','Metrics');

%% Plot tracking response

figure('Name','Nominal LQR Tracking', ...
    'Color','w');

subplot(3,1,1);

plot(t,phi_deg,'b','LineWidth',1.8);
hold on;

yline(ref_deg,'r--','LineWidth',1.5);

yline(P.phi_max*180/pi,'k:');
yline(-P.phi_max*180/pi,'k:');

xlabel('Time (s)');
ylabel('Roll Angle (deg)');
title('LQR Reference Tracking');

legend('Actual','Reference','Upper limit', ...
    'Lower limit','Location','best');

grid on;

subplot(3,1,2);

plot(t,p_deg,'b','LineWidth',1.8);

xlabel('Time (s)');
ylabel('Roll Rate (deg/s)');
title('Roll Rate Response');

grid on;

subplot(3,1,3);

stairs(t,[u_deg,u_deg(end)], ...
    'b','LineWidth',1.8);

hold on;

stairs(t,[u_command_deg,u_command_deg(end)], ...
    'r--','LineWidth',1.2);

yline(P.delta_a_max*180/pi,'k:');

yline(-P.delta_a_max*180/pi,'k:');

xlabel('Time (s)');
ylabel('Aileron (deg)');
title('Control Input and Saturation');

legend('Applied input','Commanded input', ...
    'Upper limit','Lower limit', ...
    'Location','best');

grid on;

sgtitle('Data-Driven LQR Control');

%% Plot Riccati convergence

figure('Name','Riccati Convergence', ...
    'Color','w');

semilogy(1:info.iterations, ...
    max(info.error_history,eps), ...
    'b','LineWidth',1.8);

hold on;

yline(info.tolerance,'r--');

xlabel('Iteration');
ylabel('Relative Riccati Change');
title('Iterative Riccati Equation Solution');

legend('Convergence error','Tolerance');

grid on;

disp('LQR design and nominal simulation completed.');