%% LQR and PID Performance Comparison

parameters;

load('results/lqr_nominal_simulation.mat', 'Sim');

LQR = Sim;

%% Calculate PID Gains
desired_poles = [-6.5, -22, -0.1]; % poles from grid search
coeff = poly(desired_poles);
Gains.Kp = coeff(3)/P.ba;
Gains.Ki = coeff(4)/P.ba;
Gains.Kd = (coeff(2)+P.ap)/P.ba;

fprintf('\nPID Controller Design\n');
fprintf('Kp: %.6f\n',Gains.Kp);
fprintf('Ki: %.6f\n',Gains.Ki);
fprintf('Kd: %.6f\n',Gains.Kd);
disp('Desired continuous-time poles:');
disp(desired_poles);

%% PID Simulation
t = LQR.t;
N = length(t)-1;
reference = LQR.reference;
x0 = LQR.X(:,1);
assert(all(abs(diff(t)-P.Ts) < 1e-10));
assert(abs(reference(1)-30*pi/180) < 1e-10);

X = zeros(2,N+1);
X(:,1) = x0;
U_applied = zeros(1,N);
U_command = zeros(1,N);
Z = zeros(1,N+1);

for k = 1:N

    % Calculate PID control input
    [U_applied(k),U_command(k),Z(k+1)] = ...
        pid_controller(X(:,k),reference(k),Z(k),Gains,P);

    % Simulate physical UAV dynamics
    X(:,k+1) = rk4_step(X(:,k),U_applied(k),P,0);

end

PID.t = t;
PID.X = X;
PID.U = U_applied;
PID.U_command = U_command;
PID.reference = reference;
PID.Z = Z;

% performance metrics
M_LQR = tracking_metrics(LQR,P);
M_PID = tracking_metrics(PID,P);

Metric = {
    'Tracking RMSE (deg)'
    'Settling time (s)'
    'Overshoot (%)'
    'Final error (deg)'
    'Control effort (rad^2 s)'
    'RMS input (deg)'
    'Maximum input (deg)'
    'Saturation duration (s)'
    'Roll violations'
    'Input violations'
    };

LQR_values = [
    M_LQR.rmse
    M_LQR.settling_time
    M_LQR.overshoot
    M_LQR.final_error
    M_LQR.control_effort
    M_LQR.rms_input
    M_LQR.max_input
    M_LQR.saturation_duration
    M_LQR.roll_violations
    M_LQR.input_violations
    ];

PID_values = [
    M_PID.rmse
    M_PID.settling_time
    M_PID.overshoot
    M_PID.final_error
    M_PID.control_effort
    M_PID.rms_input
    M_PID.max_input
    M_PID.saturation_duration
    M_PID.roll_violations
    M_PID.input_violations
    ];

ComparisonTable = table( ...
    Metric,LQR_values,PID_values, ...
    'VariableNames',{'Metric','LQR','PID'});
disp(' ');
disp('LQR vs PID Performance Comparison');
disp(ComparisonTable);

% Save and plot
save('results/pid_controller.mat','Gains');

save('results/controller_comparison.mat', ...
    'LQR','PID','M_LQR','M_PID', ...
    'ComparisonTable');

figure('Name','LQR vs PID Comparison', ...
    'Color','w');

subplot(4,1,1);

plot(t,reference*180/pi, ...
    'k--','LineWidth',1.5);

hold on;

plot(t,LQR.X(1,:)*180/pi, ...
    'b','LineWidth',1.8);

plot(t,PID.X(1,:)*180/pi, ...
    'r','LineWidth',1.5);

ylabel('Roll Angle (deg)');
title('Reference Tracking');

legend('Reference','LQR','PID', ...
    'Location','best');

grid on;

subplot(4,1,2);

plot(t,LQR.X(2,:)*180/pi, ...
    'b','LineWidth',1.8);

hold on;

plot(t,PID.X(2,:)*180/pi, ...
    'r','LineWidth',1.5);

ylabel('Roll Rate (deg/s)');
title('Roll Rate Comparison');

legend('LQR','PID');

grid on;

subplot(4,1,3);

stairs(t,[LQR.U,LQR.U(end)]*180/pi, ...
    'b','LineWidth',1.8);

hold on;

stairs(t,[PID.U,PID.U(end)]*180/pi, ...
    'r','LineWidth',1.5);

yline(P.delta_a_max*180/pi,'k--');

yline(-P.delta_a_max*180/pi,'k--');

ylabel('Aileron (deg)');
title('Applied Control Input');

legend('LQR','PID','Upper limit', ...
    'Lower limit');

grid on;

subplot(4,1,4);

plot(t,(reference-LQR.X(1,:))*180/pi, ...
    'b','LineWidth',1.8);

hold on;

plot(t,(reference-PID.X(1,:))*180/pi, ...
    'r','LineWidth',1.5);

xlabel('Time (s)');
ylabel('Error (deg)');
title('Tracking Error Comparison');

legend('LQR','PID');

grid on;

sgtitle('Data-Driven LQR vs Conventional PID');

figure('Name','PID Integral State', ...
    'Color','w');

plot(t,Z*180/pi,'r','LineWidth',1.8);

xlabel('Time (s)');
ylabel('Integral State (deg s)');
title('PID Integral State with Anti-Windup');

grid on;

disp('Controller comparison completed.');