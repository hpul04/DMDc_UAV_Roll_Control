
%% Verification of RK4 Numerical Integration
% DMDc - Fixed-Wing UAV Roll Control

parameters;

%% 1. Equilibrium test

x_eq = [0; 0];

x_eq_next = rk4_step(x_eq, 0, P, 0);

assert(norm(x_eq_next - x_eq) < 1e-12, ...
       'Equilibrium test failed.');

disp('Equilibrium test passed.');

%% 2. Simulation settings

T_end = 1;
t = 0:P.Ts:T_end;

N = length(t);

% Initial conditions
phi0 = 0;
p0 = 0;

x0 = [phi0; p0];

% Constant aileron input: 10 deg
u = 10*pi/180;

% Apply actuator saturation
u = max(-P.delta_a_max, ...
        min(P.delta_a_max, u));

% External disturbance
d = 0;

%% 3. Preallocate state history

X = zeros(2, N);

X(:,1) = x0;

%% 4. RK4 numerical simulation

for k = 1:N-1

    X(:,k+1) = rk4_step(X(:,k), u, P, d);

end

%% 5. Analytical solution

p_ss = -P.ba*u/P.ap;

p_exact = p_ss + (p0 - p_ss)*exp(P.ap*t);

phi_exact = phi0 + p_ss*t ...
    + ((p0 - p_ss)/P.ap)*(exp(P.ap*t) - 1);

X_exact = [phi_exact;
           p_exact];

%% 6. Calculate numerical integration errors

error = X - X_exact;

max_phi_error = max(abs(error(1,:)));
max_p_error   = max(abs(error(2,:)));

fprintf('\nRK4 Verification Results\n');
fprintf('------------------------\n');

fprintf('Maximum roll angle error: %.6e rad\n', ...
        max_phi_error);

fprintf('Maximum roll rate error: %.6e rad/s\n', ...
        max_p_error);

fprintf('Maximum roll angle error: %.6e deg\n', ...
        max_phi_error*180/pi);

fprintf('Maximum roll rate error: %.6e deg/s\n', ...
        max_p_error*180/pi);

fprintf('Steady-state roll rate: %.4f deg/s\n', ...
        p_ss*180/pi);

%% 7. Automated accuracy tests

assert(max_phi_error < 1e-5, ...
       'Roll angle accuracy test failed.');

assert(max_p_error < 2e-5, ...
       'Roll rate accuracy test failed.');

disp('All RK4 accuracy tests passed.');

%% 8. Check roll angle constraint

violation = abs(X(1,:)) > P.phi_max;

fprintf('Roll angle violation detected: %d\n', ...
        any(violation));

%% 9. Plot numerical and analytical solutions

figure('Name','RK4 Verification', ...
       'Color','w');

subplot(3,1,1);

plot(t, X(1,:)*180/pi, ...
     'b-', 'LineWidth', 1.8);

hold on;

plot(t, phi_exact*180/pi, ...
     'r--', 'LineWidth', 1.3);

yline(P.phi_max*180/pi, 'k:');

xlabel('Time (s)');
ylabel('Roll Angle (deg)');
title('Roll Angle Response');
legend('RK4','Analytical','Roll limit', ...
       'Location','best');
grid on;

subplot(3,1,2);

plot(t, X(2,:)*180/pi, ...
     'b-', 'LineWidth', 1.8);

hold on;

plot(t, p_exact*180/pi, ...
     'r--', 'LineWidth', 1.3);

xlabel('Time (s)');
ylabel('Roll Rate (deg/s)');
title('Roll Rate Response');
legend('RK4','Analytical','Location','best');
grid on;

subplot(3,1,3);

stairs(t, u*180/pi*ones(size(t)), ...
       'k-', 'LineWidth', 1.8);

xlabel('Time (s)');
ylabel('Aileron (deg)');
title('Applied Aileron Input');
ylim([-25 25]);
grid on;

sgtitle('Open-Loop UAV Roll Dynamics');

%% 10. Plot numerical integration errors

figure('Name','RK4 Integration Error', ...
       'Color','w');

subplot(2,1,1);

plot(t, error(1,:)*180/pi, ...
     'LineWidth', 1.5);

xlabel('Time (s)');
ylabel('Error (deg)');
title('Roll Angle Integration Error');
grid on;

subplot(2,1,2);

plot(t, error(2,:)*180/pi, ...
     'LineWidth', 1.5);

xlabel('Time (s)');
ylabel('Error (deg/s)');
title('Roll Rate Integration Error');
grid on;
