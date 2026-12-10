
%% Test of UAV Roll Dynamics

parameters;

%% Test 1 - Equilibrium condition

x = [0; 0];
u = 0;
d = 0;

dx1 = roll_dynamics(x, u, P, d);

disp('Test 1 - Equilibrium condition:');
disp(dx1);

%% Test 2 - Aileron input

x = [0; 0];
u = 10 * pi / 180;

dx2 = roll_dynamics(x, u, P, 0);

disp('Test 2 - Aileron input:');
disp(dx2);

%% Test 3 - Roll damping

x = [0; 20 * pi / 180];
u = 0;

dx3 = roll_dynamics(x, u, P, 0);

disp('Test 3 - Roll damping:');
disp(dx3);

%% Test 4 - External disturbance

x = [0; 0];
u = 0;
d = 2;

dx4 = roll_dynamics(x, u, P, d);

disp('Test 4 - External disturbance:');
disp(dx4);

%% Test 5 - State-space consistency

x = [15; 20] * pi / 180;
u = 5 * pi / 180;
d = 0.5;

dx_function = roll_dynamics(x, u, P, d);

dx_matrix = P.Ac*x + P.Bc*u + P.E*d;

error_norm = norm(dx_function - dx_matrix);

fprintf('Test 5 - State-space error: %.2e\n', ...
    error_norm);

%% Automated verification

tol = 1e-10;

assert(norm(dx1) < tol);
assert(dx2(1) == 0 && dx2(2) > 0);
assert(dx3(1) > 0 && dx3(2) < 0);
assert(norm(dx4 - [0; 2]) < tol);
assert(error_norm < tol);

disp('All physical plant tests passed.');
