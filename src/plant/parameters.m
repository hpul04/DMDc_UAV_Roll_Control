clear;
clc;
close all;

%% Parameters of Aerosonde UAV

%% 1. Physical parameters of Aerosonde UAV

P.Ixx = 0.8244;       % Roll moment of inertia [kg*m^2]
P.S   = 0.55;         % Wing area [m^2]
P.b   = 2.8956;       % Wingspan [m]
P.rho = 1.2682;       % Air density [kg/m^3]
P.Va  = 25;           % Nominal airspeed [m/s]

%% 2. Aerodynamic Coeff

P.Cl_p  = -0.26;      % Roll damping derivative
P.Cl_da = 0.08;       % Aileron effectiveness [1/rad]

%% 3. Roll dynamics coefficients

P.ap = (P.rho * P.Va * P.S * P.b^2 * P.Cl_p) ...
    / (4 * P.Ixx);

P.ba = (P.rho * P.Va^2 * P.S * P.b * P.Cl_da) ...
    / (2 * P.Ixx);

%% 4. Continuous-time state-space matrices

P.Ac = [0, 1;
    0, P.ap];

P.Bc = [0;
    P.ba];

P.C = [1, 0];

P.D = 0;

P.E = [0; 1];

%% 5. Simulation parameters

P.Ts = 0.02;          % Sampling time [s]
P.fs = 1 / P.Ts;      % Sampling frequency [Hz]

%% 6. Physical constraints

P.delta_a_max = 20 * pi / 180;  % Aileron limit [rad]
P.phi_max     = 45 * pi / 180;  % Roll angle limit [rad]
P.phi_ref_max = 30 * pi / 180;  % Reference limit [rad]

fprintf('UAV Parameters\n');

fprintf('Roll damping (ap): %.4f 1/s\n', P.ap);
fprintf('Control effectiveness (ba): %.4f 1/s^2\n', P.ba);
fprintf('Sampling time: %.3f s\n', P.Ts);
fprintf('Sampling frequency: %.1f Hz\n', P.fs);

disp('Continuous-time A matrix:');
disp(P.Ac);

disp('Continuous-time B matrix:');
disp(P.Bc);

disp('Open-loop eigenvalues:');
disp(eig(P.Ac));