function x_next = rk4_step(x, u, P, d)
% RK4_STEP
% Fourth-order Runge-Kutta numerical integration for fixed-wing UAV roll dynamics.
%
% Inputs:
%   x : Current state vector [phi; p]
%   u : Applied aileron deflection [rad]
%   P : Physical and simulation parameters
%   d : External disturbance [rad/s^2]
%
% Output:
%   x_next : State vector at the next sampling time

if nargin < 4 % default disturbance
    d = 0;
end

% Integration step size
h = P.Ts;

% RK4 Slopes
k1 = roll_dynamics(x, u, P, d);

k2 = roll_dynamics(x + (h/2)*k1, u, P, d);

k3 = roll_dynamics(x + (h/2)*k2, u, P, d);

k4 = roll_dynamics(x + h*k3, u, P, d);

% Calculate next step

x_next = x + (h/6)*(k1 + 2*k2 + 2*k3 + k4);

end