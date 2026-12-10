function dx = roll_dynamics(x, u, P, d)
% Continuous Roll Dynamics of fixed-wing UAV.

% Inputs:
%   x : State vector [phi; p]
%       phi = Roll angle [rad]
%       p   = Roll rate [rad/s]
%
%   u : Applied aileron deflection [rad]
%   P : UAV physical parameter structure
%   d : External roll acceleration disturbance [rad/s^2]
%
% Output:
%   dx : State derivative vector [rad/s; rad/s^2]

if nargin < 4 % default disturbance
    d = 0; 
end

phi = x(1);
p   = x(2);

phi_dot = p;
p_dot   = P.ap * p + P.ba * u + d;

dx = [phi_dot;
      p_dot];
end