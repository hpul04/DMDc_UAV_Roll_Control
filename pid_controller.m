function [u_applied, u_command, z_next] = pid_controller(x, phi_ref, z, Gains, P)
% PID_CONTROLLER
% Discrete PID controller with conditional
% integration anti-windup.
%
% Inputs:
%   x       : Current state [phi; p]
%   phi_ref : Reference roll angle [rad]
%   z       : Integral state
%   Gains   : PID gain structure
%   P       : Physical parameter structure
%
% Outputs:
%   u_applied : Saturated control input
%   u_command : Unsaturated control command
%   z_next    : Updated integral state

phi = x(1);
p = x(2);

e = phi_ref - phi; % error

% PID Components
U_P = Gains.Kp*e;
U_I = Gains.Ki*z;
U_D = -Gains.Kd*p;

%commanded output
u_command = U_P + U_I + U_D;

%actuator saturation
u_applied = max(-P.delta_a_max, min(P.delta_a_max, u_command));

%anti-windup
positive_windup = (u_command >= P.delta_a_max) && (e>0);
negative_windup = (u_command <= -P.delta_a_max) && (e<0);

if positive_windup || negative_windup
    z_next = z;
else
    z_next = z + P.Ts*e;
end

end