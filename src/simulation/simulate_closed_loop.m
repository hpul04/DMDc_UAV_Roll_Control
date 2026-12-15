function Sim = simulate_closed_loop(type, Gains, Pplant, t, reference, x0, d, Noise)
% SIMULATE_CLOSED_LOOP
% Common closed-loop simulator for LQR and PID.
%
% Supports:
%   Parameter uncertainty
%   External disturbances
%   Measurement noise
%   Time-varying references

% Dimensions
N = length(t) - 1;
assert(N >= 1);
assert(length(reference) == N+1);
assert(length(d) == N);
assert(isequal(size(Noise),[2 N+1]));
assert(isequal(size(x0),[2 1]));
assert(all(abs(diff(t)-Pplant.Ts) < 1e-10));
assert(all(abs(reference) <= Pplant.phi_ref_max+1e-12));

% Variables
X = zeros(2,N+1);
X(:,1) = x0;
X_measured = zeros(2,N+1);
U_applied = zeros(1,N);
U_command = zeros(1,N);
Z = zeros(1, N+1);

%% Closed Loop Sim

for k = 1:N

    % True State + sensor noise
    X_measured(:,k) = X(:,k) + Noise(:,k);
    x_m = X_measured(:,k);
    phi_ref = reference(k);

    % Controller
    switch type
        case 'LQR'
            x_ref = [phi_ref; 0];
            e = x_m - x_ref;
            U_command(k) = -Gains.K*e;
            U_applied(k) = max(-Pplant.delta_a_max, min(Pplant.delta_a_max, U_command(k)));

        case 'PID'
            [U_applied(k),U_command(k),Z(k+1)] = ...
                pid_controller(x_m, phi_ref, Z(k), Gains, Pplant);
        otherwise
            error('Unkown controller type.');
    end

    % Physical plant
    X(:,k+1) = rk4_step(X(:,k),U_applied(k),Pplant,d(k));

    assert(all(isfinite(X(:,k+1))), 'Non-finite simulation state.');

end

% Final measured state
X_measured(:,end) = X(:,end)+Noise(:,end);

% Store simulation results

Sim.type = type;
Sim.t = t;
Sim.X = X;
Sim.X_measured = X_measured;
Sim.U = U_applied;
Sim.U_command = U_command;
Sim.reference = reference;
Sim.disturbance = d;
Sim.Noise = Noise;
Sim.Pplant = Pplant;

if strcmp(type,'PID')
    Sim.Z = Z;
else
    Sim.Z = [];
end

end