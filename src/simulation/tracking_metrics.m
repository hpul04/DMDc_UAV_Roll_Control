function M = tracking_metrics(Sim, P)
% TRACKING_METRICS
% Calculate performance metrics for a constant step reference.

t = Sim.t;
phi_deg = rad2deg(Sim.X(1,:));
ref_deg = rad2deg(Sim.reference);
u_deg = rad2deg(Sim.U);

%tracking error
e = ref_deg - phi_deg;
M.rmse = sqrt(mean(e.^2));
M.final_error = abs(e(end));

step_amplitude = ref_deg(end) - phi_deg(1);

assert(all(abs(ref_deg-ref_deg(1)) < 1e-10), 'Reference must be constant.');
assert(abs(step_amplitude) > 1e-10, 'Step amplitude must be nonzero.');

% Overshoot
direction = sign(step_amplitude);
M.overshoot = max(0, ...
    max(direction*(phi_deg-ref_deg(end))) ...
    /abs(step_amplitude)*100);

% Settling Time
settling_band = 0.02*abs(step_amplitude);

last_outside = find(abs(e) > settling_band,1,'last');

if isempty(last_outside)
    M.settling_time = 0;
elseif last_outside == length(t)
    M.settling_time = inf;
else
    M.settling_time = t(last_outside+1);
end

% Control Effort
M.control_effort = P.Ts*sum(Sim.U.^2);
M.rms_input = sqrt(mean(u_deg.^2));
M.max_input = max(abs(u_deg));

% Constraints Counters
M.roll_violations = sum(abs(Sim.X(1,:)) > P.phi_max);
M.input_violations = sum(abs(Sim.U) > P.delta_a_max+1e-12);

% Saturation Statistics
M.saturation_count = sum(abs(Sim.U_command) > P.delta_a_max+1e-12);
M.saturation_duration = M.saturation_count*P.Ts;
M.saturation_percentage = 100*M.saturation_count/length(Sim.U);

end