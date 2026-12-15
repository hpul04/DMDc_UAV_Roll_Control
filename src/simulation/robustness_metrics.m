function M = robustness_metrics(Sim, P)
% ROBUSTNESS_METRICS
% Performance metrics for general closed-loop scenarios.

t = Sim.t;
phi = rad2deg(Sim.X(1,:));
ref = rad2deg(Sim.reference);
u = rad2deg(Sim.U);
e = ref-phi;

% Tracking metrics
M.rmse = sqrt(mean(e.^2));
M.final_error = abs(e(end));
M.max_error = max(abs(e));
M.max_roll = max(abs(phi));

% Control effort
M.control_effort = P.Ts*sum(Sim.U.^2);
M.rms_input = sqrt(mean(u.^2));
M.max_input = max(abs(u));
M.input_variation = sum(abs(diff(u)));

% Constraint violations
M.roll_violations = sum(abs(Sim.X(1,:)) > P.phi_max+1e-12);
M.input_violations = sum(abs(Sim.U) > P.delta_a_max+1e-12);

% Actuator saturation
M.saturation_count = sum(abs(Sim.U_command) > P.delta_a_max+1e-12);
M.saturation_duration = M.saturation_count*P.Ts;
M.saturation_percentage = 100*M.saturation_count/length(Sim.U);

% Disturbance and noise detection
has_disturbance = any(abs(Sim.disturbance)>0);
has_noise = any(Sim.Noise(:) ~= 0);
constant_reference = all(abs(ref-ref(1)) < 1e-10);
active = find(abs(Sim.disturbance)>0);

% Steady-state tracking error
M.tail_error_signed = NaN;
M.steady_state_error = NaN;

if constant_reference && ~has_noise
    tail_duration = 2;
    if has_disturbance
        if active(end) == length(Sim.disturbance)
            tail_duration = 5;
        end
    end

    idx = t >= t(end)-tail_duration-1e-12;
    M.tail_error_signed = mean(e(idx));
    M.steady_state_error = abs(M.tail_error_signed);

end

M.settling_time = NaN;
M.overshoot = NaN;
M.steps = struct( ...
    'time',{}, ...
    'reference',{}, ...
    'amplitude',{}, ...
    'settling_time',{}, ...
    'overshoot',{});

% Step-by-step reference tracking
if ~has_disturbance && ~has_noise

    %Reference change indices
    changes = find(abs(diff(ref)) > 1e-10)+1;
    starts = [1 changes];
    stops = [starts(2:end)-1 length(t)];
    count = 0;

    for j = 1:length(starts)
        first = starts(j);
        last = stops(j);

        if first == 1
            previous_ref = phi(1);
        else
            previous_ref = ref(first-1);
        end

        amplitude = ref(first)-previous_ref;

        if abs(amplitude) < 1e-10 % skip segments without a reference step
            continue;
        end

        idx = first:last;
        step_error = e(idx);
        step_phi = phi(idx);
        step_t = t(idx) - t(first);

        % Overshoot
        direction = sign(amplitude);
        overshoot = max(0,max(direction*(step_phi-ref(first))) / abs(amplitude)*100);

        band = 0.02*abs(amplitude); %2 band

        settling = settling_in_band(step_t, step_error, band);

        count = count+1;
        M.steps(count).time = t(first);
        M.steps(count).reference = ref(first);
        M.steps(count).amplitude = amplitude;
        M.steps(count).settling_time = settling;
        M.steps(count).overshoot = overshoot;

    end

    % Single-step metrics

    if constant_reference && count == 1
        M.settling_time = M.steps(1).settling_time;
        M.overshoot = M.steps(1).overshoot;
    end
end

% Disturbance specific
M.max_disturbance_deviation = NaN;
M.disturbance_rmse = NaN;
M.recovery_time = NaN;
M.disturbance_onset = NaN;
M.recovery_start = NaN;

if has_disturbance

    first_active = active(1);
    last_active = active(end);
    M.disturbance_onset = t(first_active);
    M.max_disturbance_deviation = max(abs(e(first_active:end)));
    M.disturbance_rmse = sqrt(mean(e(first_active:end).^2));

    % Constant disturbance:
    % Recovery measured from disturbance onset.
    if last_active == length(Sim.disturbance)
        recovery_idx = first_active;

        % Temporary disturbance:
        % Recovery measured from disturbance removal.
    else
        recovery_idx = last_active+1;
    end

    M.recovery_start = t(recovery_idx);
    recovery_t = t(recovery_idx:end) ...
        -t(recovery_idx);
    recovery_error = e(recovery_idx:end);
    M.recovery_time = settling_in_band( ...
        recovery_t,recovery_error,0.5);

end

end

function ts = settling_in_band(t,e,band)

last_outside = find(abs(e)>band,1,'last');

if isempty(last_outside)
    ts = 0;
elseif last_outside == length(t)
    ts = inf;
else
    ts = t(last_outside+1);
end

end