function [score, feasible, Results] = ...
    evaluate_controller(type, Gains, P, Scenarios)
% EVALUATE_CONTROLLER
% Evaluate a controller on common tuning scenarios.

%% 1. Simulation settings

T_end = 8;
N = round(T_end/P.Ts);
t = (0:N)*P.Ts;
nScenarios = size(Scenarios,1);
scores = zeros(1,nScenarios);
feasible = true;

%% 2. Evaluate all scenarios
for j = 1:nScenarios

    % Scenario definition
    phi0 = Scenarios(j,1)*pi/180;
    phi_ref = Scenarios(j,2)*pi/180;
    d_amplitude = Scenarios(j,3);

    %% Initialize simulation
    X = zeros(2,N+1);
    X(:,1) = [phi0;0];
    U_applied = zeros(1,N);
    U_command = zeros(1,N);
    z = 0;

    %% Closed-loop simulation

    for k = 1:N

        switch type

            case 'LQR'

                x_ref = [phi_ref;0];

                e = X(:,k)-x_ref;

                U_command(k) = -Gains.K*e;

                U_applied(k) = ...
                    max(-P.delta_a_max, ...
                    min(P.delta_a_max,U_command(k)));

            case 'PID'

                [U_applied(k),U_command(k),z] = ...
                    pid_controller(X(:,k), ...
                    phi_ref,z,Gains,P);

            otherwise

                error('Unknown controller type.');

        end

        %% External disturbance

        if t(k) >= 2

            d = d_amplitude;

        else

            d = 0;

        end

        %% Physical plant simulation

        X(:,k+1) = rk4_step( ...
            X(:,k),U_applied(k),P,d);

    end

    %% Store simulation data

    Sim.t = t;

    Sim.X = X;

    Sim.U = U_applied;

    Sim.U_command = U_command;

    Sim.reference = phi_ref*ones(size(t));

    %% Calculate performance metrics

    M = tracking_metrics(Sim,P);

    %% Normalize performance metrics

    step_deg = abs(phi_ref-phi0)*180/pi;

    Je = M.rmse/step_deg;

    Ju = M.rms_input/(P.delta_a_max*180/pi);

    %% Common objective function

    scores(j) = 0.8*Je + 0.2*Ju;

    %% Check feasibility

    valid = ...
        isfinite(scores(j)) && ...
        M.overshoot < 5 && ...
        M.final_error < 0.5 && ...
        M.roll_violations == 0 && ...
        M.input_violations == 0;

    % Settling time requirement for nominal scenarios

    if d_amplitude == 0

        valid = valid && M.settling_time < 2;

    end

    feasible = feasible && valid;

    %% Store scenario results

    Results(j).Sim = Sim;

    Results(j).Metrics = M;

    Results(j).Je = Je;

    Results(j).Ju = Ju;

    Results(j).score = scores(j);

    Results(j).feasible = valid;

end

%% 3. Overall objective function
score = mean(scores);
end
