
%% Systematic LQR and PID Parameter Tuning
% Fixed-Wing UAV Roll Dynamics

parameters;

%% 1. Load validated DMDc model

load('results/dmdc_validated_model.mat','Model');

A = Model.A;
B = Model.B;

assert(Model.rank == 3);
assert(abs(Model.Ts-P.Ts) < 1e-12);

%% 2. Define common tuning scenarios

% Columns:
% Initial roll angle (deg)
% Reference roll angle (deg)
% Disturbance amplitude (rad/s^2)

Scenarios = [
     0    30    0
     5   -20    0
     0    20    0.5
];

%% 3. Baseline LQR weights

Q0 = diag([
    1/(10*pi/180)^2
    1/(60*pi/180)^2
]);

R0 = 1/(20*pi/180)^2;

%% 4. LQR search space

phi_weights = [0.5 1 2];

p_weights = [0.5 1 2];

u_weights = [0.5 1 2];

nLQR = 27;

LQR_rows = zeros(nLQR,6);

idx = 0;

best_LQR_score = inf;

fprintf('\nLQR Parameter Tuning\n');
fprintf('============================\n');

%% 5. LQR grid search

for a = phi_weights

    for b = p_weights

        for c = u_weights

            idx = idx+1;

            %% Construct candidate weights

            Q = diag([
                a*Q0(1,1)
                b*Q0(2,2)
            ]);

            R = c*R0;

            %% Design candidate controller

            [K,S,info] = lqr_design(A,B,Q,R);

            Gains.K = K;

            %% Evaluate candidate

            [score,feasible,Results] = ...
                evaluate_controller( ...
                'LQR',Gains,P,Scenarios);

            %% Store candidate results

            LQR_rows(idx,:) = [
                a b c score feasible ...
                info.spectral_radius
            ];

            LQR_Candidates(idx).Q = Q;
            LQR_Candidates(idx).R = R;
            LQR_Candidates(idx).K = K;
            LQR_Candidates(idx).Results = Results;

            %% Select best feasible candidate

            if feasible && score < best_LQR_score

                best_LQR_score = score;

                BestLQR.Q = Q;
                BestLQR.R = R;
                BestLQR.K = K;
                BestLQR.S = S;

                BestLQR.weights = [a b c];

                BestLQR.info = info;

                BestLQR.score = score;

                BestLQR.Results = Results;

            end

            fprintf(['LQR %2d/%d | ' ...
                'Weights: %.1f %.1f %.1f | ' ...
                'Score: %.8f | Feasible: %d\n'], ...
                idx,nLQR,a,b,c,score,feasible);

        end

    end

end

assert(isfinite(best_LQR_score), ...
    'No feasible LQR candidate found.');

%% 6. PID search space

alpha_values = [3.5 5 6.5];

beta_values = [10 15 22];

gamma_values = [0.1 0.5 0.9];

nPID = 27;

PID_rows = zeros(nPID,6);

idx = 0;

best_PID_score = inf;

fprintf('\nPID Parameter Tuning\n');
fprintf('============================\n');

%% 7. PID grid search

for alpha = alpha_values

    for beta = beta_values

        for gamma = gamma_values

            idx = idx+1;

            %% Desired continuous-time poles

            poles = [-alpha -beta -gamma];

            coeff = poly(poles);

            %% Calculate PID gains

            Gains.Kp = coeff(3)/P.ba;

            Gains.Ki = coeff(4)/P.ba;

            Gains.Kd = ...
                (coeff(2)+P.ap)/P.ba;

            %% Check discrete-time stability

            K_PD = [Gains.Kp Gains.Kd];

            Acl_PID = [
                A-B*K_PD, B*Gains.Ki
                -P.Ts, 0, 1
            ];

            discrete_poles = eig(Acl_PID);

            rho = max(abs(discrete_poles));

            %% Reject unstable candidates

            if rho >= 1 || Gains.Kd < 0

                PID_rows(idx,:) = [
                    alpha beta gamma inf 0 rho
                ];

                continue;

            end

            %% Evaluate candidate controller

            [score,feasible,Results] = ...
                evaluate_controller( ...
                'PID',Gains,P,Scenarios);

            %% Store candidate results

            PID_rows(idx,:) = [
                alpha beta gamma ...
                score feasible rho
            ];

            PID_Candidates(idx).poles = poles;
            PID_Candidates(idx).Gains = Gains;
            PID_Candidates(idx).Results = Results;

            %% Select best feasible candidate

            if feasible && score < best_PID_score

                best_PID_score = score;

                BestPID.Gains = Gains;

                BestPID.poles = poles;

                BestPID.discrete_poles = ...
                    discrete_poles;

                BestPID.spectral_radius = rho;

                BestPID.score = score;

                BestPID.Results = Results;

            end

            fprintf(['PID %2d/%d | ' ...
                'Poles: %.1f %.1f %.1f | ' ...
                'Score: %.8f | Feasible: %d\n'], ...
                idx,nPID,poles,score,feasible);

        end

    end

end

assert(isfinite(best_PID_score), ...
    'No feasible PID candidate found.');

%% 8. Construct result tables

LQR_Table = array2table(LQR_rows, ...
    'VariableNames',{
    'Alpha_phi'
    'Alpha_p'
    'Alpha_u'
    'Score'
    'Feasible'
    'Spectral_radius'
    });

PID_Table = array2table(PID_rows, ...
    'VariableNames',{
    'Alpha'
    'Beta'
    'Gamma'
    'Score'
    'Feasible'
    'Spectral_radius'
    });

LQR_Table = sortrows(LQR_Table,'Score');

PID_Table = sortrows(PID_Table,'Score');

%% 9. Display feasible candidates

disp('Feasible LQR Candidates:');

disp(LQR_Table(LQR_Table.Feasible == 1,:));

disp('Feasible PID Candidates:');

disp(PID_Table(PID_Table.Feasible == 1,:));

%% 10. Display selected LQR design

fprintf('\nSelected LQR Controller\n');
fprintf('============================\n');

disp('Weight multipliers:');
disp(BestLQR.weights);

disp('Selected Q:');
disp(BestLQR.Q);

disp('Selected R:');
disp(BestLQR.R);

disp('Selected K:');
disp(BestLQR.K);

fprintf('Best score: %.8f\n', ...
    BestLQR.score);

%% 11. Display selected PID design

fprintf('\nSelected PID Controller\n');
fprintf('============================\n');

disp('Selected continuous-time poles:');
disp(BestPID.poles);

disp('Actual discrete-time poles:');
disp(BestPID.discrete_poles);

disp('Selected PID gains:');
disp(BestPID.Gains);

fprintf('Best score: %.8f\n', ...
    BestPID.score);

%% 12. Save tuning results

Tuned.LQR = BestLQR;

Tuned.PID = BestPID;

Tuned.Scenarios = Scenarios;

Tuned.objective_weights = [0.8 0.2];

save('results/controller_tuning.mat', ...
    'Tuned','LQR_Table','PID_Table', ...
    'LQR_Candidates','PID_Candidates');

writetable(LQR_Table, ...
    'results/lqr_tuning_results.csv');

writetable(PID_Table, ...
    'results/pid_tuning_results.csv');

%% 13. Plot candidate scores

figure('Name','Controller Parameter Tuning', ...
    'Color','w');

subplot(2,1,1);

hold on;

valid = LQR_rows(:,5) == 1;

scatter(find(valid),LQR_rows(valid,4), ...
    50,'b','filled');

scatter(find(~valid),LQR_rows(~valid,4), ...
    50,'r','x');

yline(BestLQR.score,'k--');

xlabel('Candidate Index');
ylabel('Objective Score');

title('LQR Q-R Grid Search');

legend('Feasible','Infeasible','Best score');

grid on;

subplot(2,1,2);

hold on;

valid = PID_rows(:,5) == 1;

scatter(find(valid),PID_rows(valid,4), ...
    50,'b','filled');

invalid = ~valid & isfinite(PID_rows(:,4));

scatter(find(invalid),PID_rows(invalid,4), ...
    50,'r','x');

yline(BestPID.score,'k--');

xlabel('Candidate Index');
ylabel('Objective Score');

title('PID Pole Grid Search');

legend('Feasible','Infeasible','Best score');

grid on;

%% 14. Plot selected controller responses

figure('Name','Selected Controller Responses', ...
    'Color','w');

for j = 1:size(Scenarios,1)

    L = BestLQR.Results(j).Sim;

    C = BestPID.Results(j).Sim;

    subplot(3,2,2*j-1);

    plot(L.t,L.reference*180/pi, ...
        'k--','LineWidth',1.2);

    hold on;

    plot(L.t,L.X(1,:)*180/pi, ...
        'b','LineWidth',1.8);

    plot(C.t,C.X(1,:)*180/pi, ...
        'r','LineWidth',1.5);

    title(sprintf('Scenario %d - Tracking',j));

    xlabel('Time (s)');
    ylabel('Roll angle (deg)');

    legend('Reference','LQR','PID');

    grid on;

    subplot(3,2,2*j);

    stairs(L.t,[L.U L.U(end)]*180/pi, ...
        'b','LineWidth',1.8);

    hold on;

    stairs(C.t,[C.U C.U(end)]*180/pi, ...
        'r','LineWidth',1.5);

    yline(P.delta_a_max*180/pi,'k--');

    yline(-P.delta_a_max*180/pi,'k--');

    title(sprintf('Scenario %d - Input',j));

    xlabel('Time (s)');
    ylabel('Aileron (deg)');

    legend('LQR','PID','Limits');

    grid on;

end

sgtitle('Selected LQR and PID Controllers');

disp('Controller parameter tuning completed.');
