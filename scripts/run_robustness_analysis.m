%% Robustness Analysis
% DMDc-Based LQR vs PID

parameters;

load('results/lqr_controller.mat', 'Controller');
load('results/pid_controller.mat', 'Gains');

Gains_LQR.K = Controller.K;

Gains_PID.Kp = Gains.Kp;
Gains_PID.Ki = Gains.Ki;
Gains_PID.Kd = Gains.Kd;

P0 = P;

assert(abs(Controller.Ts-P0.Ts) < 1e-12);

% Verify saved gains match the tuning results
if isfile('results/controller_tuning.mat')
    load('results/controller_tuning.mat', 'Tuned');
    assert(norm(Gains_LQR.K-Tuned.LQR.K) < 1e-9);
    assert(abs(Gains_PID.Kp-Tuned.PID.Gains.Kp) < 1e-9);
    assert(abs(Gains_PID.Ki-Tuned.PID.Gains.Ki) < 1e-9);
    assert(abs(Gains_PID.Kd-Tuned.PID.Gains.Kd) < 1e-9);
end

disp('Fixed LQR gain:');
disp(Gains_LQR.K);
disp('Fixed PID gains:');
disp(Gains_PID);

% S0 - Nominal test

Base = make_case('S0',12,-5,25,P0);
Cases = Base;

% S1 - Roll damping uncertainty

variations = [-0.2 0.2];

for i = 1:2

    C = Base;
    C.ID = sprintf('S1.%d',i);
    C.ap_scale = 1+variations(i);
    Cases(end+1) = C;

end

% S2 - Control effectiveness uncertainty

for i = 1:2

    C = Base;
    C.ID = sprintf('S2.%d',i);
    C.ba_scale = 1+variations(i);
    Cases(end+1) = C;

end

% S3 - Combined uncertainty

count = 0;

for i = 1:2

    for j = 1:2
        count = count+1;
        C = Base;
        C.ID = sprintf('S3.%d',count);
        C.ap_scale = 1+variations(i);
        C.ba_scale = 1+variations(j);
        Cases(end+1) = C;
    end
end

% S4 - Constant disturbance

C = make_case('S4',60,-5,25,P0);
tu = C.t(1:end-1);
C.d(tu >= 5-1e-12) = 1.5;
Cases(end+1) = C;

% S5 - Temporary disturbance

C = make_case('S5',12,-5,25,P0);
tu = C.t(1:end-1);
C.d(tu >= 4-1e-12 & tu < 4.5-1e-12) = -3;
Cases(end+1) = C;

% S6 - Measurement noise Monte Carlo tests

nMC = 20;
sigma_phi = 0.3*pi/180;
sigma_p = 1.5*pi/180;
rng_state = rng;

for j = 1:nMC

    C = Base;
    C.ID = sprintf('S6.%02d',j);
    C.seed = 1000+j;
    rng(C.seed,'twister');
    C.Noise(1,:) = ...
        sigma_phi*randn(1,length(C.t));
    C.Noise(2,:) = ...
        sigma_p*randn(1,length(C.t));
    Cases(end+1) = C;
end

rng(rng_state);

% S7 - Multiple-step reference

C = make_case('S7',16,0,0,P0);
ref_deg = zeros(size(C.t));
ref_deg(C.t >= 2 & C.t < 5) = 20;
ref_deg(C.t >= 5 & C.t < 9) = -25;
ref_deg(C.t >= 9 & C.t < 13) = 15;
ref_deg(C.t >= 13) = 0;
C.reference = ref_deg*pi/180;
Cases(end+1) = C;

% Verify scenario count

nCases = length(Cases);
assert(nCases == 32);
fprintf('\nNumber of scenarios: %d\n',nCases);
fprintf('Total simulations: %d\n',2*nCases);


%% 11. Initialize result tables

CaseID = strings(2*nCases,1);

Method = strings(2*nCases,1);

Rows = zeros(2*nCases,17);

row = 0;

%% 12. Run all robustness simulations

for j = 1:nCases

    C = Cases(j);

    %% Construct actual physical plant

    Pplant = P0;

    Pplant.ap = P0.ap*C.ap_scale;

    Pplant.ba = P0.ba*C.ba_scale;

    % Keep state-space matrices consistent

    Pplant.Ac = [
        0 1
        0 Pplant.ap
    ];

    Pplant.Bc = [
        0
        Pplant.ba
    ];

    %% Simulate LQR

    SimLQR = simulate_closed_loop( ...
        'LQR',Gains_LQR,Pplant, ...
        C.t,C.reference,C.x0,C.d,C.Noise);

    %% Simulate PID

    SimPID = simulate_closed_loop( ...
        'PID',Gains_PID,Pplant, ...
        C.t,C.reference,C.x0,C.d,C.Noise);

    %% Calculate performance metrics

    ML = robustness_metrics(SimLQR,P0);

    MP = robustness_metrics(SimPID,P0);

    %% Store full simulation results

    Results(j).ID = C.ID;

    Results(j).Case = C;

    Results(j).LQR.Sim = SimLQR;

    Results(j).LQR.Metrics = ML;

    Results(j).PID.Sim = SimPID;

    Results(j).PID.Metrics = MP;

    %% Construct summary table rows

    controller_names = {'LQR','PID'};

    metrics = [ML MP];

    for c = 1:2

        row = row+1;

        M = metrics(c);

        CaseID(row) = string(C.ID);

        Method(row) = ...
            string(controller_names{c});

        Rows(row,:) = [
            M.rmse
            M.settling_time
            M.overshoot
            M.final_error
            M.steady_state_error
            M.control_effort
            M.rms_input
            M.max_input
            M.max_roll
            M.saturation_percentage
            M.roll_violations
            M.input_violations
            M.input_variation
            M.max_disturbance_deviation
            M.recovery_time
            M.disturbance_rmse
            M.saturation_duration
        ]';

    end

    %% Display progress

    fprintf(['Case %2d/%d | %s | ' ...
        'LQR RMSE: %.4f | PID RMSE: %.4f\n'], ...
        j,nCases,C.ID,ML.rmse,MP.rmse);

end

assert(row == 2*nCases);

%% 13. Create overall results table

MetricTable = array2table(Rows, ...
    'VariableNames',{
        'RMSE_deg'
        'Settling_s'
        'Overshoot_pct'
        'FinalError_deg'
        'SteadyError_deg'
        'Effort_rad2s'
        'RMSInput_deg'
        'MaxInput_deg'
        'MaxRoll_deg'
        'Saturation_pct'
        'RollViolations'
        'InputViolations'
        'InputTV_deg'
        'DisturbanceDeviation_deg'
        'Recovery_s'
        'DisturbanceRMSE_deg'
        'Saturation_s'
    });

Summary = [table(CaseID,Method),MetricTable];

%% 14. Display nominal and uncertainty results

parametric_idx = 1:18;

disp(' ');
disp('Nominal and Parameter Uncertainty Results');

disp(Summary(parametric_idx,{
    'CaseID'
    'Method'
    'RMSE_deg'
    'Settling_s'
    'Overshoot_pct'
    'SteadyError_deg'
    'Effort_rad2s'
    'RollViolations'
    'InputViolations'
}));

%% 15. Display disturbance rejection results

dist_idx = Summary.CaseID == "S4" | ...
           Summary.CaseID == "S5";

disp(' ');
disp('Disturbance Rejection Results');

disp(Summary(dist_idx,{
    'CaseID'
    'Method'
    'DisturbanceDeviation_deg'
    'DisturbanceRMSE_deg'
    'SteadyError_deg'
    'Recovery_s'
    'Effort_rad2s'
    'RollViolations'
    'InputViolations'
}));


%% 16. Monte Carlo analysis

noise_idx = startsWith(Summary.CaseID,"S6.");

NoiseRows = zeros(2,8);

NoiseMethod = ["LQR";"PID"];

for c = 1:2

    idx = noise_idx & ...
        Summary.Method == NoiseMethod(c);

    T = Summary(idx,:);

    assert(height(T) == nMC);

    NoiseRows(c,:) = [
        mean(T.RMSE_deg)
        std(T.RMSE_deg)
        max(T.RMSE_deg)
        mean(T.Effort_rad2s)
        mean(T.RMSInput_deg)
        mean(T.InputTV_deg)
        sum(T.RollViolations)
        sum(T.InputViolations)
    ]';

end

NoiseTable = array2table(NoiseRows, ...
    'VariableNames',{
        'MeanRMSE_deg'
        'StdRMSE_deg'
        'WorstRMSE_deg'
        'MeanEffort_rad2s'
        'MeanRMSInput_deg'
        'MeanInputTV_deg'
        'TotalRollViolations'
        'TotalInputViolations'
    });

NoiseSummary = [
    table(NoiseMethod,'VariableNames',{'Method'}), ...
    NoiseTable
];

disp(' ');
disp('Monte Carlo Measurement Noise Results');

disp(NoiseSummary);

%% 17. Multiple-step reference analysis

j = find(strcmp({Results.ID},'S7'),1);

L = Results(j).LQR.Metrics;

C = Results(j).PID.Metrics;

assert(length(L.steps) == 4);

assert(length(C.steps) == 4);

StepRows = zeros(8,5);

StepMethod = strings(8,1);

row = 0;

for c = 1:2

    if c == 1

        M = L;

        name = "LQR";

    else

        M = C;

        name = "PID";

    end

    for j = 1:length(M.steps)

        row = row+1;

        S = M.steps(j);

        StepMethod(row) = name;

        StepRows(row,:) = [
            S.time
            S.reference
            S.amplitude
            S.settling_time
            S.overshoot
        ]';

    end

end

StepTable = array2table(StepRows, ...
    'VariableNames',{
        'StepTime_s'
        'Reference_deg'
        'Amplitude_deg'
        'Settling_s'
        'Overshoot_pct'
    });

StepSummary = [
    table(StepMethod,'VariableNames',{'Method'}), ...
    StepTable
];

disp(' ');
disp('Multiple-Step Reference Results');

disp(StepSummary);

%% 18. Overall constraint verification

fprintf('\nTotal sampled roll violations: %d\n', ...
    sum(Summary.RollViolations));

fprintf('Total applied input violations: %d\n', ...
    sum(Summary.InputViolations));

%% 19. Save robustness results

save('results/robustness_results.mat', ...
    'Results','Cases','Summary', ...
    'NoiseSummary','StepSummary', ...
    'Gains_LQR','Gains_PID','P0');

writetable(Summary, ...
    'results/robustness_summary.csv');

writetable(NoiseSummary, ...
    'results/noise_monte_carlo_summary.csv');

writetable(StepSummary, ...
    'results/multiple_step_summary.csv');

disp('Robustness results saved.');


%% 20. Parameter uncertainty response plots

figure('Name','Parameter Uncertainty', ...
    'Color','w');

for j = 1:9

    L = Results(j).LQR.Sim;

    C = Results(j).PID.Sim;

    subplot(3,3,j);

    plot(L.t,L.reference*180/pi, ...
        'k--','LineWidth',1.2);

    hold on;

    plot(L.t,L.X(1,:)*180/pi, ...
        'b','LineWidth',1.5);

    plot(C.t,C.X(1,:)*180/pi, ...
        'r','LineWidth',1.5);

    title(sprintf('%s: a_p x%.1f, b_a x%.1f', ...
        Results(j).ID, ...
        Cases(j).ap_scale, ...
        Cases(j).ba_scale));

    xlabel('Time (s)');

    ylabel('Roll Angle (deg)');

    xlim([0 3]);

    grid on;

    if j == 1

        legend('Reference','LQR','PID');

    end

end

sgtitle('Parameter Uncertainty Analysis');

%% 21. Disturbance rejection plots

figure('Name','Disturbance Rejection', ...
    'Color','w');

disturbance_cases = {'S4','S5'};

for j = 1:2

    idx = find(strcmp( ...
        {Results.ID},disturbance_cases{j}),1);

    L = Results(idx).LQR.Sim;

    C = Results(idx).PID.Sim;

    %% Tracking error

    subplot(3,2,j);

    eL = (L.reference-L.X(1,:))*180/pi;

    eP = (C.reference-C.X(1,:))*180/pi;

    plot(L.t,eL,'b','LineWidth',1.5);

    hold on;

    plot(C.t,eP,'r','LineWidth',1.5);

    yline(0.5,'k--');

    yline(-0.5,'k--');

    if j == 1

        title('Constant Disturbance');

        xlim([4 60]);

    else

        title('Temporary Disturbance');

        xlim([3 12]);

    end

    ylabel('Tracking Error (deg)');

    legend('LQR','PID','+0.5 deg','-0.5 deg');

    grid on;

    %% Applied control input

    subplot(3,2,j+2);

    stairs(L.t,[L.U L.U(end)]*180/pi, ...
        'b','LineWidth',1.5);

    hold on;

    stairs(C.t,[C.U C.U(end)]*180/pi, ...
        'r','LineWidth',1.5);

    ylabel('Aileron (deg)');

    if j == 1

        xlim([4 60]);

    else

        xlim([3 12]);

    end

    grid on;

    %% External disturbance

    subplot(3,2,j+4);

    stairs(L.t, ...
        [L.disturbance L.disturbance(end)], ...
        'k','LineWidth',1.5);

    xlabel('Time (s)');

    ylabel('d (rad/s^2)');

    if j == 1

        xlim([4 60]);

    else

        xlim([3 12]);

    end

    grid on;

end

sgtitle('External Disturbance Rejection');

%% 22. Measurement noise Monte Carlo plots

figure('Name','Monte Carlo Noise Analysis', ...
    'Color','w');

idxL = noise_idx & Summary.Method == "LQR";

idxP = noise_idx & Summary.Method == "PID";

%% RMSE for each realization

subplot(2,2,1);

plot(1:nMC,Summary.RMSE_deg(idxL), ...
    'bo-','LineWidth',1.3);

hold on;

plot(1:nMC,Summary.RMSE_deg(idxP), ...
    'rs-','LineWidth',1.3);

xlabel('Monte Carlo Trial');

ylabel('RMSE (deg)');

title('Tracking RMSE');

legend('LQR','PID');

grid on;

%% Mean and standard deviation

subplot(2,2,2);

bar(1:2,NoiseSummary.MeanRMSE_deg);

hold on;

errorbar(1:2, ...
    NoiseSummary.MeanRMSE_deg, ...
    NoiseSummary.StdRMSE_deg, ...
    'k.','LineWidth',1.5);

xticks(1:2);

xticklabels({'LQR','PID'});

ylabel('RMSE (deg)');

title('Mean RMSE +/- Standard Deviation');

grid on;

%% Control effort

subplot(2,2,3);

plot(1:nMC,Summary.Effort_rad2s(idxL), ...
    'bo-','LineWidth',1.3);

hold on;

plot(1:nMC,Summary.Effort_rad2s(idxP), ...
    'rs-','LineWidth',1.3);

xlabel('Monte Carlo Trial');

ylabel('Control Effort (rad^2 s)');

title('Control Effort');

grid on;

%% Control input variation

subplot(2,2,4);

bar(1:2,NoiseSummary.MeanInputTV_deg);

xticks(1:2);

xticklabels({'LQR','PID'});

ylabel('Total Variation (deg)');

title('Mean Control Input Variation');

grid on;

sgtitle('Measurement Noise Robustness');

%% 23. Multiple-step reference plots

idx = find(strcmp({Results.ID},'S7'),1);

L = Results(idx).LQR.Sim;

C = Results(idx).PID.Sim;

figure('Name','Multiple-Step Tracking', ...
    'Color','w');

%% Roll angle

subplot(4,1,1);

stairs(L.t,L.reference*180/pi, ...
    'k--','LineWidth',1.5);

hold on;

plot(L.t,L.X(1,:)*180/pi, ...
    'b','LineWidth',1.5);

plot(C.t,C.X(1,:)*180/pi, ...
    'r','LineWidth',1.5);

ylabel('Roll Angle (deg)');

title('Multiple-Step Reference Tracking');

legend('Reference','LQR','PID');

grid on;

%% Roll rate

subplot(4,1,2);

plot(L.t,L.X(2,:)*180/pi, ...
    'b','LineWidth',1.5);

hold on;

plot(C.t,C.X(2,:)*180/pi, ...
    'r','LineWidth',1.5);

ylabel('Roll Rate (deg/s)');

title('Roll Rate Response');

grid on;

%% Applied input

subplot(4,1,3);

stairs(L.t,[L.U L.U(end)]*180/pi, ...
    'b','LineWidth',1.5);

hold on;

stairs(C.t,[C.U C.U(end)]*180/pi, ...
    'r','LineWidth',1.5);

yline(P0.delta_a_max*180/pi,'k--');

yline(-P0.delta_a_max*180/pi,'k--');

ylabel('Aileron (deg)');

title('Applied Control Input');

grid on;

%% Tracking error

subplot(4,1,4);

plot(L.t,(L.reference-L.X(1,:))*180/pi, ...
    'b','LineWidth',1.5);

hold on;

plot(C.t,(C.reference-C.X(1,:))*180/pi, ...
    'r','LineWidth',1.5);

xlabel('Time (s)');

ylabel('Tracking Error (deg)');

title('Tracking Error');

grid on;

sgtitle('Time-Varying Reference Tracking');

disp(' ');
disp('Robustness analysis completed.');


%% Local function: construct a simulation case

function C = make_case(ID,T_end,phi0,phi_ref,P)

N = round(T_end/P.Ts);

t = (0:N)*P.Ts;

C.ID = ID;

C.t = t;

C.x0 = [phi0*pi/180;0];

C.reference = ...
    phi_ref*pi/180*ones(1,N+1);

C.ap_scale = 1;

C.ba_scale = 1;

C.d = zeros(1,N);

C.Noise = zeros(2,N+1);

C.seed = NaN;

end
