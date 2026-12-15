%% DMDc Model Validation and Rank Selection

clear;
clc;
close all;

load('data/uav_roll_datasets.mat', 'Data');

X = Data.train.X;
Xp = Data.train.Xp;
U = Data.train.U;

ranks = [1 2 3];
nModels = length(ranks);

state_scale = sqrt(mean(X.^2, 2));
state_scale = max(state_scale,eps);

% Validation Scores
scores = inf(1, nModels);

% Train and validate candidate models
fprintf('DMDc Rank Comparison\n');

for i = 1:nModels

    r = ranks(i);

    %train candidate model
    [Ahat, Bhat, info] = dmdc_iden(X, Xp, U, r);

    %validate candidate model
    V = validate_model(Ahat,Bhat,Data.validation);

    % Normalized Free-run score
    normalized_rmse = V.rmse_free ./ state_scale;

    score = sqrt(mean(normalized_rmse.^2));

    if ~isfinite(score)
        score = inf;
    end

    scores(i) = score;

    Candidates(i).rank = r;
    Candidates(i).A = Ahat;
    Candidates(i).B = Bhat;
    Candidates(i).info = info;
    Candidates(i).validation = V;
    Candidates(i).score = score;

    fprintf('\nTruncation rank: %d\n',r);

    fprintf('Retained energy: %.4f %%\n', ...
        100*info.retained_energy);

    fprintf('One-step phi RMSE: %.6e deg\n', ...
        V.rmse_one(1)*180/pi);

    fprintf('One-step p RMSE: %.6e deg/s\n', ...
        V.rmse_one(2)*180/pi);

    fprintf('Free-run phi RMSE: %.6e deg\n', ...
        V.rmse_free(1)*180/pi);

    fprintf('Free-run p RMSE: %.6e deg/s\n', ...
        V.rmse_free(2)*180/pi);

    fprintf('Normalized score: %.6e\n', ...
        score);

end

% Select best model

[best_score, best_idx] = min(scores);

assert(isfinite(best_score), ...
    'No valid candidate model found.');

best_rank = ranks(best_idx);
BestModel = Candidates(best_idx);

fprintf('\nModel Selection Results\n');
fprintf('Selected rank: %d\n',best_rank);
fprintf('Best validation score: %.6e\n', ...
    best_score);
disp('Selected A matrix:');
disp(BestModel.A);
disp('Selected B matrix:');
disp(BestModel.B);

% Final evaluation on unseen test data

Test = validate_model(BestModel.A,BestModel.B,Data.test);

fprintf('\nIndependent Test Results\n');
fprintf('One-step phi RMSE: %.6e deg\n', ...
    Test.rmse_one(1)*180/pi);
fprintf('One-step p RMSE: %.6e deg/s\n', ...
    Test.rmse_one(2)*180/pi);
fprintf('Free-run phi RMSE: %.6e deg\n', ...
    Test.rmse_free(1)*180/pi);
fprintf('Free-run p RMSE: %.6e deg/s\n', ...
    Test.rmse_free(2)*180/pi);
fprintf('Maximum free-run phi error: %.6e deg\n', ...
    Test.max_error_free(1)*180/pi);
fprintf('Maximum free-run p error: %.6e deg/s\n', ...
    Test.max_error_free(2)*180/pi);

% Store selected and validated model

Model.A = BestModel.A;
Model.B = BestModel.B;
Model.Ts = Data.Ts;
Model.rank = best_rank;
Model.info = BestModel.info;
Model.method = 'DMDc';
Model.validation = BestModel.validation;
Model.test = Test;
Model.selection_score = best_score;
Model.state_scale = state_scale;

% Save results

if ~exist('results','dir')
    mkdir('results');
end

save('results/dmdc_validated_model.mat', ...
     'Model','Candidates','scores','ranks');

disp('Model validation completed.');

%% Plot rank comparison

figure('Name','DMDc Rank Comparison', ...
       'Color','w');

semilogy(ranks,max(scores,eps),'bo-', ...
    'LineWidth',1.8,'MarkerSize',8);

xlabel('SVD Truncation Rank');

ylabel('Normalized Free-Run RMSE');

title('Validation-Based Rank Selection');

xticks(ranks);

grid on;

%% Plot independent test trajectories

state_names = {'Roll Angle','Roll Rate'};
state_units = {'deg','deg/s'};

for j = 1:Test.nTraj

    tr = Test.traj(j);

    figure('Name', ...
        sprintf('Test Trajectory %d',j), ...
        'Color','w');

    for s = 1:2

        subplot(2,2,2*s-1);

        plot(tr.t,tr.X_true(s,:)*180/pi, ...
            'k-','LineWidth',2);

        hold on;

        plot(tr.t(2:end), ...
            tr.X_one(s,:)*180/pi, ...
            'b--','LineWidth',1.2);

        plot(tr.t, ...
            tr.X_free(s,:)*180/pi, ...
            'r:','LineWidth',1.5);

        xlabel('Time (s)');

        ylabel(sprintf('%s (%s)', ...
            state_names{s},state_units{s}));

        title([state_names{s} ' Prediction']);

        legend('True','One-step','Free-run', ...
            'Location','best');

        grid on;

        subplot(2,2,2*s);

        plot(tr.t(2:end), ...
            tr.E_one(s,:)*180/pi, ...
            'b-','LineWidth',1.2);

        hold on;

        plot(tr.t(2:end), ...
            tr.E_free(s,:)*180/pi, ...
            'r--','LineWidth',1.2);

        xlabel('Time (s)');

        ylabel(sprintf('Error (%s)', ...
            state_units{s}));

        title([state_names{s} ' Error']);

        legend('One-step','Free-run', ...
            'Location','best');

        grid on;

    end

    sgtitle(sprintf( ...
        'Independent Test Trajectory %d',j));

end