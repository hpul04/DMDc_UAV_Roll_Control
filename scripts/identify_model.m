%% DMDc System Identification
% Fixed-Wing UAV Roll Dynamics

clear;
clc;
close all;

% load generated data
load('data/uav_roll_datasets.mat', 'Data');

X = Data.train.X;
Xp = Data.train.Xp;
U = Data.train.U;

r = 3; % SVD truncation rank

[Ahat, Bhat, info] = dmdc_iden(X,Xp,U,r);

% Display model

fprintf('DMDc Identification Results\n');

format long g;

disp('Identified A matrix:');
disp(Ahat);

disp('Identified B matrix:');
disp(Bhat);

fprintf('Numerical rank: %d\n', ...
    info.numerical_rank);

fprintf('Truncation rank: %d\n', ...
    info.truncation_rank);

fprintf('Retained energy: %.4f %%\n', ...
    100*info.retained_energy);

fprintf('Condition number: %.6f\n', ...
    info.condition_number);

fprintf('Relative training error: %.6e\n', ...
    info.relative_error);

fprintf('Roll angle training RMSE: %.6e deg\n', ...
    info.rmse(1)*180/pi);

fprintf('Roll rate training RMSE: %.6e deg/s\n', ...
    info.rmse(2)*180/pi);

disp('Identified eigenvalues:');
disp(info.eigenvalues);

% Verify identified dimensions

assert(isequal(size(Ahat),[2 2]));

assert(isequal(size(Bhat),[2 1]));

assert(all(isfinite(Ahat(:))));

assert(all(isfinite(Bhat(:))));

%% 7. Store candidate model

Model.A = Ahat;
Model.B = Bhat;

Model.Ts = Data.Ts;

Model.info = info;

Model.method = 'DMDc';

% Save identified model

if ~exist('results','dir')

    mkdir('results');

end

save('results/dmdc_model.mat','Model');

disp('DMDc identification completed.');