function V = validate_model(Ahat, Bhat, D)

% VALIDATE_MODEL
% Evaluate an identified DMDc model using one-step
% and long-term free-run predictions.
%
% Inputs:
%   Ahat : Identified state matrix
%   Bhat : Identified input matrix
%   D    : Dataset structure
%
% Output:
%   V    : Model validation results


% system size
n = size(Ahat, 1);

%errors
E_one_all = zeros(n, D.nSamples);
E_free_all = zeros(n, D.nSamples);

offset = 0;

for j = 1:D.nTraj
    tr = D.traj(j);

    X_true = tr.X;
    U = tr.U;
    t = tr.t;

    N = size(U,2);

    % One Step Prediction

    X_one = Ahat*X_true(:, 1:end-1) + Bhat * U;

    % Free Run Prediction

    X_free = zeros(n, N+1);
    X_free(:,1) = X_true(:,1);

    for k = 1:N
        X_free(:, k+1) = Ahat*X_free(:,k) + Bhat*U(:,k);
    end

    
    E_one = X_true(:, 2:end) - X_one;
    E_free = X_true(:, 2:end) - X_free(:, 2:end);

    V.traj(j).t = t;
    V.traj(j).X_true = X_true;
    V.traj(j).X_one = X_one;
    V.traj(j).X_free = X_free;
    V.traj(j).U = U;
    V.traj(j).E_one = E_one;
    V.traj(j).E_free = E_free;idx = offset + (1:N);

    E_one_all(:,idx) = E_one;
    E_free_all(:,idx) = E_free;

    offset = offset + N;
    V.traj(j).rmse_one = sqrt(mean(E_one.^2,2));
    V.traj(j).rmse_free = sqrt(mean(E_free.^2,2));
end

assert(offset == D.nSamples, 'Validation sample count mismatch.');

% Overall RMSE
V.rmse_one = sqrt(mean(E_one_all.^2,2));
V.rmse_free = sqrt(mean(E_free_all.^2,2));

% Absolute Error
V.max_error_one = max(abs(E_one_all),[],2);
V.max_error_free = max(abs(E_free_all),[],2);

V.E_one = E_one_all;
V.E_free = E_free_all;
V.nSamples = D.nSamples;
V.nTraj = D.nTraj;
V.dataset_type = D.type;

end