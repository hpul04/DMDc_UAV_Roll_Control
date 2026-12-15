function [Ahat, Bhat, info] = dmdc_iden(X, Xp, U, r)
% DMDC_IDENTIFICATION
% Full-state Dynamic Mode Decomposition with Control
% using truncated singular value decomposition.
%
% Inputs:
%   X  : Current state snapshots
%   Xp : Next state snapshots
%   U  : Applied control inputs
%   r  : SVD truncation rank
%
% Outputs:
%   Ahat : Identified state matrix
%   Bhat : Identified input matrix
%   info : Identification information

% Matrix Dimensions
n = size(X,1);
m = size(U,1);
N = size(X,2);

% Verify input dimensions
assert(size(Xp,1) == n, 'State dimensions must match.');
assert(size(X, 2) == N, 'Snapshot numbers must match.');
assert(size(U, 2) == N, 'Input and state sample numbers must match.');

assert(all(isfinite(X(:))));
assert(all(isfinite(Xp(:))));
assert(all(isfinite(U(:))));

Omega = [X; U];

% SVD
[W, S, V] = svd(Omega, "econ");
singular_values = diag(S);

tol = max(size(Omega))*eps(singular_values(1));
numerical_rank = sum(singular_values > tol);

% Select truncation rank
if nargin < 4 || isempty(r)

    r = numerical_rank;

end

assert(isscalar(r) && r == floor(r) && r >= 1 && r <= numerical_rank, 'Invalid SVD truncation rank.');

Wr = W(:,1:r);
Sr = S(1:r,1:r);
Vr = V(:,1:r);

% inverse of singular value matrix

Sr_inv = diag(1./diag(Sr));

% DMDc Operator
G = Xp*Vr*Sr_inv*Wr';

% System matrices
Ahat = G(:,1:n);
Bhat = G(:,n+1:n+m);

% Training reconstruction
Xp_hat = Ahat*X + Bhat*U;
E = Xp - Xp_hat;

% Store identification information

info.G = G;

info.singular_values = singular_values;

info.numerical_rank = numerical_rank;

info.truncation_rank = r;

info.tolerance = tol;

info.condition_number = ...
    singular_values(1)/singular_values(r);

info.retained_energy = ...
    sum(singular_values(1:r).^2) / ...
    sum(singular_values.^2);

info.residual_norm = norm(E,'fro');

info.relative_error = ...
    norm(E,'fro')/max(norm(Xp,'fro'),eps);

info.rmse = sqrt(mean(E.^2,2));

info.eigenvalues = eig(Ahat);

end