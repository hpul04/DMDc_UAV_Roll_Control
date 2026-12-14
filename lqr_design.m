function [K, S, info] = lqr_design(A, B, Q, R)
% LQR_DESIGN
% Discrete-time LQR design using an iterative
% solution of the algebraic Riccati equation.
%
% Inputs:
%   A : Discrete-time state matrix
%   B : Discrete-time input matrix
%   Q : State error weighting matrix
%   R : Control input weighting matrix
%
% Outputs:
%   K    : State feedback gain
%   S    : Riccati solution
%   info : Controller design information

% Dimensions
n = size(A,1);
m = size(B,2);

assert(isequal(size(A), [n,n]));
assert(size(B,1) == n);
assert(isequal(size(Q), [n,n]));
assert(isequal(size(R), [m,m]));

assert(norm(Q-Q', 'fro') < 1e-10);
assert(norm(R-R', 'fro') < 1e-10);
assert(all(eig(Q) > 0), 'Q must be positive definite.');
assert(all(eig(R) > 0), 'R must be positive definite.');

% Controllability Matrix
Co = zeros(n, n*m);

for i = 1:n
    idx = (i-1)*m + (1:m);
    Co(:,idx) = A^(i-1)*B;
end

controllability_rank = rank(Co);

assert(controllability_rank == n, 'System is not fully controllable.');

% Ricatti Eq
S = Q;
tol = 1e-12;
max_iter = 10000;
converged = false;
error_history = zeros(1, max_iter);

for i = 1:max_iter
    
    H = R + B'*S*B;
    K_iter = H \ (B'*S*A);

    %update
    S_new = Q + A'*S*A - A'*S*B*K_iter;

    %numerical symmetry
    S_new = (S_new + S_new') / 2;

    % relative converge error
    error = norm(S_new-S, 'fro') / ...
        max(1, norm(S_new, 'fro'));
    error_history(1) = error;

    %update matrix
    S = S_new;

    % converge?
    if error <= tol
        converged = true;
        break;
    end
end

assert(converged, 'Riccati iteration did not converge.');

% Final LQR Gain
K = (R+B'*S*B) \ (B'*S*A);

% Closed Loop System
A_cl = A - B*K;

cl_poles = eig(A_cl);
spectral_radius = max(abs(cl_poles));

% Ricatti residual
S_rhs = Q + A'*S*A - A'*S*B*K;
residual = norm(S-S_rhs, 'fro');
relative_residual = residual / ...
                max(1, norm(S, 'fro'));

% CL Stability
assert(spectral_radius < 1, 'Closed-loop system is not stable.');
assert(relative_residual < 1e-10, 'Riccati residual is too large.');

% Store design information

info.controllability_matrix = Co;

info.controllability_rank = ...
    controllability_rank;

info.open_loop_poles = eig(A);

info.closed_loop_poles = cl_poles;

info.spectral_radius = spectral_radius;

info.Acl = A_cl;

info.iterations = i;

info.converged = converged;

info.error_history = error_history(1:i);

info.residual = residual;

info.relative_residual = relative_residual;

info.tolerance = tol;

end