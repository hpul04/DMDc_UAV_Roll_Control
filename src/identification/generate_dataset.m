function D = generate_dataset(P, dataset_type, nTraj, T_end, seed)

% Generate independent UAV roll dynamics trajectories.
%
% Inputs:
%   P            : Physical parameter structure
%   dataset_type : 'train', 'validation', or 'test'
%   nTraj        : Number of trajectories
%   T_end        : Duration of each trajectory [s]
%   seed         : Random seed
%
% Output:
%   D            : Dataset structure

rng(seed, 'twister'); % reproducibility

N = round(T_end/P.Ts);

t = (0:N)*P.Ts;
tu = t(1:end-1);

% Initialize

D.type = dataset_type;
D.seed = seed;
D.Ts = P.Ts;
D.nTraj = nTraj;

D.X = zeros(2, nTraj*N);
D.Xp = zeros(2, nTraj*N); % X'
D.U = zeros(1, nTraj*N);

% Generate independent trajectories
for j = 1:nTraj

    %random initial cond

    phi0 = deg2rad(-8 + 16*rand);
    p0 = deg2rad(-10 + 20*rand);

    x0 = [phi0,p0];

    switch dataset_type
        case 'train'

            amplitude = 6 + 2*floor((j-1)/2);

            if mod(j,2) == 1
                block_time = 0.2;
            else
                block_time = 0.4;
            end

            L = round(block_time/P.Ts);

            nPairs = ceil(N/(2*L));
            
            signs = 2*randi([0,1],1,nPairs)-1; %random signs: -1,+1

            pairs = [signs; - signs]; %balanced pulse pairs

            levels = reshape(pairs,1,[]);

            u_deg = amplitude*repelem(levels, L);
            u_deg = u_deg(1:N);

        case 'validation'
            amplitudes = [4,3,2];
            frequencies = [0.40, 1.05, 1.80];

            phases = 2*pi*rand(1,3);

            u_deg = zeros(1,N);

            for m = 1:3
                u_deg = u_deg + amplitudes(m)*sin(2*pi*frequencies(m)*tu + phases(m));
            end

        case 'test'

            amplitudes = [5,3,2];
            frequencies = [0.55, 1.15, 2.35];

            phases = 2*pi*rand(1,3);

            u_deg = zeros(1,N);

            for m = 1:3
                u_deg = u_deg + amplitudes(m)*sin(2*pi*frequencies(m)*tu + phases(m));
            end

        otherwise 
            error("Unknown dataset type.");
    end

    U_command = deg2rad(u_deg);

    % Actuator saturation
    U_applied = max(-P.delta_a_max, ...
                    min(P.delta_a_max, U_command));

    X_traj = zeros(2, N+1);
    X_traj(:,1) = x0;

    % Simulate plant with rk4
    for k = 1:N

        d = 0;
        X_traj(:,k+1) = rk4_step(X_traj(:,k), U_applied(k), P, d);
    end

    % Store individual trajectory

    D.traj(j).t = t;
    D.traj(j).X = X_traj;
    D.traj(j).U = U_applied;
    D.traj(j).U_command = U_command;
    D.traj(j).x0 = x0;

    % Construct Snapshot Matrix

    idx = (j-1)*N + (1:N);

    D.X(:,idx) = X_traj(:,1:end-1);
    D.Xp(:, idx) = X_traj(:, 2:end);
    D.U(:, idx) = U_applied;

end

% Store dataset information

D.nSamples = size(D.X,2);

D.max_phi_deg = max(abs([D.X(1,:), ...
    D.Xp(1,:)]))*180/pi;

D.max_p_deg = max(abs([D.X(2,:), ...
    D.Xp(2,:)]))*180/pi;

D.max_u_deg = max(abs(D.U))*180/pi;

% Count roll constraint errors

D.roll_violations = 0;

for j = 1:nTraj
    D.roll_violations = D.roll_violations + sum(abs(D.traj(j).X(1,:)) > P.phi_max);
end

% Count aileron contraint errors

D.input_violations = sum(abs(D.U) > P.delta_a_max + 1e-12);

end