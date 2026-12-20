%% Generating Data

parameters;

T_end = 20;

nTrain = 6;
nValidation = 2;
nTest = 2;

Data.train = generate_dataset(P, 'train', nTrain, T_end, 42);

Data.validation = generate_dataset(P, 'validation', nValidation, T_end, 142);

Data.test = generate_dataset(P, 'test', nTest, T_end, 242);

Data.Ts = P.Ts;

names = {'train', 'validation', 'test'};

expected_samples = [6000, 2000, 2000];

for i = 1:length(names)

    D = Data.(names{i});

    assert(isequal(size(D.X), ...
        [2, expected_samples(i)]));

    assert(isequal(size(D.Xp), ...
        [2, expected_samples(i)]));

    assert(isequal(size(D.U), ...
        [1, expected_samples(i)]));

    assert(all(isfinite(D.X(:))));
    assert(all(isfinite(D.Xp(:))));
    assert(all(isfinite(D.U(:))));

    assert(D.input_violations == 0);
    assert(D.roll_violations == 0);

end

Omega = [Data.train.X;
         Data.train.U];

% SVD

[~,S,~] = svd(Omega, "econ");

singular_values = diag(S);
rank_Omega = rank(Omega);
condition_number = cond(Omega);

expected_samples = [6000, 2000, 2000];
assert(size(D.X,1) == 2);
assert(size(D.Xp,1) == 2);
assert(size(D.U,1) == 1);
assert(size(D.X,2) == size(D.Xp,2));
assert(size(D.X,2) == size(D.U,2));
assert(all(isfinite(D.X(:))));
assert(D.input_violations == 0);
assert(D.roll_violations == 0);
assert(rank_Omega == 3);

% Saving datasets
scriptDir = fileparts(mfilename('fullpath'));
dataDir = fullfile(scriptDir, 'data');

if ~exist(dataDir, 'dir')
    mkdir(dataDir);
end

save(fullfile(dataDir, 'uav_roll_datasets.mat'), 'Data');

save('data/uav_roll_datasets.mat', 'Data');
disp('Dataset file saved successfully.');

for i = 1:length(names)

    D = Data.(names{i});

    tr = D.traj(1);

    t = tr.t;

    phi_deg = tr.X(1,:)*180/pi;
    p_deg = tr.X(2,:)*180/pi;

    u_deg = tr.U*180/pi;

    figure('Name', ...
        [upper(names{i}) ' Dataset'], ...
        'Color','w');

    subplot(3,1,1);

    plot(t,phi_deg,'b','LineWidth',1.3);
    hold on;

    yline(P.phi_max*180/pi,'r--');
    yline(-P.phi_max*180/pi,'r--');

    xlabel('Time (s)');
    ylabel('Roll Angle (deg)');
    title('Roll Angle');
    grid on;

    subplot(3,1,2);

    plot(t,p_deg,'b','LineWidth',1.3);

    xlabel('Time (s)');
    ylabel('Roll Rate (deg/s)');
    title('Roll Rate');
    grid on;

    subplot(3,1,3);

    stairs(t,[u_deg,u_deg(end)], ...
        'k','LineWidth',1.3);

    hold on;

    yline(P.delta_a_max*180/pi,'r--');
    yline(-P.delta_a_max*180/pi,'r--');

    xlabel('Time (s)');
    ylabel('Aileron (deg)');
    title('Applied Aileron Input');
    ylim([-25,25]);
    grid on;

    sgtitle([upper(names{i}) ...
        ' - Representative Trajectory']);

end

%% 9. Plot training singular values

figure('Name','Training Data SVD', ...
    'Color','w');

semilogy(1:length(singular_values), ...
    singular_values,'bo-', ...
    'LineWidth',1.8, ...
    'MarkerSize',8);

xlabel('Singular Value Index');
ylabel('Singular Value');
title('Singular Values of Training Matrix');

xticks(1:3);
grid on;