function setup_project()

project_root = fileparts(mfilename('fullpath'));
cd(project_root);

% add paths
addpath(project_root);
addpath(genpath(fullfile(project_root, 'src')));
addpath(fullfile(project_root, 'scripts'));
addpath(fullfile(project_root, 'tests'));

% output directories
directories = {
    'data'
    'results'
    fullfile('results','figures')
    'animations'
    'docs'
    };

for i = 1:numel(directories)

    folder = fullfile(project_root,directories{i});

    if ~isfolder(folder)
        mkdir(folder);
    end

end

fprintf('Project initialized successfully.\n');
fprintf('Project root: %s\n',project_root);

end