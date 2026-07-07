function root_dir = fw_setup_paths()
%FW_SETUP_PATHS Add GJ model, planner, tests and FW control folders.

fw_dir = fileparts(mfilename('fullpath'));
root_dir = fileparts(fw_dir);
model_dir = fullfile(root_dir, 'model');
planner_dir = fullfile(root_dir, 'planner');
tests_dir = fullfile(root_dir, 'tests');

addpath(root_dir, '-begin');
addpath(model_dir, '-begin');
addpath(planner_dir, '-begin');
addpath(tests_dir, '-begin');
addpath(fw_dir, '-begin');
end
