function startup()
%STARTUP Add the standalone planner and examples to the MATLAB path.

root_dir = fileparts(mfilename('fullpath'));
addpath(fullfile(root_dir, 'src'), '-begin');
addpath(fullfile(root_dir, 'examples'), '-begin');
end
