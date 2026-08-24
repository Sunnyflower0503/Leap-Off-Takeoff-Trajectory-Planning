function result = custom_request_example()
%CUSTOM_REQUEST_EXAMPLE Modify a request without changing planner source.

repo_dir = fileparts(fileparts(mfilename('fullpath')));
addpath(fullfile(repo_dir, 'src'), '-begin');

request = tp_default_request("50m");
request.name = "custom_45m_12m";
request.target.p_ned_m = [45, 0, -12];
request.target.v_ned_mps = [9, 0, 0];
request.target.a_ned_mps2 = [0.7, 0, 0];
request.duration_s = 6.0;

config = tp_default_config();
config.constraints.phase_height_corridor_m = 1.5;
qp = tp_plan_qp(request, config);
result = struct('request', request, 'config', config, 'qp', qp);

fprintf('%s: pass=%d, reason=%s\n', ...
    request.name, qp.metrics.pass, qp.metrics.fail_reason);
tp_plot_plan(qp);
end
