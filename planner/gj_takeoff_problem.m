function problem = gj_takeoff_problem(alpha_initial_deg, opts)
%GJ_TAKEOFF_PROBLEM Build a high-AoA jump/takeoff minimum-snap problem.
%
% This task starts from a high-pitch/high-AoA ground-supported state and
% ends in level flight at 20 m altitude with airspeed above 10 m/s.

if nargin < 1 || isempty(alpha_initial_deg)
    alpha_initial_deg = 30;
end
if nargin < 2
    opts = struct();
end

gj_dir = fileparts(fileparts(mfilename('fullpath')));
alpha_final_deg = get_scalar(opts, 'alpha_final_deg', 5);
trim = gj_lookup_high_aoa_trim(alpha_final_deg, gj_dir);

theta_initial_deg = get_scalar(opts, 'theta_initial_deg', alpha_initial_deg);
gamma_initial_deg = get_scalar(opts, 'gamma_initial_deg', 0);
height_initial_m = get_scalar(opts, 'height_initial_m', 0.0);
height_final_m = get_scalar(opts, 'height_final_m', 20.0);
range_m = get_scalar(opts, 'range_m', 130.0);
t_total = get_scalar(opts, 't_total', 18.0);
Va_final_min_mps = get_scalar(opts, 'Va_final_min_mps', 10.0);
Va_final_mps = max(get_scalar(opts, 'Va_final_mps', 10.0), Va_final_min_mps);
ground_roll_fraction = get_scalar(opts, 'ground_roll_fraction', 0.0);
jump_fraction = get_scalar(opts, 'jump_fraction', 1.0);
jump_distance_m = get_scalar(opts, 'jump_distance_m', range_m);

gamma_final_deg = 0.0;
gamma_final = deg2rad(gamma_final_deg);
v_end = [Va_final_mps * cos(gamma_final), 0, -Va_final_mps * sin(gamma_final)];
theta_final_deg = alpha_final_deg + gamma_final_deg;

% Dense monotonic waypoints keep the path from turning into an S-shape.
% This is a jump takeoff task: no ground roll is assumed. If jump_fraction
% is below 1, the aircraft reaches the target height early over
% jump_distance_m, then accelerates at nearly constant altitude.
xi = linspace(0, 1, 16)';
if jump_fraction < 0.999
    x_profile = range_m * xi;
    eta_jump = x_profile / max(jump_distance_m, eps);
    height_profile = height_initial_m ...
        + (height_final_m - height_initial_m) * smoothstep(eta_jump);
else
    eta = (xi - ground_roll_fraction) / max(1 - ground_roll_fraction, eps);
    eta = min(max(eta, 0), 1);
    height_profile = height_initial_m + (height_final_m - height_initial_m) * smoothstep(eta);
    x_profile = range_m * xi;
end
waypoints = [x_profile, zeros(size(xi)), -height_profile];
t_breaks = t_total * xi';

solve_opts = struct();
solve_opts.v_start = [0, 0, 0];
solve_opts.a_start = [0, 0, 0];
solve_opts.j_start = [0, 0, 0];
solve_opts.v_end = v_end;
solve_opts.a_end = [0, 0, 0];
solve_opts.j_end = [0, 0, 0];
solve_opts.coeff_regularization = 1e-5;

traj = gj_solve_min_snap(waypoints, t_breaks, solve_opts);

problem = struct();
problem.name = sprintf('takeoff_ground_%02.0fdeg_to_level', alpha_initial_deg);
problem.gj_dir = gj_dir;
problem.alpha_initial_deg = alpha_initial_deg;
problem.alpha_final_deg = alpha_final_deg;
problem.gamma_initial_deg = gamma_initial_deg;
problem.gamma_final_deg = gamma_final_deg;
problem.theta_initial_deg = theta_initial_deg;
problem.theta_final_deg = theta_final_deg;
problem.height_initial_m = height_initial_m;
problem.height_final_m = height_final_m;
problem.Va_final_mps = Va_final_mps;
problem.Va_final_min_mps = Va_final_min_mps;
problem.ground_roll_fraction = ground_roll_fraction;
problem.jump_fraction = jump_fraction;
problem.jump_distance_m = jump_distance_m;
problem.trim = trim;
problem.waypoints = waypoints;
problem.t_breaks = t_breaks;
problem.traj = traj;
problem.notes = 'Ground-supported high-AoA takeoff to 20 m level flight.';
end

function value = get_scalar(s, name, default_value)
if isfield(s, name)
    value = double(s.(name));
else
    value = default_value;
end
end

function y = smoothstep(x)
x = min(max(x, 0), 1);
y = x.^2 .* (3 - 2 * x);
end
