function ref = gj_make_ref_schedule(problem, t_query)
%GJ_MAKE_REF_SCHEDULE Build theta/Va/gamma/alpha schedule for a task trajectory.

sample = gj_eval_traj(problem.traj, t_query);
t = sample.t;
T = problem.t_breaks(end) - problem.t_breaks(1);
tau = (t - problem.t_breaks(1)) / max(T, eps);
tau = min(max(tau, 0), 1);

ground_roll_fraction = 0.0;
if isfield(problem, 'ground_roll_fraction')
    ground_roll_fraction = min(max(problem.ground_roll_fraction, 0), 0.8);
end

theta_tau = (tau - 0.68) / 0.27;
va_tau = tau;
if ground_roll_fraction > 0
    theta_tau = (tau - 0.68) / 0.27;
    va_tau = tau / max(ground_roll_fraction + 0.55, eps);
end

jump_fraction = 1.0;
if isfield(problem, 'jump_fraction')
    jump_fraction = min(max(problem.jump_fraction, 0.05), 1.0);
end
is_jump_task = jump_fraction < 0.999;
if is_jump_task
    theta_tau = (tau - jump_fraction) / max(0.30, eps);
    va_tau = (tau - 0.25 * jump_fraction) / max(1 - 0.25 * jump_fraction, eps);
end

sigma_va = smoothstep(va_tau);
Va_ref = (1 - sigma_va) * max(problem.Va_final_mps * 0.20, 1.0) ...
    + sigma_va * problem.Va_final_mps;

vx = sample.v(1, :);
vy = sample.v(2, :);
vz = sample.v(3, :);
vh = hypot(vx, vy);
gamma = atan2(-vz, max(vh, 1e-9));
sigma_alpha = smoothstep(theta_tau);
if is_jump_task
    theta_ref_deg = (1 - sigma_alpha) * problem.theta_initial_deg ...
        + sigma_alpha * problem.theta_final_deg;
    alpha_ref_deg = theta_ref_deg - rad2deg(gamma);
else
    alpha_ref_deg = (1 - sigma_alpha) * problem.alpha_initial_deg ...
        + sigma_alpha * problem.alpha_final_deg;
    theta_ref_deg = rad2deg(gamma) + alpha_ref_deg;
end
theta_ref_deg(end) = problem.theta_final_deg;
alpha_ref_deg(end) = problem.alpha_final_deg;

phase_id = ones(size(t));
phase_id(tau >= ground_roll_fraction) = 2;
phase_id(tau >= 0.85) = 3;
if is_jump_task
    phase_id(:) = 1;
    phase_id(tau >= jump_fraction) = 2;
    phase_id(tau >= 0.85) = 3;
end

ref = struct();
ref.t = t;
ref.sample = sample;
ref.theta_ref_deg = theta_ref_deg;
ref.theta_ref_rad = deg2rad(theta_ref_deg);
ref.Va_ref = Va_ref;
ref.gamma_ref_deg = rad2deg(gamma);
ref.gamma_ref_rad = gamma;
ref.alpha_ref_deg = alpha_ref_deg;
ref.alpha_ref_rad = deg2rad(alpha_ref_deg);
ref.phase_id = phase_id;
end

function y = smoothstep(x)
x = min(max(x, 0), 1);
y = x.^2 .* (3 - 2 * x);
end
