function sample = tp_eval(trajectory_or_plan, time_s)
%TP_EVAL Evaluate position, velocity, acceleration, jerk, and snap.

if isstruct(trajectory_or_plan) && isfield(trajectory_or_plan, 'trajectory')
    trajectory = trajectory_or_plan.trajectory;
else
    trajectory = trajectory_or_plan;
end
sample = gj_eval_traj(trajectory, time_s);
end
