function [h_ref, h_lower, h_upper, h_rate_ref, phase_id] = ...
        gj_takeoff_height_schedule(tau, h_start_m, h_final_m, spec, total_time_s)
%GJ_TAKEOFF_HEIGHT_SCHEDULE Three-stage jump/plateau/capture height semantics.
%
% The schedule is expressed as normalized mission progress so the same
% semantic curve can be used by the offline full QP and the reduced KKT
% assembly.  Each stage uses a cubic smoothstep, which gives zero reference
% height rate at the two internal stage boundaries.

if nargin < 5 || isempty(total_time_s)
    total_time_s = 1;
end
tau_shape = size(tau);
tau = min(max(double(tau(:)'), 0), 1);
tau_offset = get_scalar(spec, 'phase_height_tau_offset', 0);
tau_scale = get_scalar(spec, 'phase_height_tau_scale', 1);
schedule_tau = min(max(tau_offset + tau_scale .* tau, 0), 1);

knots = get_vector(spec, 'phase_height_tau', [0, 0.42, 0.64, 1]);
ratios = get_vector(spec, 'phase_height_ratio', [0, 0.66, 0.69, 1]);
if numel(knots) ~= numel(ratios) || numel(knots) < 2 ...
        || abs(knots(1)) > 1e-12 || abs(knots(end) - 1) > 1e-12 ...
        || any(diff(knots) <= 0) || any(diff(ratios) < 0)
    error('GJ:TakeoffHeightSchedule:BadKnots', ...
        'Height phase knots/ratios must be monotone, equally sized, and span [0,1].');
end

progress = zeros(size(tau));
progress_rate = zeros(size(tau));
phase_id = ones(size(tau));
for k = 1:(numel(knots) - 1)
    if k == numel(knots) - 1
        in_stage = schedule_tau >= knots(k) & schedule_tau <= knots(k + 1) + eps;
    else
        in_stage = schedule_tau >= knots(k) & schedule_tau < knots(k + 1);
    end
    u = (schedule_tau(in_stage) - knots(k)) / (knots(k + 1) - knots(k));
    smooth = 3 * u.^2 - 2 * u.^3;
    ds_dtau = 6 * u .* (1 - u) / (knots(k + 1) - knots(k));
    progress(in_stage) = ratios(k) ...
        + (ratios(k + 1) - ratios(k)) .* smooth;
    progress_rate(in_stage) = (ratios(k + 1) - ratios(k)) ...
        .* ds_dtau .* tau_scale;
    phase_id(in_stage) = k;
end

h_origin = get_scalar(spec, 'phase_height_origin_m', double(h_start_m));
h_delta = get_scalar(spec, 'phase_height_total_delta_m', ...
    max(double(h_final_m) - h_origin, 0));
h_ref = h_origin + h_delta .* progress;
h_rate_ref = h_delta .* progress_rate / max(double(total_time_s), eps);
corridor_m = get_scalar(spec, 'phase_height_corridor_m', 0.45);
h_lower = max(double(h_start_m), h_ref - corridor_m);
h_upper = min(double(h_final_m) + get_scalar(spec, 'h_upper_margin', 0.25), ...
    h_ref + corridor_m);

h_ref = reshape(h_ref, tau_shape);
h_lower = reshape(h_lower, tau_shape);
h_upper = reshape(h_upper, tau_shape);
h_rate_ref = reshape(h_rate_ref, tau_shape);
phase_id = reshape(phase_id, tau_shape);
end

function value = get_scalar(s, name, default_value)
if isfield(s, name), value = double(s.(name)); else, value = default_value; end
end

function value = get_vector(s, name, default_value)
if isfield(s, name), value = double(s.(name)); else, value = default_value; end
value = value(:)';
end
