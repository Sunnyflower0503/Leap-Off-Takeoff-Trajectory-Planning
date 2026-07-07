function trim = zx_fw_trim_level(param, Va_trim)
%ZX_FW_TRIM_LEVEL Find an approximate straight-and-level FW trim point.
%
% The trim is constrained to fixed-wing mode:
%   - main rotors are symmetric;
%   - wingtip addprops are off;
%   - left/right elevons are symmetric.

if nargin < 2 || isempty(Va_trim)
    Va_trim = param.fw_airspeed_trim;
end

z0 = [param.fw_theta_trim;
      param.fw_throttle_trim;
      param.fw_delta_ae_trim];

opts = optimset('Display', 'off', ...
                'MaxIter', 180, ...
                'TolX', 1e-7, ...
                'TolFun', 1e-8);
z = fminsearch(@(zz) trim_cost(zz, param, Va_trim), z0, opts);

theta = z(1);
dt_main = min(max(z(2), param.fw_throttle_min), param.fw_throttle_max);
dae = min(max(z(3), param.delta_ae_lim(1)), param.delta_ae_lim(2));

x = zeros(13, 1);
x(1:3) = [0; 0; -30];
x(4:6) = [Va_trim; 0; 0];
x(7:10) = eul2quat([0, theta, 0], 'ZYX')';
u = [dt_main * ones(8, 1); 0; 0; dae; dae];
dx = tandem_zx_dynamics(0, x, u, param);

trim = struct();
trim.Va = Va_trim;
trim.theta = theta;
trim.dt_main = dt_main;
trim.delta_ae = dae;
trim.x = x;
trim.u = u;
trim.dx = dx;
trim.cost = trim_cost(z, param, Va_trim);
trim.residual = [dx(4); dx(6); dx(11); dx(12)];
end

function J = trim_cost(z, param, Va_trim)
theta = z(1);
dt_main = min(max(z(2), param.fw_throttle_min), param.fw_throttle_max);
dae = min(max(z(3), param.delta_ae_lim(1)), param.delta_ae_lim(2));

x = zeros(13, 1);
x(1:3) = [0; 0; -30];
x(4:6) = [Va_trim; 0; 0];
x(7:10) = eul2quat([0, theta, 0], 'ZYX')';
u = [dt_main * ones(8, 1); 0; 0; dae; dae];

dx = tandem_zx_dynamics(0, x, u, param);
res = [dx(4) / 2.0;
       dx(6) / 2.0;
       dx(11);
       dx(12)];

penalty = 0.01 * (dt_main - param.fw_throttle_trim)^2 ...
        + 0.01 * dae^2 ...
        + 0.01 * theta^2;
J = sum(res.^2) + penalty;
end
