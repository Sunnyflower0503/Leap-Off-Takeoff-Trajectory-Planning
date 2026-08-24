function request = tp_default_request(case_name)
%TP_DEFAULT_REQUEST Return a frozen 40 m or 50 m planning request.
%
% The initial state is a numeric planning boundary recorded at the accepted
% launch handoff.  No aircraft, actuator, ground, or controller model is
% loaded by this repository.

if nargin < 1 || strlength(string(case_name)) == 0
    case_name = "50m";
end
name = lower(string(case_name));

request = struct();
request.initial = struct();
request.initial.p_ned_m = [0.138382578852847, 0, -0.269992190678304];
request.initial.v_ned_mps = [1.76498761313331, 0, -0.0131483858861008];
request.initial.a_ned_mps2 = [11.3431279546185, 0, -0.726549248191972];
request.initial.j_ned_mps3 = [0, 0, 0];
request.duration_s = 5.5;

switch name
    case {"40m", "legacy_40m_10m"}
        request.name = "legacy_40m_10m";
        request.target.p_ned_m = [40, 0, -10];
        request.target.v_ned_mps = [9, 0, 0];
        request.target.a_ned_mps2 = [1, 0, 0];
        request.target.j_ned_mps3 = [0, 0, 0];
    case {"50m", "new_model_50m_10m"}
        request.name = "new_model_50m_10m";
        request.target.p_ned_m = [50, 0, -10];
        request.target.v_ned_mps = [9, 0, 0];
        request.target.a_ned_mps2 = [0.5, 0, 0];
        request.target.j_ned_mps3 = [0, 0, 0];
    otherwise
        error('TP:DefaultRequest:UnknownCase', ...
            'Unknown case "%s". Use "40m" or "50m".', case_name);
end
end
