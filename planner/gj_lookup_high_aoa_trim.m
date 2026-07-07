function trim = gj_lookup_high_aoa_trim(alpha_deg, gj_dir)
%GJ_LOOKUP_HIGH_AOA_TRIM Return the nearest high-AoA trim candidate.

if nargin < 2 || isempty(gj_dir)
    gj_dir = fileparts(fileparts(mfilename('fullpath')));
end

trim_file = fullfile(gj_dir, 'results', 'high_aoa_level_trim', ...
    'high_aoa_level_trim_best.csv');
if ~exist(trim_file, 'file')
    error('gj_lookup_high_aoa_trim:MissingTrimFile', ...
        'Missing trim table: %s. Run tests/test_high_aoa_level_trim_search.m first.', trim_file);
end

tbl = readtable(trim_file);
[~, idx] = min(abs(tbl.alpha_deg - alpha_deg));
row = tbl(idx, :);

trim = struct();
trim.source_file = trim_file;
trim.requested_alpha_deg = alpha_deg;
trim.alpha_deg = row.alpha_deg;
trim.Va_mps = row.Va_mps;
trim.cost = row.cost;
trim.dt_front = row.dt_front;
trim.dt_rear = row.dt_rear;
trim.de_deg = row.de_deg;
trim.ax_mps2 = row.ax_mps2;
trim.az_mps2 = row.az_mps2;
trim.qdot_radps2 = row.qdot_radps2;
end
