% Lightweight validation for the disturbance-driven Simulink model.

scriptDir = fileparts(mfilename("fullpath"));
projectRoot = fileparts(scriptDir);
run(fullfile(scriptDir, "init_attitude_determination.m"));

model = "attitude_determination_sim";
modelFile = fullfile(projectRoot, "models", model + ".slx");
if ~isfile(modelFile)
    run(fullfile(scriptDir, "build_attitude_determination_model.m"));
end

open_system(modelFile);
ad_reset_filter();

in = Simulink.SimulationInput(model);
in = in.setModelParameter("StopTime", "20", ...
    "SolverType", "Fixed-step", ...
    "Solver", "FixedStepDiscrete", ...
    "FixedStep", num2str(attCfg.dtGyro));
out = sim(in);

required = [
    "eul_true_ob_deg"
    "eul_est_ob_deg"
    "eul_resid_deg"
    "q_true"
    "q_est"
    "omega_true_b"
    "mode_flags"
    "T_gg_b_Nm"
    "T_srp_eq_b_Nm"
    "T_aero_b_Nm"
    "T_mag_b_Nm"
    "T_total_b_Nm"
    "T_norms_Nm"
    "aero_chi"
    "rho_atm_kgpm3"
    "B_b_T"
];

for k = 1:numel(required)
    sig = out.get(required(k));
    assert(~isempty(sig), "Missing output: " + required(k));
    assert(all(isfinite(sig.Data(:))), "Non-finite values in output: " + required(k));
end

res = timeseries_matrix(out.get("eul_resid_deg"), 3);
rmsResidual = sqrt(mean(res.^2, 1));
maxResidual = max(abs(res), [], 1);

Ttotal = timeseries_matrix(out.get("T_total_b_Nm"), 3);
Tnorm = vecnorm(Ttotal, 2, 2);

chi = timeseries_matrix(out.get("aero_chi"), 10);
assert(all(chi(:) >= 0 & chi(:) <= 1), "aero_chi contains values outside [0, 1].");

fprintf("Validation passed for %s.\n", modelFile);
fprintf("Euler residual RMS [roll pitch yaw] deg: %.6g %.6g %.6g\n", rmsResidual);
fprintf("Euler residual max [roll pitch yaw] deg: %.6g %.6g %.6g\n", maxResidual);
fprintf("Total disturbance torque max norm: %.6g N m\n", max(Tnorm));

function mat = timeseries_matrix(sig, nCols)
data = squeeze(sig.Data);
if isvector(data)
    mat = data(:);
    if nCols > 1 && numel(mat) == nCols
        mat = reshape(mat, 1, nCols);
    end
    return;
end
if size(data, 1) == nCols
    mat = data.';
elseif size(data, 2) == nCols
    mat = data;
else
    mat = reshape(data, [], nCols);
end
end
