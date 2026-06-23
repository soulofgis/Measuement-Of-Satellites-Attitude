% 将现有轨道传播子模型更新为姿态滤波步骤.

scriptDir = fileparts(mfilename("fullpath"));
projectRoot = fileparts(scriptDir);
run(fullfile(scriptDir, "init_attitude_determination.m"));

model = "orbit_ecef_submodel";
modelFile = fullfile(projectRoot, "models", model + ".slx");
open_system(modelFile);
set_param(model, "SolverType", "Fixed-step");
set_param(model, "Solver", "FixedStepDiscrete");
set_param(model, "FixedStep", num2str(attCfg.dtGyro));
save_system(model);

fprintf("Updated %s fixed step to %.3f s.\n", modelFile, attCfg.dtGyro);
