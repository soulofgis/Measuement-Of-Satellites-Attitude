% Run the disturbance-driven attitude determination simulation and postprocess.

scriptDir = fileparts(mfilename("fullpath"));
projectRoot = fileparts(scriptDir);
run(fullfile(scriptDir, "init_attitude_determination.m"));

model = "attitude_determination_sim";
modelFile = fullfile(projectRoot, "models", model + ".slx");
if ~isfile(modelFile)
    run(fullfile(scriptDir, "build_attitude_determination_model.m"));
end

outputRoot = fullfile(projectRoot, "outputs", "disturbance_sim");
if ~isfolder(outputRoot)
    mkdir(outputRoot);
end
runStamp = char(datetime("now", "Format", "yyyyMMdd_HHmmss"));
outputDir = fullfile(outputRoot, runStamp);
mkdir(outputDir);

ad_reset_filter();
open_system(modelFile);

in = Simulink.SimulationInput(model);
in = in.setModelParameter("StopTime", num2str(attCfg.simStopTime), ...
    "SolverType", "Fixed-step", ...
    "Solver", "FixedStepDiscrete", ...
    "FixedStep", num2str(attCfg.dtGyro));

out = sim(in);
assignin("base", "attitudeSimOut", out);

ad_plot_attitude_results(out, outputDir);
ad_plot_disturbance_results(out, outputDir);

save(fullfile(outputDir, "disturbance_sim_results.mat"), "out", "attCfg");

fprintf("Simulation complete. Results saved to:\n%s\n", outputDir);
