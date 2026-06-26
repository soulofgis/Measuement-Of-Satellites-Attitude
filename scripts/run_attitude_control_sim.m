% Run the standalone estimated-feedback attitude-control simulation.

scriptDir = fileparts(mfilename("fullpath"));
projectRoot = fileparts(scriptDir);
run(fullfile(scriptDir, "init_attitude_determination.m"));

model = "attitude_control_sim";
modelFile = fullfile(projectRoot, "models", model + ".slx");
if ~isfile(modelFile)
    run(fullfile(scriptDir, "build_attitude_control_model.m"));
end

outputRoot = fullfile(projectRoot, "outputs", "control_sim");
if ~isfolder(outputRoot)
    mkdir(outputRoot);
end
runStamp = char(datetime("now", "Format", "yyyyMMdd_HHmmss"));
outputDir = fullfile(outputRoot, runStamp);
mkdir(outputDir);

baseCfg = attCfg;
baseCfg.truthInitialEulerObDeg = [2; 4; 6];

scenarios = make_scenario("estimated_with_disturbance", 1, [1 1 1 1]);

summaryTables = cell(numel(scenarios), 1);
controlSimOut = struct();

open_system(modelFile);
for k = 1:numel(scenarios)
    scenario = scenarios(k);
    scenarioCfg = configure_scenario(baseCfg, scenario);
    assignin("base", "attCfg", scenarioCfg);
    ad_reset_filter();

    in = Simulink.SimulationInput(model);
    in = in.setVariable("attCfg", scenarioCfg);
    in = in.setModelParameter("StopTime", num2str(scenarioCfg.simStopTime), ...
        "SolverType", "Fixed-step", ...
        "Solver", "FixedStepDiscrete", ...
        "FixedStep", num2str(scenarioCfg.dtGyro));

    fprintf("Running %s...\n", scenario.name);
    out = sim(in);
    controlSimOut.(scenario.name) = out;

    scenarioDir = fullfile(outputDir, scenario.name);
    mkdir(scenarioDir);
    summaryTables{k} = ad_plot_control_results(out, scenarioDir, scenario.name, scenarioCfg);
    save(fullfile(scenarioDir, "control_sim_results.mat"), "out", "scenarioCfg");
end

summaryTable = vertcat(summaryTables{:});
writetable(summaryTable, fullfile(outputDir, "control_scenario_summary.csv"));
save(fullfile(outputDir, "control_sim_all_results.mat"), "controlSimOut", "baseCfg", "summaryTable");
assignin("base", "attitudeControlSimOut", controlSimOut);

disp(summaryTable);
fprintf("Control simulation complete. Results saved to:\n%s\n", outputDir);

function scenario = make_scenario(name, useEstimatedFeedback, disturbanceSwitches)
scenario.name = char(name);
scenario.useEstimatedFeedback = useEstimatedFeedback;
scenario.disturbanceSwitches = disturbanceSwitches;
end

function cfg = configure_scenario(cfg, scenario)
cfg.control.useEstimatedFeedback = scenario.useEstimatedFeedback;
cfg.disturbance.enableGravityGradient = scenario.disturbanceSwitches(1);
cfg.disturbance.enableSolarPressure = scenario.disturbanceSwitches(2);
cfg.disturbance.enableAeroDrag = scenario.disturbanceSwitches(3);
cfg.disturbance.enableMagnetic = scenario.disturbanceSwitches(4);
end
