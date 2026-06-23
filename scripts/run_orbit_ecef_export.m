% 运行orbit to ECEF Simulink子模型并导出1秒采样.
%
% 将target\u time\s更改为从当前历元开始经过的所需时间.
% 也就是将之前的其他模块计算的结果导出，便于后续计算姿态

target_time_s = 600;

scriptDir = fileparts(mfilename("fullpath"));
projectRoot = fileparts(scriptDir);
run(fullfile(scriptDir, "init_attitude_determination.m"));

model = "orbit_ecef_submodel";% 执行之前的轨道递推结果
modelFile = fullfile(projectRoot, "models", model + ".slx");
outputFile = fullfile(projectRoot, "data", "orbit_ecef_1s.csv");

% 打开轨道模型，并设置仿真参数：
open_system(modelFile);
set_param(model, "StopTime", num2str(target_time_s));% 600s
set_param(model, "SolverType", "Fixed-step");
set_param(model, "Solver", "FixedStepDiscrete");
set_param(model, "FixedStep", num2str(attCfg.dtGyro));% 对其陀螺仪50Hz

simOut = sim(model);
rLog = simOut.get("r_ecef_log");% 记录的 ECEF 位置数据

rData = squeeze(rLog.Data).';% 整理位置数据的维度，方便后面写成表格。
sampleIdx = abs(rLog.Time - round(rLog.Time)) < 10*eps(max(1, rLog.Time));
rTime = rLog.Time(sampleIdx);
rData = rData(sampleIdx, :);
ecefTable = table( ...
    rTime, ...
    rData(:, 1), ...% ECEF x 坐标，单位米
    rData(:, 2), ...% ECEF y 坐标，单位米
    rData(:, 3), ...% ECEF z 坐标，单位米
    'VariableNames', {'t_s', 'x_ecef_m', 'y_ecef_m', 'z_ecef_m'});

writetable(ecefTable, outputFile);
disp(ecefTable(1:min(10, height(ecefTable)), :));
fprintf("Exported %d samples to %s\n", height(ecefTable), outputFile);
