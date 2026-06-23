% Initialization parameters for the attitude determination Simulink model.

scriptDir = fileparts(mfilename("fullpath"));
projectRoot = fileparts(scriptDir);

% 将 attitude_lib 加入 MATLAB path，Simulink 中的 MATLAB Function 封装块会
% 通过这些库函数计算轨道、姿态、传感器和扰动力矩。
addpath(fullfile(projectRoot, "scripts", "attitude_lib"));

% 所有仿真参数集中由 ad_default_config 生成；本文件只做“本次工况”的开关覆盖。
attCfg = ad_default_config();

% Measurement mode switches.
attCfg.enableStar = 1;
attCfg.enableSunEarth = 1;

% Disturbance torque switches. Set one item to 1 and the others to 0 for
% single-source analysis; the raw diagnostic outputs are still logged.
attCfg.disturbance.enableGravityGradient = 1;
attCfg.disturbance.enableSolarPressure = 1;
attCfg.disturbance.enableAeroDrag = 1;
attCfg.disturbance.enableMagnetic = 1;

% Simulink 模型通过 base workspace 中的 attCfg 读取参数。
% 若只想分析单一扰动源，建议只改上面的四个 enable* 开关。
assignin("base", "attCfg", attCfg);
fprintf("Configuration loaded: stop time %.1f s, main step %.3f s, sensor step %.3f s.\n", ...
    attCfg.simStopTime, attCfg.dtGyro, attCfg.dtMeas);
