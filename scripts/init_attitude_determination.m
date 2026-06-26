% Initialization parameters for the attitude determination Simulink model.

scriptDir = fileparts(mfilename("fullpath"));
projectRoot = fileparts(scriptDir);

% Add shared attitude/orbit/disturbance helper functions to MATLAB path.
addpath(fullfile(projectRoot, "scripts", "attitude_lib"));

% Single source of configuration:
% edit scripts/attitude_lib/ad_default_config.m for simulation parameters,
% sensor switches, and disturbance torque switches.
attCfg = ad_default_config();

% Simulink blocks read parameters from attCfg in the base workspace.
assignin("base", "attCfg", attCfg);

fprintf("Configuration loaded: stop time %.1f s, main step %.3f s, sensor step %.3f s.\n", ...
    attCfg.simStopTime, attCfg.dtGyro, attCfg.dtMeas);
fprintf("Disturbance switches [GG SRP Aero Mag] = [%g %g %g %g].\n", ...
    attCfg.disturbance.enableGravityGradient, ...
    attCfg.disturbance.enableSolarPressure, ...
    attCfg.disturbance.enableAeroDrag, ...
    attCfg.disturbance.enableMagnetic);
