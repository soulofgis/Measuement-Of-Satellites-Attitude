% 自动建模脚本

scriptDir = fileparts(mfilename("fullpath"));
projectRoot = fileparts(scriptDir);
run(fullfile(scriptDir, "init_attitude_determination.m"));

model = "attitude_determination_sim";
modelDir = fullfile(projectRoot, "models");
modelFile = fullfile(modelDir, model + ".slx");
attitudeModelFile = modelFile;
if ~isfolder(modelDir)
    mkdir(modelDir);
end

if bdIsLoaded(model)
    close_system(model, 0);
end
if isfile(modelFile)
    delete(modelFile);
end

new_system(model);
open_system(model);
set_param(model, "SolverType", "Fixed-step");
set_param(model, "Solver", "FixedStepDiscrete");
set_param(model, "FixedStep", num2str(attCfg.dtGyro));
set_param(model, "StopTime", num2str(attCfg.simStopTime));
set_param(model, "SignalLogging", "on");
set_param(model, "SignalLoggingName", "logsout");
set_param(model, "InitFcn", ...
    "projectRoot=fileparts(fileparts(get_param(bdroot,'FileName'))); run(fullfile(projectRoot,'scripts','init_attitude_determination.m')); ad_reset_filter;");

add_block("simulink/Sources/Clock", model + "/sim_time_s", "Position", [30 120 60 150]);
add_block("simulink/Sources/Constant", model + "/enable_star_tracker", ...
    "Value", "attCfg.enableStar", "Position", [30 440 130 470]);
add_block("simulink/Sources/Constant", model + "/enable_sun_earth", ...
    "Value", "attCfg.enableSunEarth", "Position", [30 490 130 520]);

add_function_subsystem(model, "Orbit_Truth", ["t"], ...
    ["r_i_m", "v_i_mps", "C_i_o", "n_i", "sun_i", "omega_o"], ...
    orbit_truth_code(), [180 40 390 245], ...
    "Inputs: simulation time. Outputs: inertial orbit state, orbit frame DCM, Earth/Sun vectors, and instantaneous orbital rate.");

add_function_subsystem(model, "Attitude_Dynamics_Truth", ["t", "C_i_o", "omega_o", "T_total_prev_b"], ...
    ["q_true", "omega_true_b", "eul_true_ob_direct_deg"], ...
    attitude_dynamics_code(), [500 40 760 245], ...
    "Inputs: orbit frame and delayed total disturbance torque. Outputs: disturbance-driven truth attitude quaternion, body rate, and orbit-relative Euler angles.");

add_function_subsystem(model, "Disturbance_Torque_Eval", ...
    ["r_i_m", "v_i_mps", "q_true", "sun_i"], ...
    ["T_gg_raw_b_Nm", "T_srp_raw_b_Nm", "T_aero_raw_b_Nm", "T_mag_raw_b_Nm", "aero_chi", "rho_atm_kgpm3", "B_b_T"], ...
    disturbance_torque_code(), [860 40 1140 340], ...
    "Inputs: orbit state, truth attitude, and Sun vector. Outputs: raw disturbance torques and diagnostics.");

add_gain(model, "enable_T_gg", "attCfg.disturbance.enableGravityGradient", [1210 35 1270 75]);
add_gain(model, "enable_T_srp", "attCfg.disturbance.enableSolarPressure", [1210 85 1270 125]);
add_gain(model, "enable_T_aero", "attCfg.disturbance.enableAeroDrag", [1210 135 1270 175]);
add_gain(model, "enable_T_mag", "attCfg.disturbance.enableMagnetic", [1210 185 1270 225]);
add_block("simulink/Math Operations/Sum", model + "/T_total_sum", ...
    "Inputs", "++++", "Position", [1340 95 1385 175]);
add_block("simulink/Discrete/Unit Delay", model + "/T_total_delay", ...
    "InitialCondition", "[0;0;0]", ...
    "SampleTime", "attCfg.dtGyro", ...
    "Position", [1430 105 1490 145]);

add_norm_pair(model, "norm_T_gg", [1210 390 1290 435]);
add_norm_pair(model, "norm_T_srp", [1210 450 1290 495]);
add_norm_pair(model, "norm_T_aero", [1210 510 1290 555]);
add_norm_pair(model, "norm_T_mag", [1210 570 1290 615]);
add_norm_pair(model, "norm_T_total", [1210 630 1290 675]);
add_block("simulink/Signal Routing/Mux", model + "/T_norms_mux", ...
    "Inputs", "5", "Position", [1360 480 1390 610]);

add_function_subsystem(model, "Gyro_Sensor", ["t", "omega_true_b"], ...
    ["omega_gyro_b"], gyro_sensor_code(), [860 470 1040 570], ...
    "Inputs: truth body rate. Output: gyro measurement with repeatable noise.");

add_function_subsystem(model, "Sensor_TRIAD", ["t", "q_true", "n_i", "sun_i"], ...
    ["q_star", "valid_star", "q_sun_earth", "valid_sun_earth"], sensor_triad_code(), [860 620 1100 790], ...
    "Inputs: truth attitude and inertial reference vectors. Outputs: star-tracker and sun-earth TRIAD attitude measurements plus validity flags.");

add_function_subsystem(model, "Error_State_KF", ...
    ["t", "omega_gyro_b", "q_star", "valid_star", "q_sun_earth", "valid_sun_earth", "enable_star", "enable_sun_earth"], ...
    ["q_est", "P_diag", "mode_flags"], filter_code(), [1220 700 1470 940], ...
    "Inputs: gyro, absolute attitude measurements, validity flags, mode switches. Outputs: estimated inertial attitude quaternion, covariance diagonal, update flags.");

add_function_subsystem(model, "Euler_Output", ["C_i_o", "q_true", "q_est"], ...
    ["eul_true_ob_deg", "eul_est_ob_deg", "eul_resid_deg"], euler_output_code(), [1520 60 1760 220], ...
    "Inputs: orbit frame DCM and true/estimated quaternions. Outputs: body-to-orbit Euler angles and estimate residuals in degrees.");

% 姿态和轨道日志。
add_workspace_sink(model, "log_eul_true_ob_deg", "eul_true_ob_deg", [1880 40 2000 70]);
add_workspace_sink(model, "log_eul_est_ob_deg", "eul_est_ob_deg", [1880 90 2000 120]);
add_workspace_sink(model, "log_eul_resid_deg", "eul_resid_deg", [1880 140 2000 170]);
add_workspace_sink(model, "log_eul_true_direct_deg", "eul_true_ob_direct_deg", [1880 190 2000 220]);
add_workspace_sink(model, "log_r_i_m", "r_i_m", [420 300 520 330]);
add_workspace_sink(model, "log_v_i_mps", "v_i_mps", [420 350 520 380]);
add_workspace_sink(model, "log_q_true", "q_true", [1880 250 2000 280]);
add_workspace_sink(model, "log_q_est", "q_est", [1880 300 2000 330]);
add_workspace_sink(model, "log_omega_true_b", "omega_true_b", [1880 350 2000 380]);
add_workspace_sink(model, "log_P_diag", "P_diag", [1880 400 2000 430]);
add_workspace_sink(model, "log_mode_flags", "mode_flags", [1880 450 2000 480]);

% 扰动力矩日志。这里记录的是开关作用后的单项力矩。
add_workspace_sink(model, "log_T_gg_b_Nm", "T_gg_b_Nm", [1520 300 1640 330]);
add_workspace_sink(model, "log_T_srp_eq_b_Nm", "T_srp_eq_b_Nm", [1520 350 1640 380]);
add_workspace_sink(model, "log_T_aero_b_Nm", "T_aero_b_Nm", [1520 400 1640 430]);
add_workspace_sink(model, "log_T_mag_b_Nm", "T_mag_b_Nm", [1520 450 1640 480]);
add_workspace_sink(model, "log_T_total_b_Nm", "T_total_b_Nm", [1520 500 1640 530]);
add_workspace_sink(model, "log_T_norms_Nm", "T_norms_Nm", [1520 550 1640 580]);
add_workspace_sink(model, "log_aero_chi", "aero_chi", [1520 600 1640 630]);
add_workspace_sink(model, "log_rho_atm_kgpm3", "rho_atm_kgpm3", [1520 650 1640 680]);
add_workspace_sink(model, "log_B_b_T", "B_b_T", [1520 700 1640 730]);

add_block("simulink/Sinks/Scope", model + "/Euler_Angles_Scope", ...
    "Position", [1880 520 1940 580]);
add_block("simulink/Sinks/Scope", model + "/Euler_Residual_Scope", ...
    "Position", [1880 620 1940 680]);

connect_top_level(model);

Simulink.Annotation(model, "Attitude determination with disturbance-driven truth attitude: 50 Hz orbit/gyro/filter/dynamics/disturbance propagation, 10 Hz star-tracker and sun-earth measurement updates.");
save_system(model, modelFile);

run(fullfile(scriptDir, "update_orbit_model_rate.m"));
fprintf("Built %s\n", attitudeModelFile);

function add_gain(model, name, gainValue, pos)
add_block("simulink/Math Operations/Gain", model + "/" + name, ...
    "Gain", gainValue, ...
    "Position", pos);
end

function add_norm_pair(model, name, pos)
dotName = name + "_dot";
sqrtName = name + "_sqrt";
add_block("simulink/Math Operations/Dot Product", model + "/" + dotName, ...
    "Position", pos);
add_block("simulink/Math Operations/Sqrt", model + "/" + sqrtName, ...
    "Position", [pos(1)+100 pos(2) pos(3)+100 pos(4)]);
add_line(model, dotName + "/1", sqrtName + "/1", "autorouting", "on");
end

function add_function_subsystem(model, name, inputs, outputs, code, pos, description)
ss = model + "/" + name;
add_block("simulink/Ports & Subsystems/Subsystem", ss, "Position", pos);
Simulink.SubSystem.deleteContents(ss);

blockH = get_param(ss, "Handle");
set_param(blockH, "Description", description);

xIn = 30;
xFcn = 170;
xOut = 460;
y0 = 35;
dy = 45;

for k = 1:numel(inputs)
    add_block("simulink/Sources/In1", ss + "/" + inputs(k), ...
        "Position", [xIn y0+(k-1)*dy xIn+30 y0+20+(k-1)*dy]);
end

fcnPath = ss + "/Algorithm";
height = max(100, 25*max(numel(inputs), numel(outputs)));
add_block("simulink/User-Defined Functions/MATLAB Function", fcnPath, ...
    "Position", [xFcn y0 xFcn+170 y0+height]);
set_matlab_function_script(fcnPath, code);

for k = 1:numel(outputs)
    add_block("simulink/Sinks/Out1", ss + "/" + outputs(k), ...
        "Position", [xOut y0+(k-1)*dy xOut+30 y0+20+(k-1)*dy]);
end

for k = 1:numel(inputs)
    add_line(ss, inputs(k) + "/1", "Algorithm/" + k, "autorouting", "on");
end
for k = 1:numel(outputs)
    add_line(ss, "Algorithm/" + k, outputs(k) + "/1", "autorouting", "on");
end
end

function set_matlab_function_script(blockPath, code)
rt = sfroot;
chart = rt.find("-isa", "Stateflow.EMChart", "Path", char(blockPath));
chart.Script = code;
end

function add_workspace_sink(model, name, variableName, pos)
add_block("simulink/Sinks/To Workspace", model + "/" + name, ...
    "VariableName", variableName, ...
    "SaveFormat", "Timeseries", ...
    "Position", pos);
end

function connect_top_level(model)
add_line(model, "sim_time_s/1", "Orbit_Truth/1", "autorouting", "on");
add_line(model, "sim_time_s/1", "Attitude_Dynamics_Truth/1", "autorouting", "on");
add_line(model, "sim_time_s/1", "Gyro_Sensor/1", "autorouting", "on");
add_line(model, "sim_time_s/1", "Sensor_TRIAD/1", "autorouting", "on");
add_line(model, "sim_time_s/1", "Error_State_KF/1", "autorouting", "on");

add_line(model, "Orbit_Truth/3", "Attitude_Dynamics_Truth/2", "autorouting", "on");
add_line(model, "Orbit_Truth/6", "Attitude_Dynamics_Truth/3", "autorouting", "on");
add_line(model, "T_total_delay/1", "Attitude_Dynamics_Truth/4", "autorouting", "on");

% 扰动力矩评估模块输入：轨道状态、真实姿态和太阳方向。
add_line(model, "Orbit_Truth/1", "Disturbance_Torque_Eval/1", "autorouting", "on");
add_line(model, "Orbit_Truth/2", "Disturbance_Torque_Eval/2", "autorouting", "on");
add_line(model, "Attitude_Dynamics_Truth/1", "Disturbance_Torque_Eval/3", "autorouting", "on");
add_line(model, "Orbit_Truth/5", "Disturbance_Torque_Eval/4", "autorouting", "on");

% 各扰动力矩先乘开关，再进入合成力矩，方便单源或全关工况仿真。
add_line(model, "Disturbance_Torque_Eval/1", "enable_T_gg/1", "autorouting", "on");
add_line(model, "Disturbance_Torque_Eval/2", "enable_T_srp/1", "autorouting", "on");
add_line(model, "Disturbance_Torque_Eval/3", "enable_T_aero/1", "autorouting", "on");
add_line(model, "Disturbance_Torque_Eval/4", "enable_T_mag/1", "autorouting", "on");
add_line(model, "enable_T_gg/1", "T_total_sum/1", "autorouting", "on");
add_line(model, "enable_T_srp/1", "T_total_sum/2", "autorouting", "on");
add_line(model, "enable_T_aero/1", "T_total_sum/3", "autorouting", "on");
add_line(model, "enable_T_mag/1", "T_total_sum/4", "autorouting", "on");
add_line(model, "T_total_sum/1", "T_total_delay/1", "autorouting", "on");

% 记录各项力矩模长，用于后处理对比主导扰动源。
connect_norm(model, "enable_T_gg/1", "norm_T_gg", "T_norms_mux/1");
connect_norm(model, "enable_T_srp/1", "norm_T_srp", "T_norms_mux/2");
connect_norm(model, "enable_T_aero/1", "norm_T_aero", "T_norms_mux/3");
connect_norm(model, "enable_T_mag/1", "norm_T_mag", "T_norms_mux/4");
connect_norm(model, "T_total_sum/1", "norm_T_total", "T_norms_mux/5");

add_line(model, "Attitude_Dynamics_Truth/2", "Gyro_Sensor/2", "autorouting", "on");
add_line(model, "Attitude_Dynamics_Truth/1", "Sensor_TRIAD/2", "autorouting", "on");
add_line(model, "Orbit_Truth/4", "Sensor_TRIAD/3", "autorouting", "on");
add_line(model, "Orbit_Truth/5", "Sensor_TRIAD/4", "autorouting", "on");

add_line(model, "Gyro_Sensor/1", "Error_State_KF/2", "autorouting", "on");
add_line(model, "Sensor_TRIAD/1", "Error_State_KF/3", "autorouting", "on");
add_line(model, "Sensor_TRIAD/2", "Error_State_KF/4", "autorouting", "on");
add_line(model, "Sensor_TRIAD/3", "Error_State_KF/5", "autorouting", "on");
add_line(model, "Sensor_TRIAD/4", "Error_State_KF/6", "autorouting", "on");
add_line(model, "enable_star_tracker/1", "Error_State_KF/7", "autorouting", "on");
add_line(model, "enable_sun_earth/1", "Error_State_KF/8", "autorouting", "on");

add_line(model, "Orbit_Truth/3", "Euler_Output/1", "autorouting", "on");
add_line(model, "Attitude_Dynamics_Truth/1", "Euler_Output/2", "autorouting", "on");
add_line(model, "Error_State_KF/1", "Euler_Output/3", "autorouting", "on");

add_line(model, "Euler_Output/1", "log_eul_true_ob_deg/1", "autorouting", "on");
add_line(model, "Euler_Output/2", "log_eul_est_ob_deg/1", "autorouting", "on");
add_line(model, "Euler_Output/3", "log_eul_resid_deg/1", "autorouting", "on");
add_line(model, "Attitude_Dynamics_Truth/3", "log_eul_true_direct_deg/1", "autorouting", "on");
add_line(model, "Orbit_Truth/1", "log_r_i_m/1", "autorouting", "on");
add_line(model, "Orbit_Truth/2", "log_v_i_mps/1", "autorouting", "on");
add_line(model, "Attitude_Dynamics_Truth/1", "log_q_true/1", "autorouting", "on");
add_line(model, "Error_State_KF/1", "log_q_est/1", "autorouting", "on");
add_line(model, "Attitude_Dynamics_Truth/2", "log_omega_true_b/1", "autorouting", "on");
add_line(model, "Error_State_KF/2", "log_P_diag/1", "autorouting", "on");
add_line(model, "Error_State_KF/3", "log_mode_flags/1", "autorouting", "on");

% 三轴力矩日志：后处理统计峰值、RMS 和合成力矩对比图均使用这些信号。
add_line(model, "enable_T_gg/1", "log_T_gg_b_Nm/1", "autorouting", "on");
add_line(model, "enable_T_srp/1", "log_T_srp_eq_b_Nm/1", "autorouting", "on");
add_line(model, "enable_T_aero/1", "log_T_aero_b_Nm/1", "autorouting", "on");
add_line(model, "enable_T_mag/1", "log_T_mag_b_Nm/1", "autorouting", "on");
add_line(model, "T_total_sum/1", "log_T_total_b_Nm/1", "autorouting", "on");
add_line(model, "T_norms_mux/1", "log_T_norms_Nm/1", "autorouting", "on");
add_line(model, "Disturbance_Torque_Eval/5", "log_aero_chi/1", "autorouting", "on");
add_line(model, "Disturbance_Torque_Eval/6", "log_rho_atm_kgpm3/1", "autorouting", "on");
add_line(model, "Disturbance_Torque_Eval/7", "log_B_b_T/1", "autorouting", "on");

add_line(model, "Euler_Output/2", "Euler_Angles_Scope/1", "autorouting", "on");
add_line(model, "Euler_Output/3", "Euler_Residual_Scope/1", "autorouting", "on");
end

function connect_norm(model, src, normName, dst)
add_line(model, src, normName + "_dot/1", "autorouting", "on");
add_line(model, src, normName + "_dot/2", "autorouting", "on");
add_line(model, normName + "_sqrt/1", dst, "autorouting", "on");
end

function code = orbit_truth_code()
code = [
"function [r_i_m, v_i_mps, C_i_o, n_i, sun_i, omega_o] = fcn(t)" newline ...
"coder.extrinsic('ad_orbit_truth');" newline ...
"r_i_m = zeros(3,1); v_i_mps = zeros(3,1); C_i_o = zeros(9,1);" newline ...
"n_i = zeros(3,1); sun_i = zeros(3,1); omega_o = 0;" newline ...
"[r_i_m, v_i_mps, C_i_o, n_i, sun_i, omega_o] = ad_orbit_truth(t);" newline ...
"end"];
code = join(code, "");
end

function code = attitude_dynamics_code()
code = [
"function [q_true, omega_true_b, eul_true_ob_direct_deg] = fcn(t, C_i_o, omega_o, T_total_prev_b)" newline ...
"coder.extrinsic('ad_attitude_dynamics_truth');" newline ...
"q_true = zeros(4,1); omega_true_b = zeros(3,1); eul_true_ob_direct_deg = zeros(3,1);" newline ...
"[q_true, omega_true_b, eul_true_ob_direct_deg] = ad_attitude_dynamics_truth(t, C_i_o, omega_o, T_total_prev_b);" newline ...
"end"];
code = join(code, "");
end

function code = disturbance_torque_code()
code = [
"function [T_gg_raw_b_Nm, T_srp_raw_b_Nm, T_aero_raw_b_Nm, T_mag_raw_b_Nm, aero_chi, rho_atm_kgpm3, B_b_T] = fcn(r_i_m, v_i_mps, q_true, sun_i)" newline ...
"coder.extrinsic('ad_disturbance_torques');" newline ...
"T_gg_raw_b_Nm = zeros(3,1); T_srp_raw_b_Nm = zeros(3,1); T_aero_raw_b_Nm = zeros(3,1);" newline ...
"T_mag_raw_b_Nm = zeros(3,1); aero_chi = zeros(10,1); rho_atm_kgpm3 = 0; B_b_T = zeros(3,1);" newline ...
"[T_gg_raw_b_Nm, T_srp_raw_b_Nm, T_aero_raw_b_Nm, T_mag_raw_b_Nm, aero_chi, rho_atm_kgpm3, B_b_T] = ad_disturbance_torques(r_i_m, v_i_mps, q_true, sun_i);" newline ...
"end"];
code = join(code, "");
end

function code = gyro_sensor_code()
code = [
"function omega_gyro_b = fcn(t, omega_true_b)" newline ...
"coder.extrinsic('ad_gyro_sensor');" newline ...
"omega_gyro_b = zeros(3,1);" newline ...
"omega_gyro_b = ad_gyro_sensor(t, omega_true_b);" newline ...
"end"];
code = join(code, "");
end

function code = sensor_triad_code()
code = [
"function [q_star, valid_star, q_sun_earth, valid_sun_earth] = fcn(t, q_true, n_i, sun_i)" newline ...
"coder.extrinsic('ad_sensor_triad');" newline ...
"q_star = zeros(4,1); valid_star = 0; q_sun_earth = zeros(4,1); valid_sun_earth = 0;" newline ...
"[q_star, valid_star, q_sun_earth, valid_sun_earth] = ad_sensor_triad(t, q_true, n_i, sun_i);" newline ...
"end"];
code = join(code, "");
end

function code = filter_code()
code = [
"function [q_est, P_diag, mode_flags] = fcn(t, omega_gyro_b, q_star, valid_star, q_sun_earth, valid_sun_earth, enable_star, enable_sun_earth)" newline ...
"coder.extrinsic('ad_filter_step');" newline ...
"q_est = zeros(4,1); P_diag = zeros(3,1); mode_flags = zeros(4,1);" newline ...
"[q_est, P_diag, mode_flags] = ad_filter_step(t, omega_gyro_b, q_star, valid_star, q_sun_earth, valid_sun_earth, enable_star, enable_sun_earth);" newline ...
"end"];
code = join(code, "");
end

function code = euler_output_code()
code = [
"function [eul_true_ob_deg, eul_est_ob_deg, eul_resid_deg] = fcn(C_i_o, q_true, q_est)" newline ...
"coder.extrinsic('ad_euler_output');" newline ...
"eul_true_ob_deg = zeros(3,1); eul_est_ob_deg = zeros(3,1); eul_resid_deg = zeros(3,1);" newline ...
"[eul_true_ob_deg, eul_est_ob_deg, eul_resid_deg] = ad_euler_output(C_i_o, q_true, q_est);" newline ...
"end"];
code = join(code, "");
end
