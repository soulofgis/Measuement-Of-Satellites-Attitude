% Build the standalone attitude-control Simulink model.

scriptDir = fileparts(mfilename("fullpath"));
projectRoot = fileparts(scriptDir);
run(fullfile(scriptDir, "init_attitude_determination.m"));

model = "attitude_control_sim";
modelDir = fullfile(projectRoot, "models");
modelFile = fullfile(modelDir, model + ".slx");
attitudeControlModelFile = modelFile;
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
    "projectRoot=fileparts(fileparts(get_param(bdroot,'FileName'))); addpath(fullfile(projectRoot,'scripts','attitude_lib')); if ~evalin('base','exist(''attCfg'',''var'')'), run(fullfile(projectRoot,'scripts','init_attitude_determination.m')); end; ad_reset_filter;");

add_block("simulink/Sources/Clock", model + "/sim_time_s", "Position", [30 120 60 150]);
add_block("simulink/Sources/Constant", model + "/enable_star_tracker", ...
    "Value", "attCfg.enableStar", "Position", [30 570 130 600]);
add_block("simulink/Sources/Constant", model + "/enable_sun_earth", ...
    "Value", "attCfg.enableSunEarth", "Position", [30 620 130 650]);
add_block("simulink/Sources/Constant", model + "/use_estimated_feedback", ...
    "Value", "attCfg.control.useEstimatedFeedback", "Position", [1320 480 1420 510]);

add_function_subsystem(model, "Orbit_Truth", ["t"], ...
    ["r_i_m", "v_i_mps", "C_i_o", "n_i", "sun_i", "omega_o"], ...
    orbit_truth_code(), [180 40 390 245], ...
    "Orbit propagation and orbit-frame reference outputs.");

add_function_subsystem(model, "Attitude_Dynamics_Control_Truth", ...
    ["t", "C_i_o", "omega_o", "T_dist_prev_b", "hw_prev_b", "hwdot_prev_b"], ...
    ["q_true", "omega_true_b", "eul_true_ob_direct_deg"], ...
    attitude_control_dynamics_code(), [520 45 800 275], ...
    "Truth attitude dynamics with reaction-wheel angular-momentum coupling.");

add_function_subsystem(model, "Disturbance_Torque_Eval", ...
    ["r_i_m", "v_i_mps", "q_true", "sun_i"], ...
    ["T_gg_raw_b_Nm", "T_srp_raw_b_Nm", "T_aero_raw_b_Nm", "T_mag_raw_b_Nm", "aero_chi", "rho_atm_kgpm3", "B_b_T"], ...
    disturbance_torque_code(), [900 40 1180 340], ...
    "Local disturbance torque model: gravity-gradient, SRP, aero, magnetic.");

add_gain(model, "enable_T_gg", "attCfg.disturbance.enableGravityGradient", [1240 35 1300 75]);
add_gain(model, "enable_T_srp", "attCfg.disturbance.enableSolarPressure", [1240 85 1300 125]);
add_gain(model, "enable_T_aero", "attCfg.disturbance.enableAeroDrag", [1240 135 1300 175]);
add_gain(model, "enable_T_mag", "attCfg.disturbance.enableMagnetic", [1240 185 1300 225]);
add_block("simulink/Math Operations/Sum", model + "/T_dist_sum", ...
    "Inputs", "++++", "Position", [1360 95 1405 175]);
add_block("simulink/Discrete/Unit Delay", model + "/T_dist_delay", ...
    "InitialCondition", "[0;0;0]", ...
    "SampleTime", "attCfg.dtGyro", ...
    "Position", [1440 105 1500 145]);

add_function_subsystem(model, "Gyro_Sensor", ["t", "omega_true_b"], ...
    ["omega_gyro_b"], gyro_sensor_code(), [900 470 1080 570], ...
    "Gyro measurement with local sensor model.");

add_function_subsystem(model, "Sensor_TRIAD", ["t", "q_true", "n_i", "sun_i"], ...
    ["q_star", "valid_star", "q_sun_earth", "valid_sun_earth"], ...
    sensor_triad_code(), [900 620 1140 790], ...
    "Star-tracker and sun-earth TRIAD attitude measurements.");

add_function_subsystem(model, "Error_State_KF", ...
    ["t", "omega_gyro_b", "q_star", "valid_star", "q_sun_earth", "valid_sun_earth", "enable_star", "enable_sun_earth"], ...
    ["q_est", "P_diag", "mode_flags"], filter_code(), [1240 690 1490 930], ...
    "Local error-state Kalman filter for attitude estimation.");

add_function_subsystem(model, "Euler_Output", ["C_i_o", "q_true", "q_est"], ...
    ["eul_true_ob_deg", "eul_est_ob_deg", "eul_resid_deg"], ...
    euler_output_code(), [1180 370 1430 460], ...
    "Truth and estimated body-to-orbit Euler angles.");

add_function_subsystem(model, "Relative_Rate_Output", ...
    ["C_i_o", "q_true", "q_est", "omega_true_b", "omega_gyro_b", "omega_o"], ...
    ["omega_true_ob_b", "omega_est_ob_b", "omega_true_ob_b_degps", "omega_est_ob_b_degps"], ...
    relative_rate_code(), [1180 535 1450 660], ...
    "Body rate relative to orbit frame for truth and estimated feedback.");

add_feedback_subsystem(model, "Control_Feedback", [1510 390 1760 585]);
add_native_pd_subsystem(model, "Attitude_Controller_PD", [1830 410 2070 570]);
add_reaction_wheel_subsystem(model, "Reaction_Wheel_Assembly", [2150 380 2410 620]);
add_wheel_projection_subsystem(model, "Wheel_Body_Projection", [2500 390 2760 560]);

add_block("simulink/Discrete/Unit Delay", model + "/hw_body_delay", ...
    "InitialCondition", "[0;0;0]", ...
    "SampleTime", "attCfg.dtGyro", ...
    "Position", [2840 405 2900 445]);
add_block("simulink/Discrete/Unit Delay", model + "/hwdot_body_delay", ...
    "InitialCondition", "[0;0;0]", ...
    "SampleTime", "attCfg.dtGyro", ...
    "Position", [2840 495 2900 535]);

add_function_subsystem(model, "Wheel_Control_Torque", ...
    ["omega_true_b", "hw_b_Nms", "hwdot_b_Nm"], ...
    ["T_ctrl_b_Nm"], wheel_control_torque_code(), [2850 610 3070 710], ...
    "Effective body control torque produced by wheel angular momentum.");
add_block("simulink/Math Operations/Sum", model + "/T_body_sum", ...
    "Inputs", "++", "Position", [3150 570 3195 630]);

add_block("simulink/Signal Routing/Mux", model + "/control_stateout_mux", ...
    "Inputs", "2", "Position", [1840 650 1870 715]);

% Attitude, control, disturbance, and wheel logs.
add_workspace_sink(model, "log_eul_true_ob_deg", "eul_true_ob_deg", [1520 40 1640 70]);
add_workspace_sink(model, "log_eul_est_ob_deg", "eul_est_ob_deg", [1520 90 1640 120]);
add_workspace_sink(model, "log_eul_resid_deg", "eul_resid_deg", [1520 140 1640 170]);
add_workspace_sink(model, "log_eul_true_direct_deg", "eul_true_direct_deg", [1520 345 1640 375]);
add_workspace_sink(model, "log_eul_feedback_deg", "eul_feedback_deg", [1910 640 2030 670]);
add_workspace_sink(model, "log_omega_true_ob_b_degps", "omega_true_ob_b_degps", [1520 190 1640 220]);
add_workspace_sink(model, "log_omega_est_ob_b_degps", "omega_est_ob_b_degps", [1520 240 1640 270]);
add_workspace_sink(model, "log_omega_feedback_degps", "omega_feedback_degps", [1910 690 2030 720]);
add_workspace_sink(model, "log_control_stateout", "control_stateout", [1910 745 2030 775]);

add_workspace_sink(model, "log_T_dist_b_Nm", "T_dist_b_Nm", [1520 300 1640 330]);
add_workspace_sink(model, "log_T_cmd_b_Nm", "T_cmd_b_Nm", [2110 430 2230 460]);
add_workspace_sink(model, "log_T_ctrl_b_Nm", "T_ctrl_b_Nm", [3240 590 3360 620]);
add_workspace_sink(model, "log_T_body_b_Nm", "T_body_b_Nm", [3240 650 3360 680]);
add_workspace_sink(model, "log_hw_w_Nms", "hw_w_Nms", [2440 440 2560 470]);
add_workspace_sink(model, "log_hwdot_w_Nm", "hwdot_w_Nm", [2440 500 2560 530]);
add_workspace_sink(model, "log_hw_b_Nms", "hw_b_Nms", [2800 360 2920 390]);
add_workspace_sink(model, "log_hwdot_b_Nm", "hwdot_b_Nm", [2800 560 2920 590]);
add_workspace_sink(model, "log_wheel_sat_flag", "wheel_sat_flag", [2440 560 2560 590]);

add_workspace_sink(model, "log_q_true", "q_true", [1840 40 1960 70]);
add_workspace_sink(model, "log_q_est", "q_est", [1840 90 1960 120]);
add_workspace_sink(model, "log_omega_true_b", "omega_true_b", [1840 140 1960 170]);
add_workspace_sink(model, "log_omega_gyro_b", "omega_gyro_b", [1840 190 1960 220]);
add_workspace_sink(model, "log_P_diag", "P_diag", [1840 240 1960 270]);
add_workspace_sink(model, "log_mode_flags", "mode_flags", [1840 290 1960 320]);
add_workspace_sink(model, "log_aero_chi", "aero_chi", [1520 730 1640 760]);
add_workspace_sink(model, "log_rho_atm_kgpm3", "rho_atm_kgpm3", [1520 780 1640 810]);
add_workspace_sink(model, "log_B_b_T", "B_b_T", [1520 830 1640 860]);

add_block("simulink/Sinks/Scope", model + "/Euler_Feedback_Scope", ...
    "Position", [2070 650 2130 710]);
add_block("simulink/Sinks/Scope", model + "/Wheel_Momentum_Scope", ...
    "Position", [2940 360 3000 420]);

connect_top_level(model);
apply_top_level_layout(model);

Simulink.Annotation(model, "Standalone attitude-control simulation: local orbit/disturbance/measurement models plus reference-style PD control and four reaction wheels.");
save_system(model, modelFile);
fprintf("Built %s\n", attitudeControlModelFile);

function add_gain(model, name, gainValue, pos)
add_block("simulink/Math Operations/Gain", model + "/" + name, ...
    "Gain", gainValue, ...
    "Position", pos);
end

function add_function_subsystem(model, name, inputs, outputs, code, pos, description)
ss = model + "/" + name;
add_block("simulink/Ports & Subsystems/Subsystem", ss, "Position", pos);
Simulink.SubSystem.deleteContents(ss);

blockH = get_param(ss, "Handle");
set_param(blockH, "Description", description);

xIn = 30;
xFcn = 180;
xOut = 470;
y0 = 35;
dy = 45;

for k = 1:numel(inputs)
    add_block("simulink/Sources/In1", ss + "/" + inputs(k), ...
        "Position", [xIn y0+(k-1)*dy xIn+30 y0+20+(k-1)*dy]);
end

fcnPath = ss + "/Algorithm";
height = max(100, 25*max(numel(inputs), numel(outputs)));
add_block("simulink/User-Defined Functions/MATLAB Function", fcnPath, ...
    "Position", [xFcn y0 xFcn+180 y0+height]);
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

function add_feedback_subsystem(model, name, pos)
ss = model + "/" + name;
add_block("simulink/Ports & Subsystems/Subsystem", ss, "Position", pos);
Simulink.SubSystem.deleteContents(ss);

inputs = ["eul_true_ob_deg", "eul_est_ob_deg", "omega_true_ob_b", "omega_est_ob_b", "use_estimated"];
outputs = ["eul_error_rad", "omega_error_radps", "eul_feedback_deg", "omega_feedback_degps"];
add_inports(ss, inputs, 30, 35, 45);
add_outports(ss, outputs, 710, 35, 45);

add_block("simulink/Signal Routing/Switch", ss + "/select_eul_deg", ...
    "Threshold", "0.5", "Position", [180 45 230 115]);
add_block("simulink/Signal Routing/Switch", ss + "/select_rate_radps", ...
    "Threshold", "0.5", "Position", [180 185 230 255]);
add_block("simulink/Math Operations/Gain", ss + "/eul_deg_to_rad", ...
    "Gain", "pi/180", "Position", [285 55 345 95]);
add_block("simulink/Sources/Constant", ss + "/target_eul_rad", ...
    "Value", "deg2rad(attCfg.control.targetEulerObDeg)", ...
    "Position", [285 120 385 150]);
add_block("simulink/Math Operations/Sum", ss + "/eul_error_sum", ...
    "Inputs", "+-", "Position", [430 70 475 125]);
add_block("simulink/Sources/Constant", ss + "/target_rate_radps", ...
    "Value", "deg2rad(attCfg.control.targetOmegaObDegps)", ...
    "Position", [285 265 385 295]);
add_block("simulink/Math Operations/Sum", ss + "/rate_error_sum", ...
    "Inputs", "+-", "Position", [430 205 475 260]);
add_block("simulink/Math Operations/Gain", ss + "/rate_radps_to_degps", ...
    "Gain", "180/pi", "Position", [430 315 490 355]);

add_line(ss, "eul_est_ob_deg/1", "select_eul_deg/1", "autorouting", "on");
add_line(ss, "use_estimated/1", "select_eul_deg/2", "autorouting", "on");
add_line(ss, "eul_true_ob_deg/1", "select_eul_deg/3", "autorouting", "on");
add_line(ss, "omega_est_ob_b/1", "select_rate_radps/1", "autorouting", "on");
add_line(ss, "use_estimated/1", "select_rate_radps/2", "autorouting", "on");
add_line(ss, "omega_true_ob_b/1", "select_rate_radps/3", "autorouting", "on");

add_line(ss, "select_eul_deg/1", "eul_deg_to_rad/1", "autorouting", "on");
add_line(ss, "target_eul_rad/1", "eul_error_sum/1", "autorouting", "on");
add_line(ss, "eul_deg_to_rad/1", "eul_error_sum/2", "autorouting", "on");
add_line(ss, "target_rate_radps/1", "rate_error_sum/1", "autorouting", "on");
add_line(ss, "select_rate_radps/1", "rate_error_sum/2", "autorouting", "on");
add_line(ss, "select_rate_radps/1", "rate_radps_to_degps/1", "autorouting", "on");

add_line(ss, "eul_error_sum/1", "eul_error_rad/1", "autorouting", "on");
add_line(ss, "rate_error_sum/1", "omega_error_radps/1", "autorouting", "on");
add_line(ss, "select_eul_deg/1", "eul_feedback_deg/1", "autorouting", "on");
add_line(ss, "rate_radps_to_degps/1", "omega_feedback_degps/1", "autorouting", "on");
end

function add_native_pd_subsystem(model, name, pos)
ss = model + "/" + name;
add_block("simulink/Ports & Subsystems/Subsystem", ss, "Position", pos);
Simulink.SubSystem.deleteContents(ss);

add_inports(ss, ["eul_error_rad", "omega_error_radps"], 30, 55, 80);
add_outports(ss, ["T_cmd_b_Nm"], 700, 95, 45);
add_block("simulink/Signal Routing/Demux", ss + "/demux_eul_error", ...
    "Outputs", "3", "Position", [120 45 130 145]);
add_block("simulink/Signal Routing/Demux", ss + "/demux_rate_error", ...
    "Outputs", "3", "Position", [120 210 130 310]);
add_block("simulink/Signal Routing/Mux", ss + "/mux_T_cmd", ...
    "Inputs", "3", "Position", [610 110 640 210]);

add_line(ss, "eul_error_rad/1", "demux_eul_error/1", "autorouting", "on");
add_line(ss, "omega_error_radps/1", "demux_rate_error/1", "autorouting", "on");
add_line(ss, "mux_T_cmd/1", "T_cmd_b_Nm/1", "autorouting", "on");

for k = 1:3
    y = 55 + (k-1)*70;
    add_block("simulink/Math Operations/Gain", ss + "/Kp_axis_" + k, ...
        "Gain", "attCfg.control.KpDiag(" + k + ")", ...
        "Position", [210 y 275 y+30]);
    add_block("simulink/Math Operations/Gain", ss + "/Kd_axis_" + k, ...
        "Gain", "attCfg.control.KdDiag(" + k + ")", ...
        "Position", [210 y+190 275 y+220]);
    add_block("simulink/Math Operations/Sum", ss + "/sum_axis_" + k, ...
        "Inputs", "++", "Position", [410 y+40 455 y+95]);

    add_line(ss, "demux_eul_error/" + k, "Kp_axis_" + k + "/1", "autorouting", "on");
    add_line(ss, "demux_rate_error/" + k, "Kd_axis_" + k + "/1", "autorouting", "on");
    add_line(ss, "Kp_axis_" + k + "/1", "sum_axis_" + k + "/1", "autorouting", "on");
    add_line(ss, "Kd_axis_" + k + "/1", "sum_axis_" + k + "/2", "autorouting", "on");
    add_line(ss, "sum_axis_" + k + "/1", "mux_T_cmd/" + k, "autorouting", "on");
end
end

function add_reaction_wheel_subsystem(model, name, pos)
ss = model + "/" + name;
add_block("simulink/Ports & Subsystems/Subsystem", ss, "Position", pos);
Simulink.SubSystem.deleteContents(ss);

add_inports(ss, ["T_cmd_b_Nm"], 30, 160, 45);
add_outports(ss, ["hw_w_Nms", "hwdot_w_Nm", "wheel_sat_flag"], 900, 105, 70);
add_block("simulink/Sources/Constant", ss + "/neg_distribution_matrix", ...
    "Value", "-attCfg.control.wheelDistribution", ...
    "Position", [115 120 235 170]);
add_block("simulink/Math Operations/Product", ss + "/wheel_cmd_distribution", ...
    "Inputs", "2", ...
    "Multiplication", "Matrix(*)", ...
    "Position", [290 130 355 190]);
add_block("simulink/Signal Routing/Demux", ss + "/demux_wheel_cmd", ...
    "Outputs", "4", "Position", [415 100 425 240]);
add_block("simulink/Signal Routing/Mux", ss + "/mux_hw", ...
    "Inputs", "4", "Position", [785 55 815 175]);
add_block("simulink/Signal Routing/Mux", ss + "/mux_hwdot", ...
    "Inputs", "4", "Position", [785 230 815 350]);
add_block("simulink/Signal Routing/Mux", ss + "/mux_sat", ...
    "Inputs", "4", "Position", [785 405 815 525]);

add_line(ss, "neg_distribution_matrix/1", "wheel_cmd_distribution/1", "autorouting", "on");
add_line(ss, "T_cmd_b_Nm/1", "wheel_cmd_distribution/2", "autorouting", "on");
add_line(ss, "wheel_cmd_distribution/1", "demux_wheel_cmd/1", "autorouting", "on");
add_line(ss, "mux_hw/1", "hw_w_Nms/1", "autorouting", "on");
add_line(ss, "mux_hwdot/1", "hwdot_w_Nm/1", "autorouting", "on");
add_line(ss, "mux_sat/1", "wheel_sat_flag/1", "autorouting", "on");

for wheel = 1:4
    y = 40 + (wheel-1)*130;
    add_block("simulink/Discontinuities/Saturation", ss + "/wheel_" + wheel + "_torque_sat", ...
        "UpperLimit", "attCfg.control.wheelMaxTorque", ...
        "LowerLimit", "-attCfg.control.wheelMaxTorque", ...
        "Position", [485 y+40 540 y+70]);
    add_block("simulink/Discrete/Discrete Transfer Fcn", ss + "/wheel_" + wheel + "_first_order", ...
        "Numerator", "1-exp(-attCfg.dtGyro/attCfg.control.wheelTimeConstant)", ...
        "Denominator", "[1 -exp(-attCfg.dtGyro/attCfg.control.wheelTimeConstant)]", ...
        "SampleTime", "attCfg.dtGyro", ...
        "Position", [585 y+35 670 y+75]);
    add_block("simulink/Discrete/Discrete-Time Integrator", ss + "/wheel_" + wheel + "_momentum", ...
        "InitialCondition", "attCfg.control.wheelInitialMomentum(" + wheel + ")", ...
        "SampleTime", "attCfg.dtGyro", ...
        "LimitOutput", "on", ...
        "UpperSaturationLimit", "attCfg.control.wheelMaxMomentum", ...
        "LowerSaturationLimit", "-attCfg.control.wheelMaxMomentum", ...
        "Position", [710 y+25 775 y+75]);
    add_block("simulink/Math Operations/Abs", ss + "/wheel_" + wheel + "_abs_cmd", ...
        "Position", [485 y+82 530 y+112]);
    add_block("simulink/Sources/Constant", ss + "/wheel_" + wheel + "_max_torque", ...
        "Value", "attCfg.control.wheelMaxTorque", ...
        "Position", [555 y+105 620 y+130]);
    add_block("simulink/Logic and Bit Operations/Relational Operator", ss + "/wheel_" + wheel + "_sat_flag", ...
        "Operator", ">=", ...
        "Position", [665 y+95 715 y+130]);

    add_line(ss, "demux_wheel_cmd/" + wheel, "wheel_" + wheel + "_torque_sat/1", "autorouting", "on");
    add_line(ss, "demux_wheel_cmd/" + wheel, "wheel_" + wheel + "_abs_cmd/1", "autorouting", "on");
    add_line(ss, "wheel_" + wheel + "_torque_sat/1", "wheel_" + wheel + "_first_order/1", "autorouting", "on");
    add_line(ss, "wheel_" + wheel + "_first_order/1", "wheel_" + wheel + "_momentum/1", "autorouting", "on");
    add_line(ss, "wheel_" + wheel + "_momentum/1", "mux_hw/" + wheel, "autorouting", "on");
    add_line(ss, "wheel_" + wheel + "_first_order/1", "mux_hwdot/" + wheel, "autorouting", "on");
    add_line(ss, "wheel_" + wheel + "_abs_cmd/1", "wheel_" + wheel + "_sat_flag/1", "autorouting", "on");
    add_line(ss, "wheel_" + wheel + "_max_torque/1", "wheel_" + wheel + "_sat_flag/2", "autorouting", "on");
    add_line(ss, "wheel_" + wheel + "_sat_flag/1", "mux_sat/" + wheel, "autorouting", "on");
end
end

function add_wheel_projection_subsystem(model, name, pos)
ss = model + "/" + name;
add_block("simulink/Ports & Subsystems/Subsystem", ss, "Position", pos);
Simulink.SubSystem.deleteContents(ss);

add_inports(ss, ["hw_w_Nms", "hwdot_w_Nm"], 30, 80, 150);
add_outports(ss, ["hw_b_Nms", "hwdot_b_Nm"], 560, 95, 150);

add_block("simulink/Sources/Constant", ss + "/wheel_install_matrix", ...
    "Value", "attCfg.control.wheelInstallMatrix", ...
    "Position", [140 55 260 105]);
add_block("simulink/Math Operations/Product", ss + "/project_hw_to_body", ...
    "Inputs", "2", ...
    "Multiplication", "Matrix(*)", ...
    "Position", [340 80 410 130]);
add_block("simulink/Math Operations/Product", ss + "/project_hwdot_to_body", ...
    "Inputs", "2", ...
    "Multiplication", "Matrix(*)", ...
    "Position", [340 230 410 280]);

add_line(ss, "wheel_install_matrix/1", "project_hw_to_body/1", "autorouting", "on");
add_line(ss, "hw_w_Nms/1", "project_hw_to_body/2", "autorouting", "on");
add_line(ss, "wheel_install_matrix/1", "project_hwdot_to_body/1", "autorouting", "on");
add_line(ss, "hwdot_w_Nm/1", "project_hwdot_to_body/2", "autorouting", "on");
add_line(ss, "project_hw_to_body/1", "hw_b_Nms/1", "autorouting", "on");
add_line(ss, "project_hwdot_to_body/1", "hwdot_b_Nm/1", "autorouting", "on");
end

function add_inports(ss, names, x, y0, dy)
for k = 1:numel(names)
    add_block("simulink/Sources/In1", ss + "/" + names(k), ...
        "Position", [x y0+(k-1)*dy x+30 y0+20+(k-1)*dy]);
end
end

function add_outports(ss, names, x, y0, dy)
for k = 1:numel(names)
    add_block("simulink/Sinks/Out1", ss + "/" + names(k), ...
        "Position", [x y0+(k-1)*dy x+30 y0+20+(k-1)*dy]);
end
end

function apply_top_level_layout(model)
%APPLY_TOP_LEVEL_LAYOUT Separate disturbance, measurement, and control zones.
add_area(model, "Disturbance_Torque_Area", "扰动力矩仿真区域", ...
    [40 25 3540 395], "cyan");
add_area(model, "Attitude_Measurement_Area", "姿态测量与滤波仿真区域", ...
    [40 430 3540 895], "green");
add_area(model, "Wheel_Control_Area", "飞轮姿态控制区域", ...
    [40 930 3540 1345], "yellow");

set_block_position(model, "sim_time_s", [80 535 110 565]);
set_block_position(model, "Orbit_Truth", [180 120 410 335]);
set_block_position(model, "Attitude_Dynamics_Control_Truth", [500 505 790 755]);

% Disturbance torque area.
set_block_position(model, "Disturbance_Torque_Eval", [880 80 1160 355]);
set_block_position(model, "enable_T_gg", [1225 75 1290 115]);
set_block_position(model, "enable_T_srp", [1225 130 1290 170]);
set_block_position(model, "enable_T_aero", [1225 185 1290 225]);
set_block_position(model, "enable_T_mag", [1225 240 1290 280]);
set_block_position(model, "T_dist_sum", [1370 145 1420 245]);
set_block_position(model, "T_dist_delay", [1495 165 1565 205]);
set_block_position(model, "log_T_dist_b_Nm", [1680 120 1810 150]);
set_block_position(model, "log_aero_chi", [1680 180 1810 210]);
set_block_position(model, "log_rho_atm_kgpm3", [1680 240 1810 270]);
set_block_position(model, "log_B_b_T", [1680 300 1810 330]);

% Attitude measurement and filtering area.
set_block_position(model, "enable_star_tracker", [80 610 190 640]);
set_block_position(model, "enable_sun_earth", [80 665 190 695]);
set_block_position(model, "Gyro_Sensor", [880 500 1075 600]);
set_block_position(model, "Sensor_TRIAD", [880 650 1140 830]);
set_block_position(model, "Error_State_KF", [1230 635 1500 865]);
set_block_position(model, "Euler_Output", [1630 485 1880 590]);
set_block_position(model, "Relative_Rate_Output", [1630 655 1900 790]);
set_block_position(model, "use_estimated_feedback", [1990 500 2110 530]);
set_block_position(model, "Control_Feedback", [2010 605 2260 790]);
set_block_position(model, "control_stateout_mux", [2335 690 2370 755]);
set_block_position(model, "Euler_Feedback_Scope", [2470 650 2535 710]);
set_block_position(model, "log_eul_true_ob_deg", [2650 480 2790 510]);
set_block_position(model, "log_eul_est_ob_deg", [2650 525 2790 555]);
set_block_position(model, "log_eul_resid_deg", [2650 570 2790 600]);
set_block_position(model, "log_eul_true_direct_deg", [2650 615 2790 645]);
set_block_position(model, "log_eul_feedback_deg", [2650 660 2790 690]);
set_block_position(model, "log_omega_true_ob_b_degps", [2890 480 3050 510]);
set_block_position(model, "log_omega_est_ob_b_degps", [2890 525 3050 555]);
set_block_position(model, "log_omega_feedback_degps", [2890 570 3050 600]);
set_block_position(model, "log_control_stateout", [2890 660 3050 690]);
set_block_position(model, "log_q_true", [3130 480 3260 510]);
set_block_position(model, "log_q_est", [3130 525 3260 555]);
set_block_position(model, "log_omega_true_b", [3130 570 3260 600]);
set_block_position(model, "log_omega_gyro_b", [3130 615 3260 645]);
set_block_position(model, "log_P_diag", [3130 660 3260 690]);
set_block_position(model, "log_mode_flags", [3130 705 3260 735]);

% Wheel control area.
set_block_position(model, "Attitude_Controller_PD", [800 1010 1040 1170]);
set_block_position(model, "Reaction_Wheel_Assembly", [1150 985 1410 1225]);
set_block_position(model, "Wheel_Body_Projection", [1510 1010 1770 1180]);
set_block_position(model, "hw_body_delay", [1875 1025 1945 1065]);
set_block_position(model, "hwdot_body_delay", [1875 1125 1945 1165]);
set_block_position(model, "Wheel_Control_Torque", [2050 1080 2280 1180]);
set_block_position(model, "T_body_sum", [2390 1100 2445 1160]);
set_block_position(model, "Wheel_Momentum_Scope", [1975 980 2040 1040]);
set_block_position(model, "log_T_cmd_b_Nm", [2550 980 2680 1010]);
set_block_position(model, "log_hw_w_Nms", [2550 1030 2680 1060]);
set_block_position(model, "log_hwdot_w_Nm", [2550 1080 2680 1110]);
set_block_position(model, "log_hw_b_Nms", [2550 1130 2680 1160]);
set_block_position(model, "log_hwdot_b_Nm", [2550 1180 2680 1210]);
set_block_position(model, "log_wheel_sat_flag", [2550 1230 2680 1260]);
set_block_position(model, "log_T_ctrl_b_Nm", [2790 1030 2920 1060]);
set_block_position(model, "log_T_body_b_Nm", [2790 1100 2920 1130]);
end

function add_area(model, name, label, pos, colorName)
areaPath = model + "/" + name;
if ~isempty(find_system(model, "SearchDepth", 1, "Name", char(name)))
    delete_block(areaPath);
end
add_block("built-in/Area", areaPath, ...
    "Position", pos, ...
    "Text", label, ...
    "BackgroundColor", colorName, ...
    "FontSize", "18", ...
    "FontWeight", "bold", ...
    "HorizontalAlignment", "center", ...
    "VerticalAlignment", "bottom");
end

function set_block_position(model, name, pos)
blockPath = model + "/" + name;
if ~isempty(find_system(model, "SearchDepth", 1, "Name", char(name)))
    set_param(blockPath, "Position", pos);
end
end

function connect_top_level(model)
add_line(model, "sim_time_s/1", "Orbit_Truth/1", "autorouting", "on");
add_line(model, "sim_time_s/1", "Attitude_Dynamics_Control_Truth/1", "autorouting", "on");
add_line(model, "sim_time_s/1", "Gyro_Sensor/1", "autorouting", "on");
add_line(model, "sim_time_s/1", "Sensor_TRIAD/1", "autorouting", "on");
add_line(model, "sim_time_s/1", "Error_State_KF/1", "autorouting", "on");

add_line(model, "Orbit_Truth/3", "Attitude_Dynamics_Control_Truth/2", "autorouting", "on");
add_line(model, "Orbit_Truth/6", "Attitude_Dynamics_Control_Truth/3", "autorouting", "on");
add_line(model, "T_dist_delay/1", "Attitude_Dynamics_Control_Truth/4", "autorouting", "on");
add_line(model, "hw_body_delay/1", "Attitude_Dynamics_Control_Truth/5", "autorouting", "on");
add_line(model, "hwdot_body_delay/1", "Attitude_Dynamics_Control_Truth/6", "autorouting", "on");

add_line(model, "Orbit_Truth/1", "Disturbance_Torque_Eval/1", "autorouting", "on");
add_line(model, "Orbit_Truth/2", "Disturbance_Torque_Eval/2", "autorouting", "on");
add_line(model, "Attitude_Dynamics_Control_Truth/1", "Disturbance_Torque_Eval/3", "autorouting", "on");
add_line(model, "Orbit_Truth/5", "Disturbance_Torque_Eval/4", "autorouting", "on");
add_line(model, "Disturbance_Torque_Eval/1", "enable_T_gg/1", "autorouting", "on");
add_line(model, "Disturbance_Torque_Eval/2", "enable_T_srp/1", "autorouting", "on");
add_line(model, "Disturbance_Torque_Eval/3", "enable_T_aero/1", "autorouting", "on");
add_line(model, "Disturbance_Torque_Eval/4", "enable_T_mag/1", "autorouting", "on");
add_line(model, "enable_T_gg/1", "T_dist_sum/1", "autorouting", "on");
add_line(model, "enable_T_srp/1", "T_dist_sum/2", "autorouting", "on");
add_line(model, "enable_T_aero/1", "T_dist_sum/3", "autorouting", "on");
add_line(model, "enable_T_mag/1", "T_dist_sum/4", "autorouting", "on");
add_line(model, "T_dist_sum/1", "T_dist_delay/1", "autorouting", "on");

add_line(model, "Attitude_Dynamics_Control_Truth/2", "Gyro_Sensor/2", "autorouting", "on");
add_line(model, "Attitude_Dynamics_Control_Truth/1", "Sensor_TRIAD/2", "autorouting", "on");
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
add_line(model, "Attitude_Dynamics_Control_Truth/1", "Euler_Output/2", "autorouting", "on");
add_line(model, "Error_State_KF/1", "Euler_Output/3", "autorouting", "on");
add_line(model, "Orbit_Truth/3", "Relative_Rate_Output/1", "autorouting", "on");
add_line(model, "Attitude_Dynamics_Control_Truth/1", "Relative_Rate_Output/2", "autorouting", "on");
add_line(model, "Error_State_KF/1", "Relative_Rate_Output/3", "autorouting", "on");
add_line(model, "Attitude_Dynamics_Control_Truth/2", "Relative_Rate_Output/4", "autorouting", "on");
add_line(model, "Gyro_Sensor/1", "Relative_Rate_Output/5", "autorouting", "on");
add_line(model, "Orbit_Truth/6", "Relative_Rate_Output/6", "autorouting", "on");

add_line(model, "Euler_Output/1", "Control_Feedback/1", "autorouting", "on");
add_line(model, "Euler_Output/2", "Control_Feedback/2", "autorouting", "on");
add_line(model, "Relative_Rate_Output/1", "Control_Feedback/3", "autorouting", "on");
add_line(model, "Relative_Rate_Output/2", "Control_Feedback/4", "autorouting", "on");
add_line(model, "use_estimated_feedback/1", "Control_Feedback/5", "autorouting", "on");
add_line(model, "Control_Feedback/1", "Attitude_Controller_PD/1", "autorouting", "on");
add_line(model, "Control_Feedback/2", "Attitude_Controller_PD/2", "autorouting", "on");
add_line(model, "Attitude_Controller_PD/1", "Reaction_Wheel_Assembly/1", "autorouting", "on");
add_line(model, "Reaction_Wheel_Assembly/1", "Wheel_Body_Projection/1", "autorouting", "on");
add_line(model, "Reaction_Wheel_Assembly/2", "Wheel_Body_Projection/2", "autorouting", "on");
add_line(model, "Wheel_Body_Projection/1", "hw_body_delay/1", "autorouting", "on");
add_line(model, "Wheel_Body_Projection/2", "hwdot_body_delay/1", "autorouting", "on");

add_line(model, "Attitude_Dynamics_Control_Truth/2", "Wheel_Control_Torque/1", "autorouting", "on");
add_line(model, "Wheel_Body_Projection/1", "Wheel_Control_Torque/2", "autorouting", "on");
add_line(model, "Wheel_Body_Projection/2", "Wheel_Control_Torque/3", "autorouting", "on");
add_line(model, "T_dist_sum/1", "T_body_sum/1", "autorouting", "on");
add_line(model, "Wheel_Control_Torque/1", "T_body_sum/2", "autorouting", "on");

add_line(model, "Control_Feedback/3", "control_stateout_mux/1", "autorouting", "on");
add_line(model, "Control_Feedback/4", "control_stateout_mux/2", "autorouting", "on");

% Log connections.
add_line(model, "Euler_Output/1", "log_eul_true_ob_deg/1", "autorouting", "on");
add_line(model, "Euler_Output/2", "log_eul_est_ob_deg/1", "autorouting", "on");
add_line(model, "Euler_Output/3", "log_eul_resid_deg/1", "autorouting", "on");
add_line(model, "Attitude_Dynamics_Control_Truth/3", "log_eul_true_direct_deg/1", "autorouting", "on");
add_line(model, "Control_Feedback/3", "log_eul_feedback_deg/1", "autorouting", "on");
add_line(model, "Relative_Rate_Output/3", "log_omega_true_ob_b_degps/1", "autorouting", "on");
add_line(model, "Relative_Rate_Output/4", "log_omega_est_ob_b_degps/1", "autorouting", "on");
add_line(model, "Control_Feedback/4", "log_omega_feedback_degps/1", "autorouting", "on");
add_line(model, "control_stateout_mux/1", "log_control_stateout/1", "autorouting", "on");
add_line(model, "T_dist_sum/1", "log_T_dist_b_Nm/1", "autorouting", "on");
add_line(model, "Attitude_Controller_PD/1", "log_T_cmd_b_Nm/1", "autorouting", "on");
add_line(model, "Wheel_Control_Torque/1", "log_T_ctrl_b_Nm/1", "autorouting", "on");
add_line(model, "T_body_sum/1", "log_T_body_b_Nm/1", "autorouting", "on");
add_line(model, "Reaction_Wheel_Assembly/1", "log_hw_w_Nms/1", "autorouting", "on");
add_line(model, "Reaction_Wheel_Assembly/2", "log_hwdot_w_Nm/1", "autorouting", "on");
add_line(model, "Wheel_Body_Projection/1", "log_hw_b_Nms/1", "autorouting", "on");
add_line(model, "Wheel_Body_Projection/2", "log_hwdot_b_Nm/1", "autorouting", "on");
add_line(model, "Reaction_Wheel_Assembly/3", "log_wheel_sat_flag/1", "autorouting", "on");
add_line(model, "Attitude_Dynamics_Control_Truth/1", "log_q_true/1", "autorouting", "on");
add_line(model, "Error_State_KF/1", "log_q_est/1", "autorouting", "on");
add_line(model, "Attitude_Dynamics_Control_Truth/2", "log_omega_true_b/1", "autorouting", "on");
add_line(model, "Gyro_Sensor/1", "log_omega_gyro_b/1", "autorouting", "on");
add_line(model, "Error_State_KF/2", "log_P_diag/1", "autorouting", "on");
add_line(model, "Error_State_KF/3", "log_mode_flags/1", "autorouting", "on");
add_line(model, "Disturbance_Torque_Eval/5", "log_aero_chi/1", "autorouting", "on");
add_line(model, "Disturbance_Torque_Eval/6", "log_rho_atm_kgpm3/1", "autorouting", "on");
add_line(model, "Disturbance_Torque_Eval/7", "log_B_b_T/1", "autorouting", "on");
add_line(model, "Control_Feedback/3", "Euler_Feedback_Scope/1", "autorouting", "on");
add_line(model, "Wheel_Body_Projection/1", "Wheel_Momentum_Scope/1", "autorouting", "on");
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

function code = attitude_control_dynamics_code()
code = [
"function [q_true, omega_true_b, eul_true_ob_direct_deg] = fcn(t, C_i_o, omega_o, T_dist_prev_b, hw_prev_b, hwdot_prev_b)" newline ...
"coder.extrinsic('ad_attitude_dynamics_control_truth');" newline ...
"q_true = zeros(4,1); omega_true_b = zeros(3,1); eul_true_ob_direct_deg = zeros(3,1);" newline ...
"[q_true, omega_true_b, eul_true_ob_direct_deg] = ad_attitude_dynamics_control_truth(t, C_i_o, omega_o, T_dist_prev_b, hw_prev_b, hwdot_prev_b);" newline ...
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

function code = relative_rate_code()
code = [
"function [omega_true_ob_b, omega_est_ob_b, omega_true_ob_b_degps, omega_est_ob_b_degps] = fcn(C_i_o, q_true, q_est, omega_true_b, omega_gyro_b, omega_o)" newline ...
"coder.extrinsic('ad_relative_rate_output');" newline ...
"omega_true_ob_b = zeros(3,1); omega_est_ob_b = zeros(3,1);" newline ...
"omega_true_ob_b_degps = zeros(3,1); omega_est_ob_b_degps = zeros(3,1);" newline ...
"[omega_true_ob_b, omega_est_ob_b, omega_true_ob_b_degps, omega_est_ob_b_degps] = ad_relative_rate_output(C_i_o, q_true, q_est, omega_true_b, omega_gyro_b, omega_o);" newline ...
"end"];
code = join(code, "");
end

function code = wheel_control_torque_code()
code = [
"function T_ctrl_b_Nm = fcn(omega_true_b, hw_b_Nms, hwdot_b_Nm)" newline ...
"coder.extrinsic('ad_wheel_control_torque');" newline ...
"T_ctrl_b_Nm = zeros(3,1);" newline ...
"T_ctrl_b_Nm = ad_wheel_control_torque(omega_true_b, hw_b_Nms, hwdot_b_Nm);" newline ...
"end"];
code = join(code, "");
end
