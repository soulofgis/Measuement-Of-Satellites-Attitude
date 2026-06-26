function summaryTable = ad_plot_control_results(out, outputDir, scenarioName, cfg)
%AD_PLOT_CONTROL_RESULTS Plot attitude-control outputs and write metrics.

if nargin < 2
    outputDir = "";
end
if nargin < 3
    scenarioName = "control";
end
if nargin < 4
    cfg = ad_config();
end

tolDeg = cfg.control.eulerToleranceDeg;
settleTime = cfg.control.settlingTimeRequirement;
axisNames = ["Roll"; "Pitch"; "Yaw"];

eulTrue = out.get("eul_true_ob_deg");
eulFeedback = out.get("eul_feedback_deg");
omegaFeedback = out.get("omega_feedback_degps");

t = eulFeedback.Time;
eulFeedbackData = signal_matrix(eulFeedback.Data, 3);
eulTrueData = signal_matrix(eulTrue.Data, 3);
omegaFeedbackData = signal_matrix(omegaFeedback.Data, 3);

idxSettle = t >= settleTime;
if any(idxSettle)
    maxAbsAfterSettle = max(abs(eulFeedbackData(idxSettle,:)), [], 1).';
else
    maxAbsAfterSettle = nan(3,1);
end
finalEuler = eulFeedbackData(end,:).';
pass = maxAbsAfterSettle <= tolDeg;
summaryTable = table(repmat(string(scenarioName), 3, 1), axisNames, ...
    maxAbsAfterSettle, finalEuler, pass, ...
    'VariableNames', ["Scenario", "Axis", "MaxAbsAfter80sDeg", "FinalDeg", "Pass"]);

if strlength(string(outputDir)) > 0
    if ~isfolder(outputDir)
        mkdir(outputDir);
    end
    writetable(summaryTable, fullfile(outputDir, "control_performance_summary.csv"));
end

fig = figure("Name", scenarioName + " Euler angles");
tiledlayout(3, 1);
for k = 1:3
    nexttile;
    plot(t, eulTrueData(:,k), "k", "LineWidth", 1.0);
    hold on;
    plot(t, eulFeedbackData(:,k), "b--", "LineWidth", 1.0);
    yline(tolDeg, "r:", "LineWidth", 0.8);
    yline(-tolDeg, "r:", "LineWidth", 0.8);
    xline(settleTime, "m:", "LineWidth", 0.8);
    grid on;
    ylabel(axisNames(k) + " (deg)");
    if k == 1
        legend("True", "Feedback", "+/- tolerance", "Location", "best");
    end
end
xlabel("Time (s)");
save_figure_if_requested(fig, outputDir, scenarioName + "_euler_angles.png");

fig = figure("Name", scenarioName + " relative body rate");
tiledlayout(3, 1);
for k = 1:3
    nexttile;
    plot(omegaFeedback.Time, omegaFeedbackData(:,k), "LineWidth", 1.0);
    grid on;
    ylabel("\omega_" + k + " (deg/s)");
end
xlabel("Time (s)");
save_figure_if_requested(fig, outputDir, scenarioName + "_relative_rate.png");

plot_vector_if_present(out, "T_dist_b_Nm", "Disturbance torque (N m)", outputDir, scenarioName + "_disturbance_torque.png");
plot_vector_if_present(out, "T_cmd_b_Nm", "PD command torque (N m)", outputDir, scenarioName + "_pd_command_torque.png");
plot_vector_if_present(out, "T_ctrl_b_Nm", "Wheel body torque (N m)", outputDir, scenarioName + "_wheel_control_torque.png");
plot_vector_if_present(out, "T_body_b_Nm", "Effective body torque (N m)", outputDir, scenarioName + "_body_torque.png");
plot_vector_if_present(out, "hw_w_Nms", "Wheel momentum (N m s)", outputDir, scenarioName + "_wheel_momentum.png");
plot_vector_if_present(out, "hwdot_w_Nm", "Wheel torque (N m)", outputDir, scenarioName + "_wheel_torque.png");
plot_vector_if_present(out, "wheel_sat_flag", "Wheel saturation flag", outputDir, scenarioName + "_wheel_saturation.png");
end

function plot_vector_if_present(out, signalName, yLabelText, outputDir, fileName)
if ~has_sim_output(out, signalName)
    return;
end
sig = out.get(signalName);
data = signal_matrix(sig.Data, []);
fig = figure("Name", signalName);
plot(sig.Time, data, "LineWidth", 1.0);
grid on;
xlabel("Time (s)");
ylabel(yLabelText);
save_figure_if_requested(fig, outputDir, fileName);
end

function mat = signal_matrix(data, nCols)
data = squeeze(data);
if isvector(data)
    mat = data(:);
    return;
end
if isempty(nCols)
    if size(data, 1) <= size(data, 2)
        mat = data.';
    else
        mat = data;
    end
elseif size(data, 1) == nCols
    mat = data.';
elseif size(data, 2) == nCols
    mat = data;
else
    mat = reshape(data, [], nCols);
end
end

function tf = has_sim_output(out, name)
try
    sig = out.get(name);
    tf = ~isempty(sig);
catch
    tf = false;
end
end

function save_figure_if_requested(fig, outputDir, fileName)
if strlength(string(outputDir)) == 0
    return;
end
if ~isfolder(outputDir)
    mkdir(outputDir);
end
exportgraphics(fig, fullfile(outputDir, fileName), "Resolution", 200);
end
