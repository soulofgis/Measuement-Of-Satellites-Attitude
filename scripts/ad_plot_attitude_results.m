function ad_plot_attitude_results(out, outputDir)
%AD_PLOT_ATTITUDE_RESULTS Plot attitude determination outputs.

if nargin < 2
    outputDir = "";
end

trueSig = out.get("eul_true_ob_deg");
estSig = out.get("eul_est_ob_deg");
resSig = out.get("eul_resid_deg");

axisNames = ["Roll", "Pitch", "Yaw"];
axisTags = ["x", "y", "z"];

fig = figure("Name", "Body relative to orbit Euler angles");
tiledlayout(3, 1);
for k = 1:3
    nexttile;
    plot(trueSig.Time, signal_component(trueSig.Data, k), "k", "LineWidth", 1.0);
    hold on;
    plot(estSig.Time, signal_component(estSig.Data, k), "b--", "LineWidth", 1.0);
    grid on;
    ylabel(axisNames(k) + " (deg)");
    if k == 1
        legend("True", "Estimated", "Location", "best");
    end
end
xlabel("Time (s)");
save_figure_if_requested(fig, outputDir, "attitude_euler_true_est.png");

fig = figure("Name", "Estimated Euler residuals");
tiledlayout(3, 1);
for k = 1:3
    nexttile;
    plot(resSig.Time, signal_component(resSig.Data, k), "r", "LineWidth", 1.0);
    grid on;
    ylabel(axisNames(k) + " residual (deg)");
end
xlabel("Time (s)");
save_figure_if_requested(fig, outputDir, "attitude_euler_residual.png");

if has_sim_output(out, "omega_true_b")
    omegaSig = out.get("omega_true_b");
    fig = figure("Name", "Truth body rate");
    tiledlayout(3, 1);
    for k = 1:3
        nexttile;
        plot(omegaSig.Time, signal_component(omegaSig.Data, k), "LineWidth", 1.0);
        grid on;
        ylabel("\omega_" + axisTags(k) + " (rad/s)");
    end
    xlabel("Time (s)");
    save_figure_if_requested(fig, outputDir, "truth_body_rate.png");
end

if has_sim_output(out, "q_true")
    qSig = out.get("q_true");
    fig = figure("Name", "Truth quaternion");
    plot(qSig.Time, signal_matrix(qSig.Data, 4), "LineWidth", 1.0);
    grid on;
    xlabel("Time (s)");
    ylabel("q_i<-b");
    legend("q0", "q1", "q2", "q3", "Location", "best");
    save_figure_if_requested(fig, outputDir, "truth_quaternion.png");
end
end

function y = signal_component(data, idx)
mat = signal_matrix(data, 3);
if idx <= size(mat, 2)
    y = mat(:, idx);
else
    y = mat(:, end);
end
end

function mat = signal_matrix(data, nCols)
data = squeeze(data);
if isvector(data)
    mat = data(:);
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
