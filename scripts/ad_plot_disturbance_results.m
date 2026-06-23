function statsTable = ad_plot_disturbance_results(out, outputDir)
%AD_PLOT_DISTURBANCE_RESULTS Plot disturbance torques and write statistics.
% out 为 Simulink.SimulationOutput；本脚本只读取 To Workspace 记录的 timeseries。
% 输出目录非空时保存 PNG、CSV 和 MAT，便于实验报告直接引用。

if nargin < 2
    outputDir = "";
end
if strlength(string(outputDir)) > 0 && ~isfolder(outputDir)
    mkdir(outputDir);
end

torqueNames = ["T_gg_b_Nm", "T_srp_eq_b_Nm", "T_aero_b_Nm", "T_mag_b_Nm", "T_total_b_Nm"];
labels = ["Gravity gradient", "Solar pressure eq.", "Aero drag", "Magnetic", "Total"];
fileLabels = ["gravity_gradient", "solar_pressure_eq", "aero_drag", "magnetic", "total"];

% 统计表先生成，保证即使绘图窗口后续失败，也能保留核心数值结果。
statsTable = disturbance_stats_table(out, torqueNames, labels);
if strlength(string(outputDir)) > 0
    writetable(statsTable, fullfile(outputDir, "disturbance_torque_statistics.csv"));
end

for k = 1:numel(torqueNames)
    if ~has_sim_output(out, torqueNames(k))
        continue;
    end
    sig = out.get(torqueNames(k));
    mat = signal_matrix(sig.Data, 3);
    % 每类力矩单独画三轴分量和模长，便于判断哪个轴/扰动源占主导。
    fig = figure("Name", labels(k) + " torque");
    tiledlayout(4, 1);
    axisNames = ["X", "Y", "Z"];
    for j = 1:3
        nexttile;
        plot(sig.Time, mat(:, j), "LineWidth", 1.0);
        grid on;
        ylabel("T_" + lower(axisNames(j)) + " (N m)");
    end
    nexttile;
    plot(sig.Time, vecnorm(mat, 2, 2), "k", "LineWidth", 1.0);
    grid on;
    ylabel("|T| (N m)");
    xlabel("Time (s)");
    save_figure_if_requested(fig, outputDir, fileLabels(k) + "_torque.png");
end

plot_total_comparison(out, outputDir);
plot_environment_diagnostics(out, outputDir);

if strlength(string(outputDir)) > 0
    save(fullfile(outputDir, "disturbance_postprocess.mat"), "statsTable");
end
end

function statsTable = disturbance_stats_table(out, torqueNames, labels)
axisNames = ["x"; "y"; "z"; "norm"];
sourceCol = strings(0, 1);
axisCol = strings(0, 1);
peakAbsCol = zeros(0, 1);
signedPeakCol = zeros(0, 1);
rmsCol = zeros(0, 1);
peakTimeCol = zeros(0, 1);

for k = 1:numel(torqueNames)
    if ~has_sim_output(out, torqueNames(k))
        continue;
    end
    sig = out.get(torqueNames(k));
    mat = signal_matrix(sig.Data, 3);
    values = [mat, vecnorm(mat, 2, 2)];

    for j = 1:4
        % PeakAbs_Nm 使用绝对峰值；SignedAtPeak_Nm 保留峰值时刻的真实正负号。
        [peakAbs, idx] = max(abs(values(:, j)));
        signedPeak = values(idx, j);
        rmsValue = sqrt(mean(values(:, j).^2));
        sourceCol(end + 1, 1) = labels(k); %#ok<AGROW>
        axisCol(end + 1, 1) = axisNames(j); %#ok<AGROW>
        peakAbsCol(end + 1, 1) = peakAbs; %#ok<AGROW>
        signedPeakCol(end + 1, 1) = signedPeak; %#ok<AGROW>
        rmsCol(end + 1, 1) = rmsValue; %#ok<AGROW>
        peakTimeCol(end + 1, 1) = sig.Time(idx); %#ok<AGROW>
    end
end

statsTable = table(sourceCol, axisCol, peakAbsCol, signedPeakCol, rmsCol, peakTimeCol, ...
    'VariableNames', {'Source', 'Axis', 'PeakAbs_Nm', 'SignedAtPeak_Nm', 'RMS_Nm', 'PeakTime_s'});
end

function plot_total_comparison(out, outputDir)
torqueNames = ["T_gg_b_Nm", "T_srp_eq_b_Nm", "T_aero_b_Nm", "T_mag_b_Nm", "T_total_b_Nm"];
labels = ["Gravity gradient", "Solar pressure eq.", "Aero drag", "Magnetic", "Total"];

if ~has_sim_output(out, "T_total_b_Nm")
    return;
end

totalSig = out.get("T_total_b_Nm");
fig = figure("Name", "Disturbance torque norm comparison");
hold on;
% 模长对比图用于快速识别主导扰动源；合成项单独作为 Total 曲线保留。
for k = 1:numel(torqueNames)
    if ~has_sim_output(out, torqueNames(k))
        continue;
    end
    sig = out.get(torqueNames(k));
    mat = signal_matrix(sig.Data, 3);
    plot(sig.Time, vecnorm(mat, 2, 2), "LineWidth", 1.0, "DisplayName", labels(k));
end
grid on;
xlabel("Time (s)");
ylabel("|T| (N m)");
legend("Location", "best");
save_figure_if_requested(fig, outputDir, "disturbance_torque_norm_comparison.png");

fig = figure("Name", "Total disturbance torque components");
mat = signal_matrix(totalSig.Data, 3);
plot(totalSig.Time, mat, "LineWidth", 1.0);
grid on;
xlabel("Time (s)");
ylabel("T_{total} (N m)");
legend("X", "Y", "Z", "Location", "best");
save_figure_if_requested(fig, outputDir, "total_disturbance_components.png");
end

function plot_environment_diagnostics(out, outputDir)
if has_sim_output(out, "aero_chi")
    sig = out.get("aero_chi");
    chi = signal_matrix(sig.Data, 10);
    % aero_chi 是迎风面开关，白/黑图能直观看出哪些面在当前姿态下受气动力。
    fig = figure("Name", "Aero windward surface flags");
    imagesc(sig.Time, 1:size(chi, 2), chi.');
    colormap(gray);
    colorbar;
    xlabel("Time (s)");
    ylabel("Surface index");
    title("Aero windward flag \chi_i");
    save_figure_if_requested(fig, outputDir, "aero_windward_flags.png");
end

if has_sim_output(out, "rho_atm_kgpm3")
    sig = out.get("rho_atm_kgpm3");
    fig = figure("Name", "Atmospheric density");
    semilogy(sig.Time, squeeze(sig.Data), "LineWidth", 1.0);
    grid on;
    xlabel("Time (s)");
    ylabel("\rho (kg/m^3)");
    save_figure_if_requested(fig, outputDir, "atmospheric_density.png");
end

if has_sim_output(out, "B_b_T")
    sig = out.get("B_b_T");
    mat = signal_matrix(sig.Data, 3);
    fig = figure("Name", "Magnetic field in body frame");
    plot(sig.Time, mat * 1e6, "LineWidth", 1.0);
    grid on;
    xlabel("Time (s)");
    ylabel("B_b (\muT)");
    legend("B_x", "B_y", "B_z", "Location", "best");
    save_figure_if_requested(fig, outputDir, "magnetic_field_body.png");
end
end

function mat = signal_matrix(data, nCols)
%SIGNAL_MATRIX Normalize timeseries data to an N-by-nCols matrix.
% To Workspace 可能保存为 3x1xN、Nx3 或退化向量，这里统一成绘图/统计格式。
data = squeeze(data);
if isvector(data)
    mat = data(:);
    if nCols > 1 && numel(mat) == nCols
        mat = reshape(mat, 1, nCols);
    end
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
exportgraphics(fig, fullfile(outputDir, fileName), "Resolution", 200);
end
