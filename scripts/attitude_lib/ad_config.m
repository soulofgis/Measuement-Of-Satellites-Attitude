function cfg = ad_config()
%AD_CONFIG Return active configuration from base workspace, or defaults.
% 本函数是所有算法模块读取参数的统一入口。
%
% 默认情况下返回 ad_default_config() 中定义的参数；如果 MATLAB base
% workspace 中存在 attCfg，则用 attCfg 中同名字段覆盖默认值。
% 这样可以在不修改库函数的情况下，通过初始化脚本或命令行调整仿真参数。

% 先建立完整默认配置，保证每个字段都有可用值。
cfg = ad_default_config();
try
    % 如果用户已经在 base workspace 中定义 attCfg，则读取用户配置。
    if evalin("base", "exist('attCfg','var')")
        userCfg = evalin("base", "attCfg");
        fields = fieldnames(userCfg);

        % 逐字段覆盖默认配置。未出现在 attCfg 中的字段继续使用默认值。
        for k = 1:numel(fields)
            cfg.(fields{k}) = userCfg.(fields{k});
        end
    end
catch
    % 若 base workspace 暂不可访问或 attCfg 格式异常，则退回默认配置。
    % 这里不抛错，目的是让 Simulink 模型初始化阶段更稳健。
end
end
