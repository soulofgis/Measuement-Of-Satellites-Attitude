function ad_reset_filter()
%AD_RESET_FILTER Clear persistent filter state before a simulation run.
% ad_filter_step 使用 persistent 保存 q、P 等滤波器内部状态。
% 每次重新仿真前调用本函数，避免上一轮仿真的状态残留到下一轮。

clear ad_filter_step
end
