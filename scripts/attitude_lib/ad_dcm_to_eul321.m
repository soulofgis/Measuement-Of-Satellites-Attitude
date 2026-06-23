function eul = ad_dcm_to_eul321(C)
%AD_DCM_TO_EUL321 Return [roll; pitch; yaw] for body-to-reference DCM.
% 输入 C 为从本体系到参考系的 3-2-1 欧拉角方向余弦矩阵。
% 输出 eul = [roll; pitch; yaw]，单位为 rad。
%
% 这里采用常见的 3-2-1 顺序：yaw 绕 z 轴，pitch 绕 y 轴，roll 绕 x 轴。

% pitch 的 asin 输入做限幅，避免数值误差导致略微超过 [-1, 1]。
pitch = asin(max(-1, min(1, -C(3,1))));
roll = atan2(C(3,2), C(3,3));
yaw = atan2(C(2,1), C(1,1));

eul = [roll; pitch; yaw];
end
