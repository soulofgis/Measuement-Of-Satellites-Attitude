function q = ad_dcm_to_quat(C)
%AD_DCM_TO_QUAT Convert a direction cosine matrix to a quaternion.
% 输入 C 为方向余弦矩阵，输出 q = [q0; q1; q2; q3]，标量在前。
%
% 该实现根据矩阵迹和最大对角元素选择数值稳定的计算分支，
% 避免在姿态接近 180 deg 时出现除以很小数的问题。

tr = trace(C);
if tr > 0
    % 迹为正时，直接由标量部主导的公式计算。
    s = sqrt(tr + 1.0) * 2;
    q = [0.25*s;
         (C(3,2) - C(2,3)) / s;
         (C(1,3) - C(3,1)) / s;
         (C(2,1) - C(1,2)) / s];
else
    % 迹非正时，选取最大对角元素对应的向量分量作为主导项。
    [~, idx] = max(diag(C));
    if idx == 1
        s = sqrt(1.0 + C(1,1) - C(2,2) - C(3,3)) * 2;
        q = [(C(3,2) - C(2,3)) / s;
             0.25*s;
             (C(1,2) + C(2,1)) / s;
             (C(1,3) + C(3,1)) / s];
    elseif idx == 2
        s = sqrt(1.0 + C(2,2) - C(1,1) - C(3,3)) * 2;
        q = [(C(1,3) - C(3,1)) / s;
             (C(1,2) + C(2,1)) / s;
             0.25*s;
             (C(2,3) + C(3,2)) / s];
    else
        s = sqrt(1.0 + C(3,3) - C(1,1) - C(2,2)) * 2;
        q = [(C(2,1) - C(1,2)) / s;
             (C(1,3) + C(3,1)) / s;
             (C(2,3) + C(3,2)) / s;
             0.25*s];
    end
end

% 统一归一化，并固定 q0 >= 0，避免同一姿态出现正负号跳变。
q = ad_quat_normalize(q);
end
