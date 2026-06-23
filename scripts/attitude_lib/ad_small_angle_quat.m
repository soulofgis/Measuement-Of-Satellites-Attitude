function q = ad_small_angle_quat(dtheta)
%AD_SMALL_ANGLE_QUAT Convert a rotation vector to an incremental quaternion.
% dtheta 是三维角增量向量，方向为转轴，模长为转角，单位 rad。
% 小角度时使用 [1; 0.5*dtheta] 近似，较大角度时使用精确轴角公式。

dtheta = dtheta(:);
angle = norm(dtheta);
if angle < 1e-12
    % 小角度极限下，sin(angle/2)/angle 约为 1/2。
    q = ad_quat_normalize([1; 0.5*dtheta]);
else
    axis = dtheta / angle;
    q = [cos(0.5*angle); axis*sin(0.5*angle)];
end
q = ad_quat_normalize(q);
end
