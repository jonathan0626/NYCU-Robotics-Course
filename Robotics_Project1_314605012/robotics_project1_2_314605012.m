function robotics_project1_2_314605012
% 輸入 θ1, θ2, d3, θ4, θ5, θ6（角度 deg；d3 英寸 in）
% 輸出：T=[n o a p] 與 (x,y,z, ϕ,θ,ψ)（ZYZ）

format long; clc;

% 關節範圍
range1 = [-160, 160];
range2 = [-125, 125];
range3 = [ -30,  30];
range4 = [-140, 140];
range5 = [-100, 100];
range6 = [-260, 260];

% 輸入
t1 = ask_scalar('請輸入 θ1[deg]，範圍', range1);
t2 = ask_scalar('請輸入 θ2[deg]，範圍', range2);
d3 = ask_scalar('請輸入 d3[in]，範圍',  range3);   % prismatic
t4 = ask_scalar('請輸入 θ4[deg]，範圍', range4);
t5 = ask_scalar('請輸入 θ5[deg]，範圍', range5);
t6 = ask_scalar('請輸入 θ6[deg]，範圍', range6);

% DH
A1 = dh(t1, 0.000, 0.000, -90);
A2 = dh(t2, 6.375, 0.000,  90);
A3 = dh(0 ,  d3 , 0.000,   0);   % θ3=0，用 d3 伸縮
A4 = dh(t4, 0.000, 0.000, -90);
A5 = dh(t5, 0.000, 0.000,  90);
A6 = dh(t6, 0.000, 0.000,   0);

T = A1*A2*A3*A4*A5*A6;      % 齊次矩陣
R = T(1:3,1:3); p = T(1:3,4);

% 位置 + ZYZ 歐拉角
x = p(1); y = p(2); z = p(3);

theta = acosd(max(-1,min(1, R(3,3))));    % θ
if abs(sind(theta)) > 1e-8
    phi = atan2d(R(2,3), R(1,3));         % ϕ
    psi = atan2d(R(3,2), -R(3,1));        % ψ
else
    phi = 0;
    if theta < 1e-8                        % θ ≈ 0
        psi = atan2d(R(1,2), R(1,1));
    else                                   % θ ≈ π
        psi = atan2d(-R(1,2), -R(1,1));
    end
end

% 輸出
fprintf('\n==================== 輸入 ====================\n');
fprintf('[θ1 θ2 d3 θ4 θ5 θ6] = [%.6f %.6f %.6f %.6f %.6f %.6f]\n', ...
        t1, t2, d3, t4, t5, t6);

fprintf('\n==================== 輸出 ====================\n');
fprintf('(n, o, a, p):\n');  disp(T);
fprintf('Cartesian point (x, y, z, ϕ, θ, ψ) [ZYZ]:\n');
fprintf('x = % .6f   y = % .6f   z = % .6f\n', x, y, z);
fprintf('ϕ = % .6f deg   θ = % .6f deg   ψ = % .6f deg\n', phi, theta, psi);
fprintf('==============================================\n');
end

% ===== 工具：單一數值輸入且檢查範圍 =====
function v = ask_scalar(prompt, rg)
while true
    v = input(sprintf('%s [%g ~ %g]：', prompt, rg(1), rg(2)));
    if isscalar(v) && isfinite(v) && v>=rg(1) && v<=rg(2)
        break;
    end
    fprintf(2, '超出範圍或格式錯誤，請重新輸入\n');
end
end

% ===== DH 轉換（角度用度數） =====
function A = dh(theta_deg, d, a, alpha_deg)
ct = cosd(theta_deg); st = sind(theta_deg);
ca = cosd(alpha_deg); sa = sind(alpha_deg);
A = [ ct,   -st*ca,  st*sa,  a*ct;
      st,    ct*ca, -ct*sa,  a*st;
       0,       sa,     ca,     d;
       0,        0,      0,     1 ];
end
