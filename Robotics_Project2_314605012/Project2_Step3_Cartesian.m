%% Robotics Project 2 - Step 3: Cartesian Move Path Planning 
%  這支是用來跑直角座標 (Cartesian) 的直線規劃，然後反推角度
%  這邊同樣套用了暗黑風格的繪圖設定
%  單位: cm, deg, sec

clc; clear; close all;

% ==== 1. 定義 A, B, C (題目給的矩陣) ====
TA = [0 0 1 15; 1 0 0 25; 0 1 0 35; 0 0 0 1];
TB = [0 1 0 10; -1 0 0 15; 0 0 1 20; 0 0 0 1];
TC = [0 -1 0 -10; 1 0 0 30; 0 0 1 -15; 0 0 0 1];

% 把 T 轉成 6 維向量 [x, y, z, phi, theta, psi]
X_A = T2Vector(TA); 
X_B = T2Vector(TB); 
X_C = T2Vector(TC);

% ==== 2. 設定時間跟參數 ====
TotalTime = 1.0; 
dt = 0.002; 
t = 0:dt:TotalTime; 
N = length(t);
d2 = 16.1925; % cm (專題一換算過來的)

% ==== 3. 規劃 Cartesian 的路徑 (LSPB) ====
% 先算出兩段直線的速度
V12 = (X_B - X_A) / 0.4; % A->B 
V23 = (X_C - X_B) / 0.4; % B->C 

% 準備一些空陣列來存資料
X_traj = zeros(N, 6); 
V_traj = zeros(N, 6); 
A_traj = zeros(N, 6);

for i = 1:N
    ti = t(i);
    if ti < 0.2
        % [階段1] 加速
        acc = V12 / 0.2;
        X_traj(i,:) = X_A + 0.5 * acc * ti^2;
        V_traj(i,:) = acc * ti;
        A_traj(i,:) = acc;
    elseif ti < 0.4
        % [階段2] A->B 等速直線
        x_02 = X_A + 0.1 * V12;
        X_traj(i,:) = x_02 + V12 * (ti - 0.2);
        V_traj(i,:) = V12; A_traj(i,:) = 0;
    elseif ti < 0.6
        % [階段3] B點轉彎 (Blend)
        tau = ti - 0.4; 
        x_04 = (X_A + 0.1 * V12) + V12 * 0.2;
        acc_blend = (V23 - V12) / 0.2;
        X_traj(i,:) = x_04 + V12 * tau + 0.5 * acc_blend * tau^2;
        V_traj(i,:) = V12 + acc_blend * tau; A_traj(i,:) = acc_blend;
    elseif ti < 0.8
        % [階段4] B->C 等速直線
        x_06 = X_B + V23 * (0.6 - 0.5);
        X_traj(i,:) = x_06 + V23 * (ti - 0.6);
        V_traj(i,:) = V23; A_traj(i,:) = 0;
    else
        % [階段5] 減速停下來
        tau = ti - 0.8; 
        x_08 = X_B + V23 * (0.8 - 0.5);
        acc_end = -V23 / 0.2;
        X_traj(i,:) = x_08 + V23 * tau + 0.5 * acc_end * tau^2;
        V_traj(i,:) = V23 + acc_end * tau; A_traj(i,:) = acc_end;
    end
end

% ==== 4. 算逆向運動學 (IK) ====
Q_traj = zeros(N, 6);
% 拿 Step 1 算出來的解當作起點 (防止一開始就選錯)
q_prev = [25.2981, 34.7105, 42.5770, -29.8981, 59.0146, 106.4894];

fprintf('正在反推角度 (Cartesian -> Joint)...\n');

for i = 1:N
    % 把規劃好的 x,y,z... 轉回 T 矩陣
    T_target = Vector2T(X_traj(i, :));
    
    % 解 IK (會有 8 組解)
    sols = solve_IK_internal(T_target, d2);
    
    % 挑選這 8 組裡面，離「上一個時刻」最近的那一組
    % 這樣才不會讓手臂瞬間亂轉
    best_dist = inf;
    best_idx = 1;
    
    % 給權重: 前三軸比較重要，不要亂動
    weights = [2.0, 2.0, 1.0, 0.5, 1.0, 0.5]; 
    
    for k = 1:8
        diff = abs(sols(k,:) - q_prev);
        
        % 處理 180 度跳變問題 (譬如 179 跟 -179 其實只差 2 度)
        idx_ang = [1, 2, 4, 5, 6];
        diff(idx_ang) = min(diff(idx_ang), 360 - diff(idx_ang));
        
        dist = sum(diff .* weights);
        
        if dist < best_dist
            best_dist = dist;
            best_idx = k;
        end
    end
    
    Q_traj(i, :) = sols(best_idx, :);
    q_prev = Q_traj(i, :);
end

% [修正] 用 unwrap 把角度解開，這樣畫圖才不會有 180 跳到 -180 的斷層
ang_idx = [1, 2, 4, 5, 6];
Q_traj(:, ang_idx) = rad2deg(unwrap(deg2rad(Q_traj(:, ang_idx))));

fprintf('算完了，圖正在跑出來...\n');

% ==== 5. 畫圖區 (專業暗黑版) ====

% --- 圖 1: 3D Path (直線) ---
fig1 = figure('Name','Cartesian move - 3D plot', 'Color', [0.1 0.1 0.1], 'Position', [100 100 900 700]);
ax1 = axes('Parent', fig1, 'Color', [0.2 0.2 0.2]); 
hold on; grid on; box on; axis equal;
view(135, 30);
xlabel('x (cm)'); ylabel('y (cm)'); zlabel('z (cm)');
title('3D Path of Cartesian Motion (Trajectory)', 'Color', 'w', 'FontSize', 14);

% 設定白色座標軸
set(ax1, 'XColor', 'w', 'YColor', 'w', 'ZColor', 'w', 'GridColor', 'w', 'GridAlpha', 0.15);

% 地板網格
[X_grid, Y_grid] = meshgrid(-40:10:40, -40:10:40);
Z_grid = zeros(size(X_grid)) - 20; 
surf(X_grid, Y_grid, Z_grid, 'FaceColor', 'none', 'EdgeColor', [0.3 0.3 0.3]);

% 畫路徑 (藍色螢光線)
plot3(X_traj(:,1), X_traj(:,2), X_traj(:,3), 'b-', 'LineWidth', 3); 

% 標示 A, B, C (螢光點)
scatter3(15, 25, 35, 100, 'r', 'filled', 'MarkerEdgeColor', 'w', 'LineWidth', 1); 
text(16, 25, 35, '  A (15, 25, 35)', 'Color', 'w', 'FontSize', 11, 'FontWeight', 'bold', 'BackgroundColor', [0 0 0 0.5]);

scatter3(10, 15, 20, 100, 'g', 'filled', 'MarkerEdgeColor', 'w', 'LineWidth', 1); 
text(11, 15, 20, '  B (10, 15, 20)', 'Color', 'w', 'FontSize', 11, 'FontWeight', 'bold', 'BackgroundColor', [0 0 0 0.5]);

scatter3(-10, 30, -15, 100, 'c', 'filled', 'MarkerEdgeColor', 'w', 'LineWidth', 1); 
text(-9, 30, -15, '  C (-10, 30, -15)', 'Color', 'w', 'FontSize', 11, 'FontWeight', 'bold', 'BackgroundColor', [0 0 0 0.5]);


% --- 圖 2: 位置變化 (Position) ---
PlotCurve3('Cartesian move - Position', t, X_traj(:,1:3), 'cm', {'x (cm)', 'y (cm)', 'z (cm)'});

% --- 圖 3: 速度變化 (Velocity) ---
PlotCurve3('Cartesian move - Velocity', t, V_traj(:,1:3), 'cm/s', {'Vx (cm/s)', 'Vy (cm/s)', 'Vz (cm/s)'});

% --- 圖 4: 加速度變化 (Acceleration) ---
PlotCurve3('Cartesian move - Acceleration', t, A_traj(:,1:3), 'cm/s^2', {'Ax (cm/s^2)', 'Ay (cm/s^2)', 'Az (cm/s^2)'});

% --- 圖 5: 對應的關節角度 (Joint Path) ---
% 這張用 6 格圖來畫
PlotCurve6('Corresponding Joint Angles (from IK)', t, Q_traj, 'deg', {'Joint 1','Joint 2','Joint 3 (cm)','Joint 4','Joint 5','Joint 6'});


%% ==== 副程式區 ====

% 畫 3 格圖的函數
function PlotCurve3(figTitle, t, data, unitStr, legends)
    figure('Name', figTitle, 'Color', [0.1 0.1 0.1], 'Position', [200 200 800 600]);
    sgtitle(figTitle, 'Color', 'w', 'FontSize', 16);
    
    colors = lines(3); % 自動產生3種顏色
    
    for k=1:3 
        ax = subplot(3,1,k);
        set(ax, 'Color', [0.2 0.2 0.2], 'XColor', 'w', 'YColor', 'w', 'GridColor', 'w', 'GridAlpha', 0.15);
        hold on; grid on;
        
        plot(t, data(:,k), 'LineWidth', 2, 'Color', colors(k,:));
        ylabel(legends{k}, 'Color', [0.9 0.9 0.9]);
        
        if k==3, xlabel('Time (s)', 'Color', [0.8 0.8 0.8]); end
        xlim([0 1]);
    end
end

% 畫 6 格圖的函數 (沿用剛剛的)
function PlotCurve6(figTitle, t, data, unitStr, legends)
    figure('Name', figTitle, 'Color', [0.1 0.1 0.1], 'Position', [150 150 1000 600]);
    sgtitle(figTitle, 'Color', 'w', 'FontSize', 16);
    
    lineColors = lines(6);
    
    for j=1:6
        ax = subplot(2,3,j);
        set(ax, 'Color', [0.2 0.2 0.2], 'XColor', 'w', 'YColor', 'w', 'GridColor', 'w', 'GridAlpha', 0.15);
        hold on; grid on;
        
        plot(t, data(:,j), 'LineWidth', 2, 'Color', lineColors(j,:));
        
        title(legends{j}, 'Color', 'w');
        xlabel('Time (s)', 'Color', [0.8 0.8 0.8]);
        
        % 判斷 Joint 3 單位
        if j == 3, ylabel('dist (cm)', 'Color', [0.8 0.8 0.8]); 
        else, ylabel('deg', 'Color', [0.8 0.8 0.8]); end
        
        xlim([0 1]);
    end
end

% 把 T 轉成 [x, y, z, phi, theta, psi]
function v = T2Vector(T)
    x = T(1,4); y = T(2,4); z = T(3,4);
    R = T(1:3,1:3);
    % 算 ZYZ 歐拉角
    theta = acosd(max(-1,min(1, R(3,3))));
    if abs(sind(theta)) > 1e-6
        phi = atan2d(R(2,3), R(1,3)); 
        psi = atan2d(R(3,2), -R(3,1));
    else
        phi = 0; 
        psi = atan2d(R(1,2), R(1,1));
    end
    v = [x, y, z, phi, theta, psi];
end

% 把向量轉回 T
function T = Vector2T(v)
    x=v(1); y=v(2); z=v(3); phi=v(4); theta=v(5); psi=v(6);
    Rz1=[cosd(phi) -sind(phi) 0; sind(phi) cosd(phi) 0; 0 0 1];
    Ry =[cosd(theta) 0 sind(theta); 0 1 0; -sind(theta) 0 cosd(theta)];
    Rz2=[cosd(psi) -sind(psi) 0; sind(psi) cosd(psi) 0; 0 0 1];
    T=eye(4); T(1:3,1:3)=Rz1*Ry*Rz2; T(1:3,4)=[x;y;z];
end

% 簡單版的 IK 解算器
function sols = solve_IK_internal(T, d2)
    R = T(1:3,1:3); p = T(1:3,4);
    nx=R(1,1); ny=R(2,1); nz=R(3,1); ox=R(1,2); oy=R(2,2); oz=R(3,2); ax=R(1,3); ay=R(2,3); az=R(3,3);
    px=p(1); py=p(2); pz=p(3);
    
    rho2 = px^2 + py^2 - d2^2;
    if rho2 < 0, rho=0; else, rho=sqrt(rho2); end
    
    wrap = @(x) mod(x+180,360)-180;
    t1p = wrap(atan2d(py,px) - atan2d(d2, rho));
    t1m = wrap(atan2d(py,px) - atan2d(d2,-rho));
    
    branches = [t1p 1 1; t1p 1 -1; t1p -1 1; t1p -1 -1; t1m 1 1; t1m 1 -1; t1m -1 1; t1m -1 -1];
    sols = zeros(8,6);
    
    for k=1:8
        t1 = branches(k,1); d3s = branches(k,2); t5s = branches(k,3);
        C1=cosd(t1); S1=sind(t1);
        r = C1*px + S1*py;
        d3 = d3s * sqrt(r^2 + pz^2);
        
        s2 = r/d3; c2 = pz/d3; 
        t2 = atan2d(s2, c2); 
        
        C2=cosd(t2); S2=sind(t2);
        u = C1*C2*ax + S1*C2*ay - S2*az;
        v = -S1*ax + C1*ay;
        w = C1*S2*ax + S1*S2*ay + C2*az;
        
        t5 = t5s * atan2d(sqrt(u^2+v^2), w);
        
        if abs(sind(t5)) < 1e-4 
            t4 = 0; 
            t6 = atan2d(-S1*ox+C1*oy, -S1*nx+C1*ny);
        else
            t4 = atan2d(v/sind(t5), u/sind(t5));
            num6 = (C1*S2*ox+S1*S2*oy+C2*oz)/sind(t5);
            den6 = (C1*S2*nx+S1*S2*ny+C2*nz)/(-sind(t5));
            t6 = atan2d(num6, den6);
        end
        sols(k,:) = [wrap(t1), wrap(t2), d3, wrap(t4), wrap(t5), wrap(t6)];
    end
end