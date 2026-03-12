%% Robotics Project 2 - Step 4: Professional Animation 
%  這是加分題用的動畫，模擬六軸手臂實際跑 A->B->C 的樣子
%  我有調慢速度，比較容易看清楚細節

clc; clear; close all;

% ==== 1. 設定參數 ====
conf.d2 = 16.1925;    % 手臂那根 d2 的長度 (cm)
conf.dt = 0.005;      % 動畫每一格的時間差
conf.speed = 0.2;     % [關鍵] 播放速度: 0.2 代表慢動作 (原速的 1/5)
conf.trail_len = 100; % 軌跡殘影要留多長

% 題目給的 A, B, C 角度 (直接拿 Step 1 算好的結果)
qA = [ 25.2981,  34.7105, 42.5770, -29.8981,  59.0146, 106.4894]; 
qB = [ -7.6123,  21.6155, 21.5129,   0.0000,  21.6155,  97.6123];
qC = [ 77.6344, 118.9089, 31.0291,   0.0000, 118.9089, 192.3656]; 

% ==== 2. 產生軌跡資料 (LSPB) ====
fprintf('正在準備軌跡資料...\n');
TotalTime = 1.0; 
t = 0:conf.dt:TotalTime; 
N = length(t);

% 算出兩段的速度
V12 = (qB - qA) / 0.4; 
V23 = (qC - qB) / 0.4;

Q_traj = zeros(N, 6);

% 把每一刻的角度都算出來
for i = 1:N
    ti = t(i);
    if ti < 0.2
        acc = V12 / 0.2; Q_traj(i,:) = qA + 0.5 * acc * ti^2;
    elseif ti < 0.4
        Q_traj(i,:) = (qA + 0.1 * V12) + V12 * (ti - 0.2);
    elseif ti < 0.6
        tau = ti - 0.4; q_04 = (qA + 0.1 * V12) + V12 * 0.2;
        acc_blend = (V23 - V12) / 0.2;
        Q_traj(i,:) = q_04 + V12 * tau + 0.5 * acc_blend * tau^2;
    elseif ti < 0.8
        q_06 = qB + V23 * (0.6 - 0.5); Q_traj(i,:) = q_06 + V23 * (ti - 0.6);
    else
        tau = ti - 0.8; q_08 = qB + V23 * (0.8 - 0.5);
        acc_end = -V23 / 0.2;
        Q_traj(i,:) = q_08 + V23 * tau + 0.5 * acc_end * tau^2;
    end
end

% ==== 3. 畫出 3D 場景 ====
% 設定視窗背景顏色 
fig = figure('Name', 'Robotics Project 2 - Professional Simulation', ...
             'Color', [0.1 0.1 0.1], ... 
             'Position', [100 100 1000 700], ...
             'MenuBar', 'none', 'ToolBar', 'none');

ax = axes('Parent', fig, 'Color', [0.2 0.2 0.2]); 
hold on; grid on; axis equal;
axis([-50 50 -50 50 -20 80]); % 固定視角範圍
view(130, 25);
xlabel('X (cm)'); ylabel('Y (cm)'); zlabel('Z (cm)');

% 把座標軸的字改成白色，比較明顯
set(ax, 'XColor', 'w', 'YColor', 'w', 'ZColor', 'w', 'GridColor', 'w', 'GridAlpha', 0.2);

% 畫地板網格
[X_grid, Y_grid] = meshgrid(-50:10:50, -50:10:50);
Z_grid = zeros(size(X_grid)) - 20; 
surf(X_grid, Y_grid, Z_grid, 'FaceColor', 'none', 'EdgeColor', [0.3 0.3 0.3]);

% 畫基座
patch([-5 -5 5 5], [-5 5 5 -5], [0 0 0 0], 'k', 'FaceAlpha', 0.5, 'EdgeColor', 'w');

% 標示 A, B, C 點
pt_style = {'Filled', 'MarkerEdgeColor', 'k', 'LineWidth', 1};
scatter3(15, 25, 35, 80, 'r', pt_style{:}, 'MarkerFaceColor', '#FF3333'); 
text(15, 25, 38, ' Target A', 'Color', '#FF3333', 'FontSize', 10, 'FontWeight', 'bold');

scatter3(10, 15, 20, 80, 'g', pt_style{:}, 'MarkerFaceColor', '#33FF33'); 
text(10, 15, 23, ' Via B', 'Color', '#33FF33', 'FontSize', 10, 'FontWeight', 'bold');

scatter3(-10, 30, -15, 80, 'b', pt_style{:}, 'MarkerFaceColor', '#3388FF'); 
text(-10, 30, -12, ' Target C', 'Color', '#3388FF', 'FontSize', 10, 'FontWeight', 'bold');

% --- 準備要畫的手臂物件 ---
% 連桿用橘色，關節用深灰色
link_color = [1 0.5 0]; 
joint_color = [0.2 0.2 0.2]; 

h_links = plot3([0], [0], [0], '-', 'Color', link_color, 'LineWidth', 6);
h_joints = scatter3(0,0,0, 60, joint_color, 'filled', 'MarkerEdgeColor', 'w');

% 末端座標系 (紅綠藍三軸)
len_axis = 8; 
h_axis_x = plot3([0 0], [0 0], [0 0], 'r-', 'LineWidth', 3); 
h_axis_y = plot3([0 0], [0 0], [0 0], 'g-', 'LineWidth', 3); 
h_axis_z = plot3([0 0], [0 0], [0 0], 'b-', 'LineWidth', 3); 

% 軌跡線
h_trail = plot3([0], [0], [0], 'c-', 'LineWidth', 1.5); 

% 左上角的儀表板
str_info = sprintf('Time: 0.00 s\nPos: [0, 0, 0]');
h_text = annotation('textbox', [0.02 0.7 0.3 0.2], 'String', str_info, ...
                    'Color', 'w', 'FontSize', 11, 'FontName', 'Consolas', ...
                    'EdgeColor', 'none', 'BackgroundColor', [0 0 0 0.5]);

% 軌跡的暫存區
trail_buffer = nan(3, conf.trail_len);
trail_idx = 1;

% ==== 4. 開始播動畫 ====
pause(1); % 這裡停一下，不然視窗還沒跳出來就開始跑了
tic; 

fprintf('動畫播放中...\n');
for i = 1:N
    % 控制播放速度
    while toc < t(i) / conf.speed
        % 等時間到
    end
    
    q = Q_traj(i, :);
    
    % 算正向運動學，抓各關節的位置
    [J_pos, R_end] = get_robot_state(q, conf.d2);
    
    % 更新連桿和關節的位置
    set(h_links, 'XData', J_pos(1,:), 'YData', J_pos(2,:), 'ZData', J_pos(3,:));
    set(h_joints, 'XData', J_pos(1,:), 'YData', J_pos(2,:), 'ZData', J_pos(3,:));
    
    % 更新末端的三軸 (Frame)
    P_end = J_pos(:, end); 
    vx = P_end + R_end(:,1) * len_axis;
    set(h_axis_x, 'XData', [P_end(1) vx(1)], 'YData', [P_end(2) vx(2)], 'ZData', [P_end(3) vx(3)]);
    
    vy = P_end + R_end(:,2) * len_axis;
    set(h_axis_y, 'XData', [P_end(1) vy(1)], 'YData', [P_end(2) vy(2)], 'ZData', [P_end(3) vy(3)]);
    
    vz = P_end + R_end(:,3) * len_axis;
    set(h_axis_z, 'XData', [P_end(1) vz(1)], 'YData', [P_end(2) vz(2)], 'ZData', [P_end(3) vz(3)]);
    
    % 更新軌跡線 (用 circular buffer 比較快)
    trail_buffer(:, trail_idx) = P_end;
    trail_idx = mod(trail_idx, conf.trail_len) + 1;
    draw_trail = [trail_buffer(:, trail_idx:end), trail_buffer(:, 1:trail_idx-1)];
    set(h_trail, 'XData', draw_trail(1,:), 'YData', draw_trail(2,:), 'ZData', draw_trail(3,:));
    
    % 更新儀表板文字
    info_txt = sprintf('SIMULATION TIME: %.3f s\n\n[End-Effector Pose]\n X: %6.2f  Y: %6.2f  Z: %6.2f\n\n[Joint Angles]\n q1: %6.1f  q2: %6.1f  d3: %6.1f\n q4: %6.1f  q5: %6.1f  q6: %6.1f', ...
        t(i), P_end(1), P_end(2), P_end(3), q(1), q(2), q(3), q(4), q(5), q(6));
    set(h_text, 'String', info_txt);
    
    drawnow limitrate; % 刷新畫面
end

fprintf('播完了！\n');


% ==== 下面是副程式 (算DH跟位置用的) ====

function [J_pos, R_end] = get_robot_state(q, d2)
    t1=q(1); t2=q(2); d3=q(3); t4=q(4); t5=q(5); t6=q(6);
    
    % 建立每個關節的轉換矩陣
    T{1} = dh(t1, 0, 0, -90);
    T{2} = dh(t2, d2, 0, 90);
    T{3} = dh(0, d3, 0, 0);
    T{4} = dh(t4, 0, 0, -90);
    T{5} = dh(t5, 0, 0, 90);
    T{6} = dh(t6, 0, 0, 0);
    
    % 連乘起來，算出每個點的位置
    T_cum = eye(4);
    J_pos = zeros(3, 7); 
    
    for k = 1:6
        T_cum = T_cum * T{k};
        J_pos(:, k+1) = T_cum(1:3, 4);
    end
    
    % 回傳末端的旋轉矩陣 (為了畫三軸用)
    R_end = T_cum(1:3, 1:3);
end

function M = dh(theta, d, a, alpha)
    % 標準 DH 矩陣公式
    ct = cosd(theta); st = sind(theta);
    ca = cosd(alpha); sa = sind(alpha);
    M = [ct, -st*ca,  st*sa, a*ct;
         st,  ct*ca, -ct*sa, a*st;
          0,     sa,     ca,    d;
          0,      0,      0,    1];
end