%% Robotics Project 2 - Step 2: Joint Move Path Planning 
%  這支程式是用來算 Joint Space 的 LSPB 軌跡
%  為了報告好看，這邊我有把畫圖的部分改成暗黑系風格 (Dark Mode)
%  單位: 長度 cm, 角度 deg

clc; clear; close all;

% ==== 1. 輸入 Step 1 算好的角度 (Branch 1) ====
% 這是針對 A, B, C 三點反推出來的關節角度
% 格式: [th1, th2, d3, th4, th5, th6]
qA = [ 25.2981,  34.7105, 42.5770, -29.8981,  59.0146, 106.4894]; 
qB = [ -7.6123,  21.6155, 21.5129,   0.0000,  21.6155,  97.6123];
qC = [ 77.6344, 118.9089, 31.0291,   0.0000, 118.9089, 192.3656]; 

% ==== 2. 設定時間參數 ====
TotalTime = 1.0;      % 總共跑 1 秒
dt = 0.002;           % 取樣時間
t = 0:dt:TotalTime;   % 時間軸
N = length(t);
t_acc = 0.2;          % 加速的時間

% ==== 3. 算一下各段速度 ====
% 雖然每段是 0.5 秒，但扣掉加速段的權重，有效時間其實是 0.4
V12 = (qB - qA) / 0.4;  % A -> B
V23 = (qC - qB) / 0.4;  % B -> C

% ==== 4. 開始跑 LSPB 演算法 (5個階段) ====
Q = zeros(N, 6); % 存位置
V = zeros(N, 6); % 存速度
A = zeros(N, 6); % 存加速度

for i = 1:N
    ti = t(i);
    
    if ti < 0.2
        % [階段 1] 起步加速
        acc = V12 / 0.2;
        Q(i,:) = qA + 0.5 * acc * ti^2;
        V(i,:) = acc * ti;
        A(i,:) = acc;
        
    elseif ti < 0.4
        % [階段 2] A->B 等速直線
        q_02 = qA + 0.1 * V12; % 0.2秒時的位置
        Q(i,:) = q_02 + V12 * (ti - 0.2);
        V(i,:) = V12;
        A(i,:) = 0;
        
    elseif ti < 0.6
        % [階段 3] B點轉彎 (Blend)
        % 這裡要平滑過渡，不能直接轉折
        tau = ti - 0.4; 
        q_04 = (qA + 0.1 * V12) + V12 * 0.2; 
        acc_blend = (V23 - V12) / 0.2;
        Q(i,:) = q_04 + V12 * tau + 0.5 * acc_blend * tau^2;
        V(i,:) = V12 + acc_blend * tau;
        A(i,:) = acc_blend;
        
    elseif ti < 0.8
        % [階段 4] B->C 等速直線
        q_06 = qB + V23 * (0.6 - 0.5); 
        Q(i,:) = q_06 + V23 * (ti - 0.6);
        V(i,:) = V23;
        A(i,:) = 0;
        
    else
        % [階段 5] 減速停下來
        tau = ti - 0.8;
        q_08 = qB + V23 * (0.8 - 0.5);
        acc_end = -V23 / 0.2;
        Q(i,:) = q_08 + V23 * tau + 0.5 * acc_end * tau^2;
        V(i,:) = V23 + acc_end * tau;
        A(i,:) = acc_end;
    end
end

% ==== 5. 畫圖區 (專業版配色) ====

% --- 圖 1: 3D Path ---
% 設定深色背景
fig1 = figure('Name','Joint move - 3D plot', 'Color', [0.1 0.1 0.1], 'Position', [100 100 900 700]);
ax1 = axes('Parent', fig1, 'Color', [0.2 0.2 0.2]); 
hold on; grid on; box on; axis equal;
view(135, 30);
xlabel('x (cm)'); ylabel('y (cm)'); zlabel('z (cm)');
title('3D Path of Joint Motion (Trajectory)', 'Color', 'w', 'FontSize', 14);

% 把座標軸字體改成白色
set(ax1, 'XColor', 'w', 'YColor', 'w', 'ZColor', 'w', 'GridColor', 'w', 'GridAlpha', 0.15);

% 畫地板網格 (看起來比較有立體感)
[X_grid, Y_grid] = meshgrid(-40:10:40, -40:10:40);
Z_grid = zeros(size(X_grid)) - 20; 
surf(X_grid, Y_grid, Z_grid, 'FaceColor', 'none', 'EdgeColor', [0.3 0.3 0.3]);

% 算出路徑點 (FK)
path_xyz = zeros(N, 3);
d2_cm = 16.1925; 
for i=1:N
    T = FK_simple(Q(i,1), Q(i,2), Q(i,3), Q(i,4), Q(i,5), Q(i,6), d2_cm);
    path_xyz(i,:) = T(1:3,4)';
end

% 畫路徑 (青色螢光線)
plot3(path_xyz(:,1), path_xyz(:,2), path_xyz(:,3), 'c-', 'LineWidth', 2.5); 

% 定義理想點
Ideal_A = [15, 25, 35];
Ideal_B = [10, 15, 20];
Ideal_C = [-10, 30, -15];

% 標示 A, B, C (用亮色系)
pt_props = {'Filled', 'MarkerEdgeColor', 'k', 'LineWidth', 1};
scatter3(Ideal_A(1), Ideal_A(2), Ideal_A(3), 80, 'r', pt_props{:}, 'MarkerFaceColor', '#FF3333');
scatter3(Ideal_B(1), Ideal_B(2), Ideal_B(3), 80, 'g', pt_props{:}, 'MarkerFaceColor', '#33FF33');
scatter3(Ideal_C(1), Ideal_C(2), Ideal_C(3), 80, 'b', pt_props{:}, 'MarkerFaceColor', '#3388FF');

% 加上文字標籤 (白字黑底半透明)
offset = 2; 
text(Ideal_A(1)+offset, Ideal_A(2), Ideal_A(3), '  A (15, 25, 35)', 'Color', 'w', 'FontSize', 11, 'FontWeight', 'bold', 'BackgroundColor', [0 0 0 0.5]);
text(Ideal_B(1)+offset, Ideal_B(2), Ideal_B(3)-5, '  B (10, 15, 20)', 'Color', 'w', 'FontSize', 11, 'FontWeight', 'bold', 'BackgroundColor', [0 0 0 0.5]);
text(Ideal_C(1)+offset, Ideal_C(2), Ideal_C(3), '  C (-10, 30, -15)', 'Color', 'w', 'FontSize', 11, 'FontWeight', 'bold', 'BackgroundColor', [0 0 0 0.5]);


% --- 圖 2: 角度變化 ---
PlotCurve6('Joint move - Angle', t, Q, 'deg', {'Joint 1','Joint 2','Joint 3 (cm)','Joint 4','Joint 5','Joint 6'});

% --- 圖 3: 角速度變化 ---
PlotCurve6('Joint move - Angular Velocity', t, V, 'deg/s', {'Joint 1','Joint 2','Joint 3 (cm/s)','Joint 4','Joint 5','Joint 6'});

% --- 圖 4: 角加速度變化 ---
PlotCurve6('Joint move - Angular Acceleration', t, A, 'deg/s^2', {'Joint 1','Joint 2','Joint 3 (cm/s^2)','Joint 4','Joint 5','Joint 6'});


%% ==== 副程式區 ====

% 為了不寫那麼多重複的 code，我把畫圖包成一個 function
function PlotCurve6(figTitle, t, data, unitStr, legends)
    % 設定深色背景
    fig = figure('Name', figTitle, 'Color', [0.1 0.1 0.1], 'Position', [150 150 1000 600]);
    sgtitle(figTitle, 'Color', 'w', 'FontSize', 16); % 大標題
    
    lineColors = lines(6); % 自動產生6種不同顏色
    
    for j=1:6
        ax = subplot(2,3,j);
        
        % 設定座標軸深色樣式
        set(ax, 'Color', [0.2 0.2 0.2], 'XColor', 'w', 'YColor', 'w', 'GridColor', 'w', 'GridAlpha', 0.15);
        hold on; grid on;
        
        % 畫曲線 (加粗)
        plot(t, data(:,j), 'LineWidth', 2, 'Color', lineColors(j,:));
        
        % 設定標題跟單位
        title(legends{j}, 'Color', 'w');
        xlabel('Time (s)', 'Color', [0.8 0.8 0.8]);
        
        % 判斷一下單位 (Joint 3 是 cm，其他是 deg)
        if j == 3 && contains(unitStr, 'deg') 
            % 如果傳進來是 deg 但遇到 joint 3 (dist)，稍微改一下單位字串
            if contains(unitStr, 's^2'), u='cm/s^2'; 
            elseif contains(unitStr, 's'), u='cm/s'; 
            else, u='cm'; end
            ylabel(u, 'Color', [0.8 0.8 0.8]);
        else
            ylabel(unitStr, 'Color', [0.8 0.8 0.8]);
        end
        
        xlim([0 1]);
    end
end

% FK 計算 (用來畫路徑)
function T = FK_simple(t1, t2, d3, t4, t5, t6, d2)
    A1 = dh(t1, 0, 0, -90);
    A2 = dh(t2, d2, 0, 90);
    A3 = dh(0, d3, 0, 0);
    A4 = dh(t4, 0, 0, -90);
    A5 = dh(t5, 0, 0, 90);
    A6 = dh(t6, 0, 0, 0);
    T = A1*A2*A3*A4*A5*A6;
end

function M = dh(theta, d, a, alpha)
    ct = cosd(theta); st = sind(theta);
    ca = cosd(alpha); sa = sind(alpha);
    M = [ct, -st*ca,  st*sa, a*ct;
         st,  ct*ca, -ct*sa, a*st;
          0,     sa,     ca,    d;
          0,      0,      0,    1];
end