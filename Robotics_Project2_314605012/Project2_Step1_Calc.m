%% Robotics Project 2 - Step 1: Calculate Joint Angles for A, B, C
%  此程式用於計算 A, B, C 三點的逆向運動學解，並協助選擇最佳分支。
%  單位：長度 cm, 角度 deg

clc; clear; close all;

% ==== 1. 定義機器人參數 (cm) ====
d2_in = 6.375;          % 專題一參數 (inch)
d2 = d2_in * 2.54;      % 轉換為 cm (約 16.1925 cm)

% 定義專題一的限制 (參考用，專題二若需達成路徑可能需放寬)
limits = struct(...
    'q1', [-160, 160], ...
    'q2', [-125, 125], ...
    'd3', [-30*2.54, 30*2.54], ... % d3 限制換算成 cm (約 +/- 76.2 cm)
    'q4', [-140, 140], ...
    'q5', [-100, 100], ...
    'q6', [-260, 260]);

% ==== 2. 定義路徑點 A, B, C (cm) ====
% A點矩陣
TA = [0  0  1  15;
      1  0  0  25;
      0  1  0  35;
      0  0  0   1];

% B點矩陣
TB = [0  1  0  10;
     -1  0  0  15;
      0  0  1  20;
      0  0  0   1];

% C點矩陣
TC = [0 -1  0 -10;
      1  0  0  30;
      0  0  1 -15;
      0  0  0   1];

points = {TA, 'Point A'; TB, 'Point B'; TC, 'Point C'};

% ==== 3. 計算並尋找最佳解 ====
% 我們將計算 A, B, C 所有 8 組解，並尋找哪一組分支對三點都有效(或最接近有效)
fprintf('正在計算 A, B, C 的逆向運動學解...\n');
fprintf('d2 = %.4f cm\n\n', d2);

% 儲存最佳分支的解
best_branch_idx = 2; % 預設選擇分支 2 (+t1, +d3, -t5) 通常較穩定，稍後驗證
results = zeros(3, 6); % 存放 A,B,C 的六軸角度

for p_idx = 1:3
    T = points{p_idx, 1};
    tag = points{p_idx, 2};
    
    % 呼叫逆向運動學 (單位已改為 cm)
    [q_solutions, labels, oob] = solve_IK_cm(T, d2, limits);
    
    % 顯示該點的所有解 (除錯用，若想看詳細可取消註解)
    % print_solutions(tag, q_solutions, labels, oob);
    
    % 儲存指定分支的解
    results(p_idx, :) = q_solutions(best_branch_idx, :);
    
    % 檢查該點在該分支是否越界
    if oob(best_branch_idx)
        fprintf('%s 在分支 %d 超出專題一設定的範圍。\n', tag, best_branch_idx);
    end
end

% ==== 4. 輸出最終結果 ====
fprintf('\n============================================================\n');
fprintf('  Project 2 - A, B, C 關節角度 (選定分支: %s)\n', labels(best_branch_idx));
fprintf('============================================================\n');
fprintf('%-8s %10s %10s %10s %10s %10s %10s\n', 'Point', 'th1', 'th2', 'd3(cm)', 'th4', 'th5', 'th6');
row_names = {'A', 'B', 'C'};
for i = 1:3
    fprintf('%-8s %10.4f %10.4f %10.4f %10.4f %10.4f %10.4f\n', ...
        row_names{i}, results(i,1), results(i,2), results(i,3), ...
        results(i,4), results(i,5), results(i,6));
end
fprintf('============================================================\n');


%% ==== 函數區 ====

function [qsol, labels, oob] = solve_IK_cm(T, d2, lim)
    % 拆解 T
    R = T(1:3,1:3); p = T(1:3,4);
    nx=R(1,1); ny=R(2,1); nz=R(3,1);
    ox=R(1,2); oy=R(2,2); oz=R(3,2);
    ax=R(1,3); ay=R(2,3); az=R(3,3);
    px=p(1); py=p(2); pz=p(3);
    
    % 幾何前置
    rho2 = px^2 + py^2 - d2^2;
    if rho2 < 0, rho = 0; else, rho = sqrt(rho2); end
    
    wrap = @(x) mod(x+180,360)-180;
    t1p = wrap(atan2d(py,px) - atan2d(d2, rho));
    t1m = wrap(atan2d(py,px) - atan2d(d2,-rho));
    
    % 定義 8 組分支
    branches = struct('t1', {}, 'd3s', {}, 't5s', {}, 'tag', {});
    % 1-4: t1+, 5-8: t1-
    b_data = [...
        t1p,  1,  1; t1p,  1, -1; t1p, -1,  1; t1p, -1, -1; ...
        t1m,  1,  1; t1m,  1, -1; t1m, -1,  1; t1m, -1, -1];
    tags = {'(+t1,+d3,+t5)', '(+t1,+d3,-t5)', '(+t1,-d3,+t5)', '(+t1,-d3,-t5)', ...
            '(-t1,+d3,+t5)', '(-t1,+d3,-t5)', '(-t1,-d3,+t5)', '(-t1,-d3,-t5)'};
            
    qsol = zeros(8,6);
    labels = strings(8,1);
    oob = false(8,1);
    
    for k = 1:8
        t1 = b_data(k,1); d3s = b_data(k,2); t5s = b_data(k,3);
        
        % 計算 r, d3
        C1=cosd(t1); S1=sind(t1);
        r = C1*px + S1*py;
        d3 = d3s * sqrt(r^2 + pz^2);
        
        % 計算 t2
        % s2 = r/d3; c2 = pz/d3; (修正 Project 1 邏輯: atan2(y,x) -> atan2(s2, c2))
        % 注意: Stanford arm 定義中，通常 pz = d3*cos(t2), r = d3*sin(t2) 
        % 但你的 Project 1 程式碼使用的是: s2=pz/d3 (錯) -> s2=r/d3 (你的修正)
        % 我們沿用你的修正: s2 = r/d3, c2 = pz/d3
        s2 = r/d3; c2 = pz/d3;
        s2 = max(-1,min(1,s2)); c2 = max(-1,min(1,c2));
        t2 = atan2d(s2,c2);
        
        C2=cosd(t2); S2=sind(t2);
        
        % 計算 u,v,w 求 t5
        u =  (C1*C2*ax + S1*C2*ay - S2*az);
        v = (-S1*ax + C1*ay);
        w =  (C1*S2*ax + S1*S2*ay + C2*az);
        t5mag = atan2d(sqrt(u^2+v^2), w);
        t5 = t5s * t5mag;
        
        % 求 t4, t6
        if abs(sind(t5)) < 1e-6
            t4 = 0;
            t6 = atan2d(-S1*ox + C1*oy, -S1*nx + C1*ny);
        else
            t4 = atan2d(v/sind(t5), u/sind(t5));
            num6 = (C1*S2*ox + S1*S2*oy + C2*oz)/sind(t5);
            den6 = (C1*S2*nx + S1*S2*ny + C2*nz)/(-sind(t5));
            t6 = atan2d(num6, den6);
        end
        
        % 正規化
        row = [wrap(t1), wrap(t2), d3, wrap(t4), wrap(t5), wrap(t6)];
        qsol(k,:) = row;
        labels(k) = tags{k};
        
        % 檢查範圍
        if ~ (row(1)>=lim.q1(1) && row(1)<=lim.q1(2) && ...
              row(2)>=lim.q2(1) && row(2)<=lim.q2(2) && ...
              row(3)>=lim.d3(1) && row(3)<=lim.d3(2) && ...
              row(4)>=lim.q4(1) && row(4)<=lim.q4(2) && ...
              row(5)>=lim.q5(1) && row(5)<=lim.q5(2) && ...
              row(6)>=lim.q6(1) && row(6)<=lim.q6(2))
           oob(k) = true;
        end
    end
end

function print_solutions(tag, qsol, labels, oob)
    fprintf('--- %s Solutions ---\n', tag);
    for i=1:8
        fprintf('%-15s: [%7.2f %7.2f %7.2f %7.2f %7.2f %7.2f] OOB=%d\n', ...
            labels(i), qsol(i,:), oob(i));
    end
    fprintf('\n');
end