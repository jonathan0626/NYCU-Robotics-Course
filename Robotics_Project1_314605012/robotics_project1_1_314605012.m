function robotics_project1_1_314605012
% 輸入 T=[n o a p;0 0 0 1]，輸出 8 組關節解

format long;

% 參數與範圍
d2 = 6.375;
range1 = [-160,160];
range2 = [-125,125];
range3 = [-30,30];
range4 = [-140,140];
range5 = [-100,100];
range6 = [-260,260];

% ==== 輸入 ====
disp('請輸入 4x4 T（最後一列需 [0 0 0 1]），例如：');
disp('T = [nx ox ax px; ny oy ay py; nz oz az pz; 0 0 0 1]');
T = input('T = ');

% 基本檢查
assert(isequal(size(T),[4 4]), 'T 必須為 4x4');
assert(norm(T(4,:) - [0 0 0 1]) < 1e-10, 'T(4,:) 必須為 [0 0 0 1]');
R = T(1:3,1:3); p = T(1:3,4);
if abs(det(R)-1) > 1e-6 || norm(R*R.'-eye(3),'fro') > 1e-6
    error('R 需為正交矩陣（det=1）');
end
nx=R(1,1); ny=R(2,1); nz=R(3,1);
ox=R(1,2); oy=R(2,2); oz=R(3,2);
ax=R(1,3); ay=R(2,3); az=R(3,3);
px=p(1); py=p(2); pz=p(3);

fprintf('\n[輸入] n=[%.6f %.6f %.6f]^T  o=[%.6f %.6f %.6f]^T\n', nx,ny,nz,ox,oy,oz);
fprintf('      a=[%.6f %.6f %.6f]^T  p=[%.6f %.6f %.6f]^T\n\n', ax,ay,az,px,py,pz);

% ==== 幾何前置 ====
rho2 = px^2 + py^2 - d2^2;
if rho2 < -1e-12, error('無解：px^2+py^2 < d2^2'); end
rho = sqrt(max(rho2,0));
wrap = @(x) mod(x+180,360)-180;

t1p = wrap( atan2d(py,px) - atan2d(d2, rho) );
t1m = wrap( atan2d(py,px) - atan2d(d2,-rho) );

% 分支：(θ1±)×(d3±)×(θ5±)
branches = { ...
    struct('t1',t1p,'d3s',+1,'t5s',+1,'tag','(+θ1,+d3,+θ5)'), ...
    struct('t1',t1p,'d3s',+1,'t5s',-1,'tag','(+θ1,+d3,-θ5)'), ...
    struct('t1',t1p,'d3s',-1,'t5s',+1,'tag','(+θ1,-d3,+θ5)'), ...
    struct('t1',t1p,'d3s',-1,'t5s',-1,'tag','(+θ1,-d3,-θ5)'), ...
    struct('t1',t1m,'d3s',+1,'t5s',+1,'tag','(-θ1,+d3,+θ5)'), ...
    struct('t1',t1m,'d3s',+1,'t5s',-1,'tag','(-θ1,+d3,-θ5)'), ...
    struct('t1',t1m,'d3s',-1,'t5s',+1,'tag','(-θ1,-d3,+θ5)'), ...
    struct('t1',t1m,'d3s',-1,'t5s',-1,'tag','(-θ1,-d3,-θ5)')  ...
};

qsol   = zeros(8,6);
labels = strings(8,1);

for k=1:8
    b = branches{k};
    t1 = b.t1; C1=cosd(t1); S1=sind(t1);

    [r,d3] = rd3(t1, px, py, pz, b.d3s);    % 先求 r,d3
    if abs(d3) < 1e-12
        t2 = 0;
    else
        % 我是從這邊開始修改 註解的地方是舊的
        % s2 = pz/d3; c2 = r/d3;
        s2 = r/d3; 
        c2 = pz/d3;
        s2 = max(-1,min(1,s2)); c2 = max(-1,min(1,c2));
        t2 = atan2d(s2,c2);

    end
    C2=cosd(t2); S2=sind(t2);

    % 先算 t5（改用 u,v,w 命名中間量）
    u =  (C1*C2*ax + S1*C2*ay - S2*az);
    v = (-S1*ax + C1*ay);
    w =  (C1*S2*ax + S1*S2*ay + C2*az);
    t5mag = atan2d( sqrt(u*u + v*v), w );
    t5 = b.t5s * t5mag;

    % 再決定 t4、t6
    if abs(sind(t5)) < 1e-8
        t4 = 0;
        t6 = atan2d(-S1*ox + C1*oy, -S1*nx + C1*ny);
    else
        t4 = atan2d( v/sind(t5), u/sind(t5) );
        num6 = (C1*S2*ox + S1*S2*oy + C2*oz)/sind(t5);
        den6 = (C1*S2*nx + S1*S2*ny + C2*nz)/(-sind(t5));
        t6   = atan2d(num6, den6);
    end

    t1=wrap(t1); t2=wrap(t2); t4=wrap(t4); t5=wrap(t5); t6=wrap(t6);
    qsol(k,:) = [t1 t2 d3 t4 t5 t6];
    labels(k) = b.tag;
end

% 範圍檢查（含邊界）
inrng = @(x,rg) (x>=rg(1) & x<=rg(2));
oob = false(8,1);
for i=1:8
    t1=qsol(i,1); t2=qsol(i,2); d3=qsol(i,3);
    t4=qsol(i,4); t5=qsol(i,5); t6=qsol(i,6);
    oob(i) = ~( inrng(t1,range1) & inrng(t2,range2) & inrng(d3,range3) & ...
                inrng(t4,range4) & inrng(t5,range5) & inrng(t6,range6) );
end

% ==== 輸出 ====
fprintf('------------------- 結果（8組）-------------------\n');
fprintf('%-16s %12s %12s %12s %12s %12s %12s %8s\n', ...
    '分支','q1[deg]','q2[deg]','q3','q4[deg]','q5[deg]','q6[deg]','越界?');
fprintf('%s\n', repmat('-',1,16+7*13+8));
for i=1:8
    fprintf('%-16s %12.6f %12.6f %12.6f %12.6f %12.6f %12.6f %8s\n', ...
        labels(i), qsol(i,1), qsol(i,2), qsol(i,3), ...
        qsol(i,4), qsol(i,5), qsol(i,6), tern(oob(i),'是','否'));
end
fprintf('--------------------------------------------------\n');
end

% ---- local: r,d3 計算 ----
function [r,d3] = rd3(t1, px, py, pz, d3sign)
C1 = cosd(t1); S1 = sind(t1);
r  = C1*px + S1*py;
d3 = d3sign * sqrt(r^2 + pz^2);
end

% 小工具：三元字串
function s = tern(cond,a,b), if cond, s=a; else, s=b; end, end
