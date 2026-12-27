% Adapted for Gimbal from Kevin79111/Doubleyaw 62cc6c7 (Apache-2.0). YAML output.
%% 双Yaw云台LQR控制器设计
% Double Yaw Gimbal LQR Controller Design
%
% 功能：为双yaw轴云台机构设计离线LQR增益矩阵
% Function: Design offline LQR gain matrix for double-yaw gimbal mechanism
%
% 状态向量定义（方案B）：E = [actual - target]
% State vector definition (Scheme B): E = [actual - target]
%   E(1) = psi - psi_target：末端yaw角误差 (rad)
%   E(2) = qs：小轴关节角（相对大轴，target=0回中）(rad)
%   E(3) = qb_dot：大轴角速度 (rad/s)，代码中为 -motor_yaw_big_feedback_.omega
%   E(4) = psi_dot：末端（小轴）绝对角速度 (rad/s)，代码中为 yaw_omega_（正值→Euler增大）
%          陀螺仪测的是 qb_dot + qs_dot，不再是小轴相对角速度
%
% 控制输入：u = [tau_b, tau_s]^T (N·m)
%
% 控制律（匹配 Doubleyaw.hpp）：
%   tau_big   = -K[0] * E  （负反馈）
%   tau_small = +K[1] * E  （正反馈，因电机物理方向相反）
%
% 物理映射（Doubleyaw.hpp）：
%   Small yaw: positive torque → Euler angle increases
%   Big yaw:   negative torque → Euler angle increases
%
% 作者：Claude Opus 5.5
% 日期：2024

clear; clc; close all;

%% ========== 物理参数 ==========

% 惯量参数（从 Doubleyaw.hpp）
J_s = 0.005005765;  % 小轴转动惯量 (kg·m^2)
J_b = 0.02002;  % 大轴转动惯量 (kg·m^2)
% 控制周期
T = 0.002;  % 2ms 控制周期 (s)

fprintf('=== 物理参数 ===\n');
fprintf('小轴惯量 J_s = %.9f kg·m^2\n', J_s);
fprintf('大轴惯量 J_b = %.9f kg·m^2\n', J_b);
fprintf('控制周期 T = %.3f ms\n', T * 1000);
fprintf('\n');

%% ========== 连续时间状态空间模型 ==========

% 状态方程: E_dot = A * E + B * u
%
% 推导（方案B：E = actual - target，target固定；E(4) 为陀螺仪测得的末端绝对角速度）：
%   E(1)_dot = psi_dot                    = E(4)
%   E(2)_dot = qs_dot = psi_dot - qb_dot  = E(4) - E(3)
%   E(3)_dot = qb_ddot  = (tau_b - tau_s) / J_b   （小轴电机反作用力矩作用在大轴上）
%   E(4)_dot = psi_ddot = tau_s / J_s             （末端只受小轴电机力矩）
%   其中 tau_b、tau_s 是物理力矩（正值使 Euler 增大）；
%   J_s 为末端（小轴及其负载）惯量，J_b 为不含末端的大轴惯量。
%
% 代码力矩与物理力矩的关系（物理映射：大yaw负力矩→Euler增大，小yaw正力矩→Euler增大）：
%   tau_b = -tau_big,  tau_s = +tau_small
%
% dlqr 的输入 u_design 满足 u_design = -K*E，而代码中：
%   tau_big   = -K[0]*E = u_design(1)   →  tau_b = -u_design(1)
%   tau_small = +K[1]*E = -u_design(2)  →  tau_s = -u_design(2)
% 代入得：
%   E(3)_dot = (-u1 + u2) / J_b
%   E(4)_dot = -u2 / J_s
%
% 注意：实际代码中控制律（Doubleyaw.hpp）：
%       tau_big   = -K[0]*E    （负反馈）
%       tau_small = +K[1]*E    （正反馈）
%
% 为使标准LQR设计的 u = -K*E 对应这个控制律：
% 大轴：dlqr给出 u_big = -K_design[0]*E，代码中 tau_big = u_big = -K[0]*E
%       所以需要 B_big 使得 E_dot[3] = B_big * u_big
%       因为 u_big = -K[0]*E（代码形式）= dlqr的输入
%       所以 E_dot[3] = qb_ddot = -tau_big/J_b = -(-K[0]*E)/J_b = K[0]*E/J_b
%       而 B_big * u_big = B_big * (-K[0]*E) = -B_big*K[0]*E
%       为了相等：-B_big*K[0]*E = K[0]*E/J_b  →  B_big = -1/J_b
%
% 小轴：dlqr给出 u_small = -K_design[1]*E，代码中 tau_small = +K[1]*E
%       所以 u_small ≠ tau_small，需要 B_small = -1/J_s 使得 -(-K[1]*E) = +K[1]*E
%
% 矩阵形式（设计系统）：
%   | psi_dot   |   | 0  0  0  1 |   | psi    |   |  0        0     |
%   | qs_dot    | = | 0  0 -1  1 | * | qs     | + |  0        0     | * u_design
%   | qb_ddot   |   | 0  0  0  0 |   | qb_d   |   | -1/J_b    1/J_b |
%   | psi_ddot  |   | 0  0  0  0 |   | psi_d  |   |  0       -1/J_s |

A_c = [
    0, 0,  0, 1;
    0, 0, -1, 1;
    0, 0,  0, 0;
    0, 0,  0, 0
];

B_c = [
    0,         0;
    0,         0;
   -1/J_b,     1/J_b;  % 大轴：自身力矩 + 小轴电机反作用力矩
    0,        -1/J_s   % 末端：只受小轴电机力矩
];

fprintf('=== 连续时间系统矩阵 ===\n');
fprintf('A_c =\n');
disp(A_c);
fprintf('B_c (对应大轴负反馈、小轴正反馈) =\n');
disp(B_c);

% 能控性检验
Co = ctrb(A_c, B_c);
rank_Co = rank(Co);
fprintf('能控性矩阵秩: %d (系统维数: %d)\n', rank_Co, size(A_c, 1));
if rank_Co == size(A_c, 1)
    fprintf('✓ 系统完全能控\n');
else
    warning('✗ 系统不完全能控！');
end
fprintf('\n');

%% ========== 离散化 ==========

% 使用零阶保持器（ZOH）离散化
sys_c = ss(A_c, B_c, eye(4), zeros(4, 2));
sys_d = c2d(sys_c, T, 'zoh');

A_d = sys_d.A;
B_d = sys_d.B;

fprintf('=== 离散时间系统矩阵（T=%.1fms）===\n', T*1000);
fprintf('A_d =\n');
disp(A_d);
fprintf('B_d =\n');
disp(B_d);

%% ========== LQR 权重矩阵设计 ==========

% 权重矩阵设计指南：
% Q 矩阵：状态误差权重（越大越重视该状态的调节）
%   q1：末端角误差权重 - 增大可提高跟踪精度
%   q2：小轴回中权重 - 增大可增强回中能力
%   q3：大轴角速度权重 - 增大可抑制大轴振荡
%   q4：小轴角速度权重 - 增大可抑制小轴振荡
%
% R 矩阵：控制输入代价（越大越节省控制力矩）
%   r1：大轴力矩代价
%   r2：小轴力矩代价

% 推荐起点（平衡方案）
q1 = 140;   % 末端角误差权重
q2 = 30;    % 小轴回中权重
q3 = 0.001;     % 大轴角速度权重
q4 = 0.001;     % 小轴角速度权重
r1 = 0.05;   % 大轴力矩代价
r2 = 0.25;   % 小轴力矩代价

Q = diag([q1, q2, q3, q4]);
R = diag([r1, r2]);

fprintf('=== LQR 权重矩阵 ===\n');
fprintf('Q = diag([%.1f, %.1f, %.1f, %.1f])\n', q1, q2, q3, q4);
fprintf('R = diag([%.2f, %.2f])\n', r1, r2);
fprintf('\n');

%% ========== 求解离散时间LQR ==========

% 求解 LQR
[K_design, S, e] = dlqr(A_d, B_d, Q, R);

% 转换为实际物理控制律的增益
% 标准LQR给出：u_design = -K_design*E
% 实际物理控制律：tau_big = -K_big*E, tau_small = +K_small*E
% 因为 B矩阵中大轴正常、小轴取反，所以：
%   K[0] = K_design(1,:)    （大轴，负反馈）
%   K[1] = K_design(2,:)    （小轴，正反馈）
K_free = K_design;

%% ========== 结构约束：小轴回中增益 K(2,2) = 0 ==========
%
% 目的：小轴回中误差 E(2) 只进入大轴力矩，不直接进入小轴力矩。
% 直接把 dlqr 结果的 K(2,2) 置 0 会破坏其余增益的配合，所以在约束
% K(2,2)=0 下重新优化其余 7 个增益：
%   min J(K) = trace(P*X0),  P = F'*P*F + Q + K'*R*K,  F = A_d - B_d*K
% 梯度：dJ/dK = 2*((R + B_d'*P*B_d)*K - B_d'*P*A_d)*L,  L = F*L*F' + X0
% 用 BFGS 求解，初值取 dlqr 结果把 K(2,2) 置 0 之后的增益。

X0 = eye(4);                       % 初始误差协方差（各状态等权）
free_idx = setdiff(1:8, sub2ind([2 4], 2, 2));  % K(:) 按列展开，去掉 K(2,2)
lqr_cost = @(k) constrained_lqr_cost(k, free_idx, A_d, B_d, Q, R, X0);

k = K_free(free_idx).';
[J, g] = lqr_cost(k);
H = eye(numel(k)) * 1e-6;
for iter = 1:3000
    d = -H * g;
    if g' * d >= 0
        H = eye(numel(k)) * 1e-6;
        d = -H * g;
    end
    a = 1;
    while true
        k_new = k + a * d;
        [J_new, g_new] = lqr_cost(k_new);
        if J_new <= J + 1e-4 * a * (g' * d) || a < 1e-20
            break;
        end
        a = a / 2;
    end
    s = k_new - k;
    y = g_new - g;
    k = k_new; J = J_new; g = g_new;
    sy = s' * y;
    if sy > 1e-30
        Hy = H * y;
        H = H + (sy + y' * Hy) * (s * s') / sy^2 - (Hy * s' + s * Hy') / sy;
    end
    if max(abs(g)) < 1e-8
        break;
    end
end

K = zeros(2, 4);
K(free_idx) = k;

J_free = trace(dlyap((A_d - B_d*K_free)', Q + K_free'*R*K_free) * X0);
e = eig(A_d - B_d * K);

fprintf('=== 无约束 dlqr 增益（参考）===\n');
disp(K_free);
fprintf('=== 约束 K(2,2)=0 后的增益 ===\n');
fprintf('BFGS 迭代 %d 次，max|grad| = %.2e\n', iter, max(abs(g)));
fprintf('代价 J: 无约束 %.4f, 约束后 %.4f (+%.2f%%)\n', J_free, J, 100 * (J / J_free - 1));

fprintf('=== LQR 增益矩阵 K（实际物理控制律）===\n');
fprintf('控制律：tau_big = -K[0]*E, tau_small = +K[1]*E\n');
fprintf('K =\n');
disp(K);

fprintf('闭环极点（离散时间）:\n');
for i = 1:length(e)
    fprintf('  λ_%d = %.6f (|λ| = %.6f)\n', i, e(i), abs(e(i)));
end

% 稳定性检查
max_pole_mag = max(abs(e));
fprintf('\n最大极点模值: %.6f\n', max_pole_mag);
if max_pole_mag < 1
    fprintf('✓ 闭环系统稳定（所有极点在单位圆内）\n');
else
    warning('✗ 闭环系统不稳定！');
end
fprintf('\n');

for row=1:2
  for col=1:4
    fprintf('k%d%d: %.12f\n',row,col,K(row,col));
  end
end
%% ========== 局部函数 ==========

function [J, grad] = constrained_lqr_cost(k, free_idx, A_d, B_d, Q, R, X0)
% 约束 LQR 代价及梯度；闭环不稳定时返回 Inf
K = zeros(size(B_d, 2), size(A_d, 1));
K(free_idx) = k;
F = A_d - B_d * K;
if max(abs(eig(F))) >= 1
    J = Inf;
    grad = zeros(size(k));
    return;
end
P = dlyap(F', Q + K' * R * K);
L = dlyap(F, X0);
J = trace(P * X0);
G = 2 * ((R + B_d' * P * B_d) * K - B_d' * P * A_d) * L;
grad = G(free_idx).';
end
