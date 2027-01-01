% plot_report_figures.m - ve lai 3 do thi cua bao cao (can Control System Toolbox)
clear; clc; close all
h = 70;  l1 = 30;  l2 = 70;  a = 110;      % mm

%% 1) Vung roll - pitch dat duoc (IK giai tich)
roll = -24:0.2:24;   pitch = -20:0.2:26;
Z = zeros(numel(pitch), numel(roll));
for i = 1:numel(pitch)
    for j = 1:numel(roll)
        Z(i,j) = reachable(roll(j), pitch(i), h, l1, l2, a);
    end
end
f1 = figure('Color','w','Position',[100 100 620 540]);
contourf(roll, pitch, Z, [0.5 0.5], 'LineColor',[0.12 0.31 0.61], 'LineWidth',1.2); hold on
colormap(f1, [0.79 0.85 0.97])
p1 = plot([-10 10 10 -10 -10], [-10 -10 10 10 -10], 'r--', 'LineWidth',1.2);
xline(0,'k');  yline(0,'k');  grid on;  axis equal;  axis([-24 24 -20 26])
set(gca,'Layer','top')
xlabel('Roll \alpha (deg)');  ylabel('Pitch \beta (deg)')
legend(p1, '\pm10^\circ control limit', 'Location','northeast')
exportgraphics(f1, 'workspace.png', 'Resolution',200)

%% 2) Goc servo theo roll / pitch (dung ham IK cua Simulink)
x = linspace(-10, 10, 201);
T1 = zeros(numel(x),3);  T2 = zeros(numel(x),3);
for i = 1:numel(x)
    T1(i,:) = fcn([x(i); 0], h, l1, l2, a)';
    T2(i,:) = fcn([0; x(i)], h, l1, l2, a)';
end
f2 = figure('Color','w','Position',[100 100 900 320]);
tiledlayout(1,2,'TileSpacing','compact')
sty = {'-','--',':'};  T = {T1, T2};  lab = {'Roll (deg)','Pitch (deg)'};
for k = 1:2
    ax(k) = nexttile; hold on; grid on; box on
    for i = 1:3
        plot(x, T{k}(:,i), sty{i}, 'LineWidth',1.4)
    end
    xlabel(lab{k})
end
linkaxes(ax,'y');  ylabel(ax(1),'Servo angle (deg)')
legend(ax(1), '\theta_1','\theta_2','\theta_3', 'Location','south')
exportgraphics(f2, 'servo_angles.png', 'Resolution',200)

%% 3) Buoc 30 mm va sai so nghieng 1 do (mo hinh tuyen tinh)
name = {'Model PID (30, 0, 20)', 'Designed PID', 'LQR'};
G    = [30 0 20 1; 60 20 40 0.7; 59.4 20 38.2 0.7];   % [Kp Ki Kd b]
sty  = {':','-','--'};
t1 = (0:0.001:8)';    t2 = (0:0.001:12)';
f3 = figure('Color','w','Position',[100 100 800 800]);
tiledlayout(3,1,'TileSpacing','compact')
for k = 1:3, ax3(k) = nexttile; hold on; grid on; box on; end
for c = 1:3
    sys = closedLoop(G(c,1), G(c,2), G(c,3), G(c,4));
    y = lsim(sys, [0.03*ones(size(t1)), zeros(size(t1))], t1);   % buoc 30 mm
    plot(ax3(1), t1, 1000*y(:,1), sty{c}, 'LineWidth',1.4)
    plot(ax3(2), t1, y(:,2),      sty{c}, 'LineWidth',1.4)
    y = lsim(sys, [zeros(size(t2)), ones(size(t2))], t2);        % nhieu 1 do
    plot(ax3(3), t2, 1000*y(:,1), sty{c}, 'LineWidth',1.4)
end
yline(ax3(1), 30, 'k', 'HandleVisibility','off')
title(ax3(1),'30 mm set-point step');     ylabel(ax3(1),'x (mm)')
ylabel(ax3(2),'Tilt command (deg)')
title(ax3(3),'1^\circ platform tilt error'); ylabel(ax3(3),'x (mm)')
xlabel(ax3(3),'Time (s)');  legend(ax3(1), name, 'Location','southeast')
exportgraphics(f3, 'pid.png', 'Resolution',200)

%% ----- Ham phu -----
function sys = closedLoop(Kp, Ki, Kd, b)
% trang thai: [x; v; f1; f2; tich phan; bo loc D],  vao: [x_ref; d],  ra: [x; u]
k = 0.6*9.8*pi/180;  tau = 0.01;  N = 100;
Cu = [-Kp-Kd*N, 0, 0, 0, Ki, Kd*N];   Du = [Kp*b, 0];
A = [0 1 0 0 0 0
     0 0 0 k 0 0
     Cu/tau + [0 0 -1/tau 0 0 0]
     0 0 1/tau -1/tau 0 0
    -1 0 0 0 0 0
     N 0 0 0 0 -N];
B = [0 0; 0 k; Du/tau; 0 0; 1 0; 0 0];
sys = ss(A, B, [1 0 0 0 0 0; Cu], [0 0; Du]);
end

function ok = reachable(al, be, h, l1, l2, a)
% l1: tay servo, l2: thanh tren.  ok = 1 neu ca 3 chan dat duoc, |theta| <= 90
LP = a;  LB = a - l1;
n = [sind(be); -sind(al)*cosd(be); cosd(al)*cosd(be)];
D1 = hypot(2*n(3), n(1) - sqrt(3)*n(2));
D2 = hypot(n(1), n(3));
D3 = hypot(2*n(3), n(1) + sqrt(3)*n(2));
A = [ -n(3)*LP/D1,  sqrt(3)*n(3)*LP/D1,  h + LP*(n(1)-sqrt(3)*n(2))/D1
       n(3)*LP/D2,  0,                   h - LP*n(1)/D2
      -n(3)*LP/D3, -sqrt(3)*n(3)*LP/D3,  h + LP*(n(1)+sqrt(3)*n(2))/D3 ];
phi = [120 0 240];  ok = 1;
for i = 1:3
    dx = A(i,1)*cosd(phi(i)) + A(i,2)*sind(phi(i)) - LB;   dz = A(i,3);
    d = hypot(dx, dz);
    if d > l1 + l2 || d < abs(l2 - l1), ok = 0; return, end
    g = acosd(max(-1, min(1, (l1^2 - l2^2 + d^2)/(2*d*l1))));
    th = atan2d(dz, dx) + [g, -g];
    [~, j] = max(cosd(th));                 % khuyu huong ra ngoai
    if abs(atan2d(sind(th(j)), cosd(th(j)))) > 90, ok = 0; return, end
end
end

function [thetas, valid] = fcn(angles, h, l1, l2, a)
    thetas = zeros(3, 1);
    valid = true;
    R = a - l1;
    if R <= 0
        R = 1.0;
    end
    max_angle_deg = 10.0;
    alpha_deg = max(min(angles(1), max_angle_deg), -max_angle_deg);
    beta_deg  = max(min(angles(2), max_angle_deg), -max_angle_deg);
    alpha = deg2rad(alpha_deg);
    beta = deg2rad(beta_deg);
    Rx = [1, 0, 0;
          0, cos(alpha), -sin(alpha);
          0, sin(alpha),  cos(alpha)];
    Ry = [cos(beta), 0, sin(beta);
          0, 1, 0;
         -sin(beta), 0, cos(beta)];
    R_mat = Rx * Ry;
    phi = [0; 120; 240] * pi / 180.0;
    center_pos = [0; 0; h]';
    for i = 1:3
        P_base_local = [a * cos(phi(i)), a * sin(phi(i)), 0];
        J3_i = center_pos + (R_mat * P_base_local')';
        X = J3_i(1); Y = J3_i(2); Z = J3_i(3);
        x3 = X * cos(phi(i)) + Y * sin(phi(i));
        y3 = -X * sin(phi(i)) + Y * cos(phi(i));
        z3 = Z;
        x1 = R;
        denom = 2 * (x3 - x1);
        if abs(denom) < 1e-4
            denom = sign(denom) * 1e-4;
            if denom == 0
                denom = 1e-4;
            end
        end
        M = - z3 / denom * 2;
        N = (l1^2 - l2^2 - x1^2 + x3^2 + y3^2 + z3^2) / denom;
        K = N - x1;
        A = M^2 + 1;
        B = 2 * M * K;
        C = K^2 - l1^2;
        delta = B^2 - 4 * A * C;
        if delta < 0
            delta = 0.0;
        end
        z2_1 = (-B + sqrt(delta)) / (2 * A + 1e-6);
        z2_2 = (-B - sqrt(delta)) / (2 * A + 1e-6);
        x2_1 = M * z2_1 + N;
        x2_2 = M * z2_2 + N;
        z2 = z2_1;
        x2 = x2_1;
        if x2_1 > x1
            z2 = z2_1;
            x2 = x2_1;
        elseif x2_2 > x1
            z2 = z2_2;
            x2 = x2_2;
        end
        theta_rad = atan2(z2, x2 - x1);
        thetas(i) = rad2deg(theta_rad);
    end
end
