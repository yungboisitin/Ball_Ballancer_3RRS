% Thiet ke va kiem tra PID, LQR tren mo hinh tuyen tinh cua ban bong (mot truc)
% Can Control System Toolbox
clear; clc
k  = 0.6*9.8*pi/180;          % xdd = k*u  (u: do, x: m)
s  = tf('s');
G  = k/s^2 * 1/(0.01*s+1)^2;  % kem bo loc dau vao khop 0.01 s
N  = 100;                     % bo loc dao ham
r  = 0.03;                    % buoc diem dat 30 mm

% --- PID da chon ---
% dat cuc wn=2.5, z=0.9, p=0.6 cho [87 37 50] (bo truoc do)
pid_g = [60 20 40];                                          % chon theo du tru tre lon nhat

% --- LQR co khau tich phan: trang thai [int(x-xref); x-xref; xdot] ---
A = [0 1 0; 0 0 1; 0 0 0];  B = [0; 0; k];
K = lqr(A, B, diag([400 2000 300]), 1);                        % [I P D]
lqr_g = [K(2) K(1) K(3)];                                      % [P I D]

sets  = {pid_g, lqr_g};  names = {'PID', 'LQR'};  b = 0.7;     % trong so diem dat, c = 0
figure; hold on; grid on
for i = 1:2
    g  = sets{i};
    Cr = b*g(1) + g(2)/s;                        % tu diem dat
    Cy = g(1) + g(2)/s + g(3)*N*s/(s+N);         % tu vi tri do
    T  = minreal(G*Cr/(1+G*Cy));
    t  = 0:0.001:8;  x = r*step(T, t);
    info = stepinfo(x, t, r, 'SettlingTimeThreshold', 0.02, 'RiseTimeLimits', [0.1 0.9]);
    fprintf('%s: P=%.1f I=%.1f D=%.1f | tr=%.2f s, ts=%.2f s, OS=%.1f %%, ess=%.2f mm\n', ...
        names{i}, g, info.RiseTime, info.SettlingTime, info.Overshoot, abs(r-x(end))*1000);
    plot(t, x*1000);
end
yline(r*1000, 'k:'); legend(names); xlabel('t (s)'); ylabel('x (mm)')
