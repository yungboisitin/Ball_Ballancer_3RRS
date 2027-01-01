% Mo phong LQR (co khau tich phan) cho mot truc ban bong. Can Control System Toolbox.
clear; clc; close all
k = 0.6*9.8*pi/180;            % xdd = k*u  (u: do, x: m)

% 1) Thiet ke: trang thai z = [int(x-xref); x-xref; xdot]
A = [0 1 0; 0 0 1; 0 0 0];
B = [0; 0; k];
Q = diag([400 2000 300]);      % tang Q(2,2): nhanh hon | tang Q(3,3): em hon
R = 1;                         % tang R: goc nghieng nho hon
K = lqr(A, B, Q, R)            % [Ki Kp Kd] = [20 59.4 38.2]
Ki = K(1); Kp = K(2); Kd = K(3);
b  = 0.7;                      % trong so diem dat

% 2) He kin, trang thai [int(xref-x); x; xdot]
Acl = [0 -1 0; 0 0 1; k*Ki -k*Kp -k*Kd];
Br  = [1; 0; k*Kp*b];          % ngo vao diem dat
Bd  = [0; 0; k];               % ngo vao nhieu: do lech goc mat ban (do)
eig(Acl)                       % cac cuc phai co phan thuc am

sysx = ss(Acl, Br, [0 1 0], 0);
sysu = ss(Acl, Br, [Ki -Kp -Kd], Kp*b);
sysd = ss(Acl, Bd, [0 1 0], 0);

% 3) Buoc diem dat 30 mm
r = 0.03;  t = (0:0.001:8)';
x = r*step(sysx, t);  u = r*step(sysu, t);
info = stepinfo(x, t, r, 'SettlingTimeThreshold', 0.02)
fprintf('Goc nghieng cuc dai: %.2f do\n', max(abs(u)))

% 4) Mat ban lech 1 do
td = (0:0.001:12)';  xd = step(sysd, td);
fprintf('Lech cuc dai: %.1f mm, lech cuoi: %.2f mm\n', max(abs(xd))*1000, abs(xd(end))*1000)

figure
subplot(3,1,1); plot(t, x*1000); yline(r*1000,'k:'); grid on; ylabel('x (mm)')
subplot(3,1,2); plot(t, u); grid on; ylabel('u (do)')
subplot(3,1,3); plot(td, xd*1000); grid on; ylabel('x khi nhieu (mm)'); xlabel('t (s)')

% 5) Du tru on dinh (vong ho cat tai ngo vao doi tuong)
L = ss(A, B, K, 0);
S = allmargin(L)
