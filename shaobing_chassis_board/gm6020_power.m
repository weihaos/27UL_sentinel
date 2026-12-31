%% 读取数据
data = readmatrix('3508_power.csv');

P     = data(:,1);   % 实际功率
Icmd  = data(:,2);   % PID.Output
rpm   = data(:,3);   % 转速

omega = rpm * 2*pi/60;   % 转成 rad/s

%% 构造矩阵（完全对应C代码）

X1 = Icmd .* omega;      % 第一项
X2 = omega.^2;           % k2 * ω^2
X3 = Icmd.^2;            % a * Icmd^2
X4 = ones(size(Icmd));   % constant

X = [X1 X2 X3 X4];

%% 拟合
theta = X \ P;

Kt_est = theta(1)
k2_est = theta(2)
a_est  = theta(3)
C_est  = theta(4)

%% 验证
P_fit = X*theta;

figure;
plot(P,'b'); hold on;
plot(P_fit,'r--');
legend('Real Power','Fitted Power');
grid on;