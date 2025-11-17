close all
clear all
clc

global a k_r1 k_r2 k_r3 pi_m pi_l
%% Primer movimiento
l1 = 0.7744;
l2 = 0.9184;
l3 = 0.9354;

%Posicion inicial
q = [-0.973898,2.193474, -1.281410]';
qi = q;
q_i = q;

%Pasos y tiempo total
%dt = 0.05 %Para ver la imagen mas fluida
dt = 0.01; % Con los valores solicitados
S = .75;
t_f = 1.5627;
%S = 5;
%Posicion final
xf = [0.7 0.7 0]';
%qf = [2.028105,-2.047434, 1.649797]';
qf = [0 0 0]';
[qf(1),qf(2),qf(3)] = ikinematics(l1,l2,l3,xf(1),xf(2),pi/2,'r');

q_plot = [];
qp_plot = [];
qpp_plot = [];
t_plot = [];


Ta = [1  0   0       0       0       0;
     0  1   0       0       0       0;
     0  0   1       0       0       0;
     1  S   S^2     S^3     S^4     S^5;
     0  1   2*S     3*S^2   4*S^3   5*S^4;
     0  0   2       6*S     12*S^2  20*S^3];
A = inv(Ta)*[qi zeros(3,1) zeros(3,1) qf zeros(3,1) zeros(3,1)]';
qd = q;
T = (0:dt:t_f)';
for t=0:dt:S

    [T01, T02, T03] = fkinematics(l1, l2, l3, qd(1), qd(2), qd(3));

    T12 = inv(T01)*T02;
    T23 = inv(T02)*T03;

    t_A = A'*[1 0 0; t 1 0; t^2 2*t 2; t^3 3*t^2 6*t;t^4 4*t^3 12*t^2;t^5 5*t^4 20*t^3];

    qd = t_A(1:3, 1);
    qpd = t_A(1:3, 2);
    qppd = t_A(1:3, 3);

    %qp = Ji*(qpd + K*(qd - qi));
    %qpp = Ji*Ji*qppd;
    %q = q + (qp*dt);

    cla
    Dibujar_Manipulador({T01 T12 T23},{'RRR'},0.1);
    view ([0,0,38.049529186963284]);
    plot3(xf(1), xf(2), xf(3), 'o', 'MarkerSize', 4, 'MarkerEdgeColor', 'r', 'MarkerFaceColor', 'r');
    xlabel('x')
    ylabel('y')
    axis([-1 1 -1 1 -0.2 1]*3)
    drawnow

    q_plot = [q_plot qd];
    qp_plot = [qp_plot qpd];
    qpp_plot = [qpp_plot qppd];
    t_plot = [t_plot t];


end

%% Segundo movimiento

%Posicion inicial
qi = qd;

[T01,T02,T03] = fkinematics(l1, l2, l3, qi(1), qi(2), qi(3));
xi = T03 (1:3, 4);

%Pasos y tiempo total
S = 1.5627 -S;

%Posicion final
xf = [0.5205 1.6108 0]';
qf = [-0.296865,2.047434, -0.120101]';

Ta = [1  0   0       0       0       0;
     0  1   0       0       0       0;
     0  0   1       0       0       0;
     1  S   S^2     S^3     S^4     S^5;
     0  1   2*S     3*S^2   4*S^3   5*S^4;
     0  0   2       6*S     12*S^2  20*S^3];
A = inv(Ta)*[qi zeros(3,1) zeros(3,1) qf zeros(3,1) zeros(3,1)]';

for t1=dt:dt:S
    % T04 = T01(q(1))*T12(q(2))*T23(q(3))*T34(q(4));
    [T01, T02, T03] = fkinematics(l1, l2, l3, qd(1), qd(2), qd(3));

    T12 = inv(T01)*T02;
    T23 = inv(T02)*T03;

    t_A = A'*[1 0 0; t1 1 0; t1^2 2*t1 2; t1^3 3*t1^2 6*t1;t1^4 4*t1^3 12*t1^2;t1^5 5*t1^4 20*t1^3];

    qd = t_A(1:3, 1);
    qpd = t_A(1:3, 2);
    qppd = t_A(1:3, 3);

    cla
    Dibujar_Manipulador({T01 T12 T23},{'RRR'},0.1);
    view ([0,0,38.049529186963284]);
    plot3(xf(1), xf(2), xf(3), 'o', 'MarkerSize', 4, 'MarkerEdgeColor', 'r', 'MarkerFaceColor', 'r');
    xlabel('x')
    ylabel('y')
    axis([-1 1 -1 1 -0.2 1]*3)
    drawnow

    q_plot = [q_plot qd];
    qp_plot = [qp_plot qpd];
    qpp_plot = [qpp_plot qppd];
    t_plot = [t_plot t+t1];


end
q_d = q_plot;
dq_d = qp_plot;
ddq_d = qpp_plot;

%  Pos articular / tiempo.
figure
hold on
grid on
plot(t_plot, q_plot');
title('Posicion articular / tiempo.');
legend('\theta 1','\theta 2','\theta 3')
xlabel('Segundos');
ylabel('rad');

%   Vel articular / tiempo.
figure
hold on
grid on
plot(t_plot, qp_plot');
title('Velocidad articular / tiempo.');
legend('\theta 1','\theta 2','\theta 3')
xlabel('Segundos');
ylabel('rad/seg');

%   Ace articular / tiempo.
figure
hold on
grid on
plot(t_plot, qpp_plot');
title('Aceleracion articular / tiempo.');
legend('\theta 1','\theta 2','\theta 3')
xlabel('Segundos');
ylabel('rad/seg^2');


%% Dinamica y ganancias

% link parameters
  % lengths
    a  = [0.7744;0.9184;0.9354];

  % masses
    m_l1  = 38.7192;
    m_l2  = 45.9193;
    m_l3  = 46.7680;

  % distances of centers of mass from joint axes
    l_1  =  a(1)*0.5;
    l_2  =  a(2)*0.5;
    l_3  =  a(3)*0.5;

  % inertia moments relative to the centers of mass
    I_l1 = 10;
    I_l2 = I_l1;
    I_l3 = I_l1;

% motor parameters
  % masses
    m_m1 = 5;
    m_m2 = 5;
    m_m3 = 5;

  % inertia moments
    I_m1 = 0.01;
    I_m2 = 0.01;
    I_m3 = 0.01;

  % transmission ratios
    k_r1 = 100;
    k_r2 = 100;
    k_r3 = 100;

% augmented link parameters
  % masses
    m_1 = m_l1 + m_l2 + m_l3;
    m_2 = m_l2 + m_l3;
    m_3 = m_l3;

  % first moments of inertia
    m1_lC1 = m_l1*(l_1 - a(1));
    m2_lC2 = m_l2*(l_2 - a(2));
    m3_lC3 = m_l3*(l_3 - a(3));

    % inertia moments relative to origins of link frames
    I_1 = I_l1 + m_l1*(l_1 - a(1))^2 + I_m2 + I_m3;
    I_2 = I_l2 + m_l2*(l_2 - a(2))^2 + I_m3;
    I_3 = I_l3 + m_l3*(l_3 - a(3))^2;  

    % minimum set of dynamic parameters
    pi_m(1) = a(1)*m_1 + m1_lC1 + a(1)*m_2 + a(1)*m_3;
    pi_m(2) = a(1)*m1_lC1 + I_1 + k_r1^2*I_m1;
    pi_m(3) = a(2)*m_2 + m2_lC2 + a(2)*m_3;
    pi_m(4) = a(2)*m2_lC2 + I_2;
    pi_m(5) = a(3)*m_3 + m3_lC3;
    pi_m(6) = a(3)*m3_lC3 + I_3;
    pi_m(7) = I_m2;
    pi_m(8) = I_m3; 

    % Carga
    % mass
      m_pl  = 0;
    
    % inertia moment relative to the center of mass
      I_pl = 0;
    
    % link 2 + load parameters
      % mass [kg]
        m_3 = m_3 + m_pl;
    
      % inertia first moment
        m3_lC3 = m3_lC3;
    
      % inertia moment
        I_3 = I_3;
    
     % minimum set of dynamic parameters
        pi_l(1) = a(1)*m_1 + m1_lC1 + a(1)*m_2 + a(1)*m_3;
        pi_l(2) = a(1)*m1_lC1 + I_1 + k_r1^2*I_m1;
        pi_l(3) = a(2)*m_2 + m2_lC2 + a(2)*m_3;
        pi_l(4) = a(2)*m2_lC2 + I_2;
        pi_l(5) = a(3)*m_3 + m3_lC3;
        pi_l(6) = a(3)*m3_lC3 + I_3;
        pi_l(7) = I_m2;
        pi_l(8) = I_m3;

     % joint actuator parameters
      K_r = diag([k_r1 k_r2 k_r3]);
      % F_v = K_r*diag([0.01 0.01 0.01])*K_r;
      R_a = diag([10 10 10]);
      k_t = diag([2 2 2]);
      k_v = diag([2 2 2]);
      G_v =  diag([1 1 1]);
      k_tp = diag([1 1 1]);
      k_tv = diag([1 1 1]);
      G_r = K_r*k_t*inv(R_a)*G_v;
      K_pr = R_a*inv(k_t*K_r);
      F_e = K_r*k_t*inv(R_a)*k_v*K_r;
    
      I1 = (I_l1 + m_l1*l_1^2 + I_m2 + m_m2*a(1)^2 + I_m3 + m_m3*a(1)^2)/(k_r1*k_r1) + I_m1;
      I2 = (I_l2 + m_l2*l_2^2 + I_m3 + m_m3*a(2)^2)/(k_r2*k_r2)  + I_m2;
      I3 = (I_l3 + m_l3*l_3^2 + m_pl*a(3)^2 + I_pl)/(k_r3*k_r3)  + I_m3;
    
      Im = diag([I1 I2 I3]);
      T_m = R_a*Im*inv(k_t*k_v);
      k_m = inv(k_v);
    
    % sample time of controller
      Tc = dt;
      
    % design equations of the controller gains
     %K_v = 2*zeta*omega_n*inv(k_m)*inv(k_tv);
     %K_p = omega_n*omega_n*inv(k_m)*inv(k_tp)*inv(K_v);
    
    % controller gains
      % if c==0,
      %    % omega_n = 5; zeta = 0.5; 
      %    K_v = 10*diag([1 1 1]);
      %    K_p = 5*diag([1 1 1]);
      % else
      %   % omega_n = 10; zeta = 0.8; 
      %   K_v = 32*diag([1 1 1]);
      %   K_p = 6.25*diag([1 1 1]);
      % end
    
      K_v = 10*diag([1 1 1]);
      K_p = 5*diag([1 1 1]);
    % trasducer constants and feeforward gains from joint variables to 
      k_tp = K_r*k_tp;
      k_tv = K_r*k_tv;
      k_fp = k_tp;
      k_fv = k_tv;
      k_fa = K_r*k_v*inv(K_v);

      % discrete PI
      Ac = zeros(3,3);
      Bc = eye(3,3);
      Cc = eye(3,3);
      Dc = T_m;
      [Ad,Bd,Cd,Dd] =c2dm(Ac,Bc,Cc,Dc,Tc,'zoh');
    
    % duration of simulation
      t_d = t_f;
    
    % trajectory generation
      %tra_4;
      %tra_4_choque;
    
    % sample time for plots
      Ts = Tc;

%% FUNCIONES

function [T01, T02, T03]  = fkinematics(links1,links2,links3,theta1,theta2,theta3)
    % Forward kinematics for 3-Link Planar Manipulator
    % Inputs:
    % links1,links2,links3 are length of each links in the robotic arm
    % base is the length of base of the robotic arm
    % theta1,theta2,theta3 are joint angles in reference to x-axis

    format compact
    format short

    L12 = links1;
    L23 = links2;
    L34 = links3;
    J1 = theta1;
    J2 = theta2;
    J3 = theta3;

    %joint equation
    x2 = L12*cos(J1);
    x3 = L23*cos(J1+J2)+ x2;
    xe = L34*cos(J1+J2+J3) + x3;
    y2 = L12*sin(J1);
    y3 = L23*sin(J1+J2)+ y2;
    ye = L34*sin(J1+J2+J3) + y3;
    gamma = J1+J2+J3;

    % Create homogeneous transformation matrix
    T03 = [cos(gamma), -sin(gamma), 0, xe;
        sin(gamma),  cos(gamma), 0, ye;
        0,          0,          1, 0;
        0,          0,          0, 1];

    % Create homogeneous transformation matrix
    T02 = [cos(J1+J2), -sin(J1+J2), 0, x3;
        sin(J1+J2),  cos(J1+J2), 0, y3;
        0,          0,          1, 0;
        0,          0,          0, 1];


    % Create homogeneous transformation matrix
    T01 = [cos(J1), -sin(J1), 0, x2;
        sin(J1),  cos(J1), 0, y2;
        0,          0,          1, 0;
        0,          0,          0, 1];

    % fprintf('The position of the end-effector is (%f, %f) and orientation is(%f)\n',xe,ye,gamma)

    %plotting the links
    r = L12 + L23 + L34;
    daspect([1,1,1])
    rectangle('Position',[-r,-r,2*r,2*r],'Curvature',[1,1],...
        'LineStyle',':')
    hold on
    axis([-r r -r r])
    line([0 x2], [0 y2])
    line([x2 x3],[y2 y3])
    line([x3 xe],[y3 ye])
    line([0 0], [-r/10 r/10], 'Color', 'r')
    line([-r/10 r/10], [0 0], 'Color', 'r')
    hold on
    plot([0 x2 x3],[0 y2 y3],'o')
    plot([xe],[ye],'o','Color','r')
    grid on
    xlabel('x-axis')
    ylabel('y-axis')
    title('Forward Kinematics 3-Link Planar Manipulator')
end


function [J1a,J2a,J3a] = ikinematics(links1, links2, links3, positionx, positiony, gamma, clr)
% Inverse kinematics for 3-Link Planar Manipulator
% Inputs:
% links1,links2,links3 are length of each links in the robotic arm
% base is the length of base of the robotic arm
% positionx,positiony are joint angles in reference to x-axis
% gamma is the orientation

format compact
format short

L12 = links1;
L23 = links2;
L34 = links3;
xe = positionx;
ye = positiony;
g = gamma;

%position P3
x3 = xe-(L34*cos(g));
y3 = ye-(L34*sin(g));
C = sqrt(x3^2 + y3^2);

if (L12+L23) > C
    %angle a and B
    a = acos((L12^2 + L23^2 - C^2 )/(2*L12*L23));
    B = acos((L12^2 + C^2 - L23^2 )/(2*L12*C));

    %joint angles elbow-down
    J1a = atan2(y3,x3)-B;
    J2a = pi-a;
    J3a = g - J1a -J2a;

    %joint angles elbow-up
    J1b = atan2(y3,x3)+B;
    J2b = -(pi-a);
    J3b = g - J1b - J2b;

    %fprintf('The joint 1, 2 and 3 angles are (%f,%f, %f) respectively for elbow-down configuration.\n',J1a,J2a,J3a)
    %fprintf('The joint 1, 2 and 3 angles are (%f,%f, %f) respectively for elbow-up configuration.\n',J1b,J2b,J3b)
else 
    disp('     Dimension error!')
    disp('     End-effecter is outside the workspace.')
    assert(false)
    return
end
x2a = L12*cos(J1a);
y2a = L12*sin(J1a);
x2b = L12*cos(J1b);
y2b = L12*sin(J1b);
r = L12 + L23 + L34;
daspect([1,1,1])
rectangle('Position',[-r,-r,2*r,2*r],'Curvature',[1,1],...
    'LineStyle',':')
line([0 x2a], [0 y2a],'Color',clr)
line([x2a x3], [y2a y3],'Color',clr)
line([x3 xe], [y3 ye],'Color',clr)
line([0 x2b], [0 y2b],'Color',clr,'LineStyle','--')
line([x2b x3], [y2b y3],'Color',clr,'LineStyle','--')
line([x3 xe], [y3 ye],'Color',clr,'LineStyle','--')
%line([0 xe], [0 ye],'Color','r')
line([0 0], [-r/10 r/10], 'Color', 'k')
line([-r/10 r/10], [0 0], 'Color', 'k')
hold on
plot([0 x2a x3],[0 y2a y3],'o','Color',clr)
plot([x2b],[y2b],'o','Color',clr)
plot([xe],[ye],'o', 'Color', 'k')
grid on
xlabel('x-axis')
ylabel('y-axis')
title('Inverse Kinematics 3-Links Planar Manipulator')
end

%%
function Dibujar_Manipulador (A,Q,S)
    if nargin==2
        S = 0.05;
    end

    grid on
    hold on

    [~,n] = size(A);
    T = zeros(4,4,n);

    T(:,:,1) = A{1};

    Dibujar_Marco_Referencia(eye(4,4),S,0)

    if Q{1}(1)=='R'
        Dibujar_Rotacional(eye(4,4),S)
    else
        Dibujar_Prismatica(eye(4,4),S)
    end

    line([0 T(1,4,1)],[0 T(2,4,1)],[0 T(3,4,1)],'color',[0 0 0],'LineWidth',1,'LineStyle','--')

    for i=2:n
        T(:,:,i) = T(:,:,i-1)*A{i};

        if norm(T(1:3,4,i-1)-T(1:3,4,i))
            Dibujar_Marco_Referencia(T(:,:,i-1),S,i-1)
        else
            Dibujar_Marco_Referencia(T(:,:,i-1),2*S,i-1)
        end

        if Q{1}(i)=='R'
            Dibujar_Rotacional(T(:,:,i-1),S)
        else
            Dibujar_Prismatica(T(:,:,i-1),S)
        end

        line([T(1,4,i-1) T(1,4,i)],[T(2,4,i-1) T(2,4,i)],[T(3,4,i-1) T(3,4,i)],'color',[0 0 0],'LineWidth',1,'LineStyle','--')
    end

    Dibujar_Marco_Referencia(T(:,:,n),S,n)

    cx1 = -0.5476;
    cy1 = -0.5476;
    r1 = 0.1936;
    
    cx2 = 1.1970;
    cy2 = 1.1970;
    r2 = 0.2296;
    
    axis equal; 
    hold on;
    
    % Plotear círculos usando viscircles
    viscircles([cx1, cy1], r1, 'Color', 'b');
    viscircles([cx2, cy2], r2, 'Color', 'r');

    view([-60 30])
    axis equal
end

%%
function Dibujar_Rotacional (T,S)
    if nargin==1
        S = 0.05;
    end

    n = 50;
    r = S;

    alpha = linspace(-pi,pi,n);
    Xl = r*cos(alpha)';
    Yl = r*sin(alpha)';
    Zl = S*ones(n,1);

    Xu = Xl;
    Yu = Yl;
    Zu = -Zl;

    XYZ = [Xl Yl Zl ones(n,1)]*T';
    Xl = XYZ(:,1);
    Yl = XYZ(:,2);
    Zl = XYZ(:,3);

    XYZ = [Xu Yu Zu ones(n,1)]*T';
    Xu = XYZ(:,1);
    Yu = XYZ(:,2);
    Zu = XYZ(:,3);

    fill3(Xl,Yl,Zl,'blue','FaceAlpha',0.0,'LineWidth',1);
    fill3(Xu,Yu,Zu,'blue','FaceAlpha',0.0,'LineWidth',1);

    line([Xl(1) Xu(1)],[Yl(1) Yu(1)],[Zl(1) Zu(1)],'color',[0 0 0],'linewidth',1)
    line([Xl(13) Xu(13)],[Yl(13) Yu(13)],[Zl(13) Zu(13)],'color',[0 0 0],'linewidth',1)
    line([Xl(26) Xu(26)],[Yl(26) Yu(26)],[Zl(26) Zu(26)],'color',[0 0 0],'linewidth',1)
    line([Xl(38) Xu(38)],[Yl(38) Yu(38)],[Zl(38) Zu(38)],'color',[0 0 0],'linewidth',1)
end

%%
function Dibujar_Prismatica (T,S)
    if nargin==1
        S = 0.05;
    end

    X = S*[-1 -1 -1 -1 -1 1; 1 -1 1 1 1 1; 1 -1 1 1 1 1; -1 -1 -1 -1 -1 1];
    Y = S*[-1 -1 -1 -1 1 -1; -1 1 -1 -1 1 1; -1 1 1 1 1 1; -1 -1 1 1 1 -1];
    Z = S*[-1 -1 1 -1 -1 -1; -1 -1 1 -1 -1 -1; 1 1 1 -1 1 1; 1 1 1 -1 1 1];

    Yf = X(:,3);
    Xf = Y(:,3);
    Zf = Z(:,3) + S*0.2;

    XYZ = [reshape(X,24,1) reshape(Y,24,1) reshape(Z,24,1) ones(24,1)]*T';
    X = reshape(XYZ(:,1),4,6);
    Y = reshape(XYZ(:,2),4,6);
    Z = reshape(XYZ(:,3),4,6);

    XYZ = [Xf Yf Zf ones(4,1)]*T';
    Xf = XYZ(:,1);
    Yf = XYZ(:,2);
    Zf = XYZ(:,3);

    fill3(X,Y,Z,'blue','FaceAlpha',0.0,'LineWidth',1)
    fill3(Xf,Yf,Zf,'blue','FaceAlpha',0.0,'LineWidth',1)
end

%%
function Dibujar_Marco_Referencia (T,S,indx)
    if nargin==1
        S = 0.05;
    end

    px = T*[1.5*S 0 0 1]';
    py = T*[0 1.5*S 0 1]';
    pz = T*[0 0 1.5*S 1]';

    t = T(1:3,4);

    line([t(1) px(1)],[t(2) px(2)],[t(3) px(3)],'color',[1 0 0],'LineWidth',2)
    line([t(1) py(1)],[t(2) py(2)],[t(3) py(3)],'color',[0 1 0],'LineWidth',2)
    line([t(1) pz(1)],[t(2) pz(2)],[t(3) pz(3)],'color',[0 0 1],'LineWidth',2)

    indx = num2str(indx);
    %text(px(1),px(2),px(3),['x_' indx],'Color','blue','FontSize',15)
    %text(py(1),py(2),py(3),['y_' indx],'Color','blue','FontSize',15)
    %text(pz(1),pz(2),pz(3),['z_' indx],'Color','blue','FontSize',15)
end