function gen_robot(code)
    code
    rng(code);

    l1 = 0.5+0.5*rand()
    l2 = 0.5+0.5*rand()
    l3 = 0.5+0.5*rand()


    m1 = 50*l1
    m2 = 50*l2
    m3 = 50*l3

    cx1 = -l1*cos(pi/4)
    cy1 = -l1*sin(pi/4)
    r1 =  l1/4

    cx2 = (l1+l2)*cos(pi/4)
    cy2 = (l1+l2)*sin(pi/4)
    r2 = l2/4

    if rand() > 0.5
        s = true;
    else
        s = false;
    end

    if s
        q = pi*(3/8)+(1/8)*pi*rand();
        xi = (l1+l2)*cos(q)
        yi = (l1+l2)*sin(q)
        ti = q+(1/8)*pi*rand();

        q = pi*(1/8)-(1/8)*pi*rand();
        xd = (l1+l2)*cos(q)
        yd = (l1+l2)*sin(q)
        td = q-(1/8)*pi*rand();
    else
        q = pi*(1/8)-(1/8)*pi*rand();
        xi = (l1+l2)*cos(q)
        yi = (l1+l2)*sin(q)
        ti = q-(1/8)*pi*rand();

        q = pi*(3/8)+(1/8)*pi*rand();
        xd = (l1+l2)*cos(q)
        yd = (l1+l2)*sin(q)
        td = q+(1/8)*pi*rand();
    end
    

    time = 10*rand()


    ikinematics(l1, l2, l3, xi, yi, ti,'b')
    ikinematics(l1, l2, l3, xd, yd, td, 'g')

    viscircles([cx1 cy1], r1,'Color','r');
    viscircles([cx2 cy2], r2,'Color','m');
   
    %fkinematics(l1,l2,l3,q,0,0)
    

end


function fkinematics(links1,links2,links3,theta1,theta2,theta3)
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
    fprintf('The position of the end-effector is (%f, %f) and orientation is(%f)\n',xe,ye,gamma)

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

function ikinematics(links1, links2, links3, positionx, positiony, gamma, clr)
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

    fprintf('The joint 1, 2 and 3 angles are (%f,%f, %f) respectively for elbow-down configuration.\n',J1a,J2a,J3a)
    fprintf('The joint 1, 2 and 3 angles are (%f,%f, %f) respectively for elbow-up configuration.\n',J1b,J2b,J3b)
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