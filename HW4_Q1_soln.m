%Inverse Kinematics for 3R Leg Robot
create_traj;
traj_data = xlsread("hw4_traj.xls");

time = traj_data(:,1);
pos_x = traj_data(:,2);
pos_y = traj_data(:,3);
angle = traj_data(:,4);

Lu = 50.8; %cm
Ll = 50.8; %cm

theta = [.01;-.01;.01]; % [θ1; θ2; θ3] in radians
dt = time(2)-time(1); %time step interval

%Initialize storage arrays
theta_history = zeros(length(time),3);
theta_history(1,:) = theta';

%Compute velocities using deriv3pt
vx = deriv3pt(pos_x,dt);
vy = deriv3pt(pos_y, dt); 
omega = deriv3pt(angle, dt);

%Ensure all velocity arrays have the same length 
length(vx)
length(vy)
length(omega)
min_len = min([length(vx), length(vy), length(omega)]);
vx = vx(1:min_len);
vy = vy(1:min_len);
omega = omega(1:min_len);
time = time(1:min_len);

%Inverse Kinematics Loop
for i = 1:min_len-1
    %Current Joint Angles 
    theta1 = theta(1);
    theta2 = theta(2);
    theta3 = theta(3);

    %Trigonometric Terms
    s1 = sin(theta1);
    c1 = cos(theta1);
    s2 = sin(theta2);
    c2 = cos(theta2);

    J = [-s1*Lu-Ll*s1*c2-Ll*c1*s2, -Ll*c1*s2-Ll*s1*c2, 0;
           c1*Lu-Ll*s1*s2+Ll*c2*c1,  Ll*c1*c2-Ll*s2*s1, 0;
                                 0,                  0, 0;
                                 0,                  0, 0; 
                                 0,                  0, 0;
                                 1,                  1, 1
         ]
    V = [vx(i); vy(i); 0; 0; 0; omega(i)];
    
    joint_velocities = pinv(J)*V;
    
    theta = theta + joint_velocities*dt;
    theta_history(i+1,:) = theta';

end

%Write results to a file
results = [time(1:min_len), theta_history(1:min_len,:)];
xlswrite('hw4_traj_result.xls', results,1);

%Plot Results 
figure;
subplot(3,1,1);
plot(time(1:min_len), theta_history(1:min_len,1));
ylabel('\theta 1 (rad)');
title('Joint Angles vs Time');
grid on; 

subplot(3,1,2);
plot(time(1:min_len), theta_history(1:min_len,2));
ylabel('\theta 2 (rad)');

subplot(3,1,3);
plot(time(1:min_len), theta_history(1:min_len,3));
ylabel('\theta 3 (rad)');
xlabel('Time (s)')
grid on;
