% BME 456/556 - Hwk 4 - Problem 2
% 2-D Path Tracing with Inverse Kinematics for 3R Leg
clear all; close all; clc;

%% Construct the Robot
% Create a rigidBodyTree object for the 3R planar manipulator
robot = rigidBodyTree('DataFormat','column','MaxNumBodies',4);

% Specify arm lengths for the robot arm (in cm)
Lu = 50.8;  % Upper leg length
Ll = 50.8;  % Lower leg length

% Add 'link1' body with 'joint1' joint (hip joint)
body = rigidBody('link1');
joint = rigidBodyJoint('joint1', 'revolute');
setFixedTransform(joint, trvec2tform([0 0 0]));
joint.JointAxis = [0 0 1];  % Rotation about Z-axis
body.Joint = joint;
addBody(robot, body, 'base');

% Add 'link2' body with 'joint2' joint (knee joint)
body = rigidBody('link2');
joint = rigidBodyJoint('joint2', 'revolute');
setFixedTransform(joint, trvec2tform([Lu, 0, 0]));  % Upper leg length
joint.JointAxis = [0 0 1];
body.Joint = joint;
addBody(robot, body, 'link1');

% Add 'link3' body with 'joint3' joint (ankle joint)
body = rigidBody('link3');
joint = rigidBodyJoint('joint3', 'revolute');
setFixedTransform(joint, trvec2tform([Ll, 0, 0]));  % Lower leg length
joint.JointAxis = [0 0 1];
body.Joint = joint;
addBody(robot, body, 'link2');

% Add 'foot' end effector with fixed joint
body = rigidBody('foot');
joint = rigidBodyJoint('fix1', 'fixed');
setFixedTransform(joint, trvec2tform([0, 0, 0]));  % Foot at the end
body.Joint = joint;

% Define a tool tip frame at the foot
body.addFrame('ankle','foot',trvec2tform([0, 0, 0]));
addBody(robot, body, 'link3');

% Show robot details
disp('3R Leg Robot Created:');
showdetails(robot);

%% Define the Trajectory from Q1 Results
% Load the trajectory data generated in Q1
traj_data = xlsread("hw4_traj.xls");
time = traj_data(:,1);
points = [traj_data(:,2), traj_data(:,3), zeros(size(traj_data(:,1)))]; %XY
orientations = traj_data(:,4);  % Foot rotation orientation 

count = length(time);

% Display trajectory info
fprintf('Trajectory loaded: %d points from t=%.1f to t=%.1f seconds\n', ...
        count, time(1), time(end));

%% Inverse Kinematics Solution
% Pre-allocate configuration solutions
q0 = homeConfiguration(robot);
ndof = length(q0);
qs = zeros(count, ndof);

% Create the inverse kinematics solver
ik = inverseKinematics('RigidBodyTree', robot);

% Weights for IK solution [x y z rot_x rot_y rot_z]
% Since we care about position (x,y) and foot orientation (rotation about z)
weights = [1, 1, 0, 0, 0, 1];  % High weight on x, y position and z-rotation
endEffector = 'ankle';  % End effector frame

% Loop through the trajectory points
qInitial = q0;  % Use home configuration as initial guess

for i = 1:count
    pos = points(i,:);
    rot = orientations(i);  %eul2tform([orientations(i), 0, 0]);  % Rotation about Z only
    
    % Combine position and orientation
    desiredTform = trvec2tform(pos) * rot;
    
    % Solve for the configuration satisfying the desired end effector pose
    qSol = ik(endEffector, desiredTform, weights, qInitial);
    
    % Store the configuration
    qs(i,:) = qSol;
    
    % Start from prior solution for next iteration
    qInitial = qSol;
    
    % Display progress
    if mod(i, 20) == 0
        fprintf('Completed %d/%d IK solutions\n', i, count);
    end
end

%% Part 2.iii - Forward Kinematics Movie (from Q1 results)
disp('Creating forward kinematics movie...');

% First, read the joint angles from Q1 results
q_data =  xlsread("hw4_traj_result.xls");
time_q1 = q_data(:,1);
q1_angles = q_data(:,2:4);  % θ1, θ2, θ3 from Q1

figure('Position', [100, 100, 1200, 500]);

% Subplot 1: Forward kinematics from Q1 results
subplot(1,2,1);
show(robot, q1_angles(1,:)');
view(2);  % 2D view
ax = gca;
ax.Projection = 'orthographic';
hold on;
plot(points(:,1), points(:,2), 'r--', 'LineWidth', 1.5, 'DisplayName', 'Desired Path');
title('Forward Kinematics (Q1 Results)');
xlabel('X (cm)'); ylabel('Y (cm)');
legend;
axis equal;
grid on;

% Set appropriate axis limits
xlim([-50, 150]);
ylim([-50, 100]);

% Create animation for forward kinematics
framesPerSecond = 10;
r = rateControl(framesPerSecond);

for i = 1:count
    subplot(1,2,1);
    show(robot, q1_angles(i,:)', 'PreservePlot', false);
    title(sprintf('Forward Kinematics - Time: %.2f s', time_q1(i)));
    drawnow;

    % Capture frame for video if needed
    if i == 1
        % Initialize video writer for forward kinematics
        video_forward = VideoWriter('forward_kinematics.avi');
        video_forward.FrameRate = framesPerSecond;
        open(video_forward);
        frame = getframe(gcf);
        writeVideo(video_forward, frame);
    else
        frame = getframe(gcf);
        writeVideo(video_forward, frame);
    end

    waitfor(r);
end
close(video_forward);

%% Part 2.iv - Inverse Kinematics Movie
disp('Creating inverse kinematics movie...');

figure('Position', [100, 100, 1200, 500]);

framesPerSecond = 10;
r = rateControl(framesPerSecond);

% Subplot 2: Inverse kinematics results
subplot(1,2,2);
show(robot, qs(1,:)', 'PreservePlot', false);
view(2);
ax = gca;
ax.Projection = 'orthographic';
hold on;
plot(points(:,1), points(:,2), 'g-', 'LineWidth', 2, 'DisplayName', 'Desired Trajectory');
title('Inverse Kinematics Solution');
xlabel('X (cm)'); ylabel('Y (cm)');
legend;
axis equal;
grid on;
xlim([-50, 150]);
ylim([-50, 100]);

% Create animation for inverse kinematics
for i = 1:count
    subplot(1,2,2);
    show(robot, qs(i,:)', 'PreservePlot', false);
    title(sprintf('Inverse Kinematics - Time: %.2f s', time(i)));
    
    % Plot current desired position
    plot(points(i,1), points(i,2), 'ro', 'MarkerSize', 6, 'MarkerFaceColor', 'red');
    
    drawnow;
    
    % Capture frame for video if needed
    if i == 1
        % Initialize video writer for inverse kinematics
        video_ik = VideoWriter('inverse_kinematics.avi');
        video_ik.FrameRate = framesPerSecond;
        open(video_ik);
        frame = getframe(gcf);
        writeVideo(video_ik, frame);
    else
        frame = getframe(gcf);
        writeVideo(video_ik, frame);
    end
    
    waitfor(r);
end
close(video_ik);

%% Compare Joint Angles
figure('Position', [100, 100, 1000, 500]);

% Plot joint angles comparison
subplot(3,1,1);
plot(time_q1, q1_angles(:,1), 'b-', 'LineWidth', 2, 'DisplayName', 'Q1 Solution');
hold on;
plot(time, qs(:,1), 'r--', 'LineWidth', 1.5, 'DisplayName', 'IK Solution');
ylabel('\theta_1 (rad)');
title('Joint Angles Comparison');
legend;
grid on;

subplot(3,1,2);
plot(time_q1, q1_angles(:,2), 'b-', 'LineWidth', 2, 'DisplayName', 'Q1 Solution');
hold on;
plot(time, qs(:,2), 'r--', 'LineWidth', 1.5, 'DisplayName', 'IK Solution');
ylabel('\theta_2 (rad)');
legend;
grid on;

subplot(3,1,3);
plot(time_q1, q1_angles(:,3), 'b-', 'LineWidth', 2, 'DisplayName', 'Q1 Solution');
hold on;
plot(time, qs(:,3), 'r--', 'LineWidth', 1.5, 'DisplayName', 'IK Solution');
ylabel('\theta_3 (rad)');
xlabel('Time (s)');
legend;
grid on;

saveas(gcf, 'joint_angles_comparison.png');

%% Calculate and Display Errors
% Calculate position errors
position_errors = zeros(count, 1);
for i = 1:count
    T_achieved = getTransform(robot, qs(i,:)', endEffector);
    pos_achieved = T_achieved(1:3,4);
    pos_desired = points(i,:)';
    position_errors(i) = norm(pos_achieved - pos_desired);
end

figure;
plot(time, position_errors, 'LineWidth', 2);
title('Inverse Kinematics Position Error');
xlabel('Time (s)');
ylabel('Position Error (cm)');
grid on;
fprintf('Mean position error: %.4f cm\n', mean(position_errors));
fprintf('Maximum position error: %.4f cm\n', max(position_errors));

saveas(gcf, 'ik_position_errors.png');

%% Display Summary
disp('=== Simulation Complete ===');
disp('Files created:');
disp('  - forward_kinematics.avi : Animation of Q1 joint angles');
disp('  - inverse_kinematics.avi : Animation of IK solutions');
disp('  - joint_angles_comparison.png : Comparison plot');
disp('  - ik_position_errors.png : IK error analysis');