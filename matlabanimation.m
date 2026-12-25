%% -------------------- DATA CHECK & SETUP --------------------
if ~exist('position', 'var') || ~exist('eulerangles', 'var') || ~exist('mass', 'var')
    error('Required variables "position", "eulerangles", or "mass" are missing.');
end

pos = position;
eul = eulerangles;
N = size(pos, 1);
m = mass;

% Skip frames for faster animation (e.g., every 1000th frame)
frame_skip = max(floor(N / 500), 1);
fprintf("Animating with frame skip: %d\n", frame_skip);

%% -------------------- VIDEO SETUP --------------------
video = VideoWriter('quadcopter_fast_animation.mp4', 'MPEG-4');
video.FrameRate = 30;
open(video);

%% -------------------- GEOMETRY --------------------
r = 0.05;
L = 0.3;
theta = linspace(0, 2*pi, 20);

arms = [ L/sqrt(2),  L/sqrt(2), 0;
        -L/sqrt(2), -L/sqrt(2), 0;
         L/sqrt(2), -L/sqrt(2), 0;
        -L/sqrt(2),  L/sqrt(2), 0];

%% -------------------- FIGURE SETUP --------------------
figure;
set(gcf, 'Color', 'w');
xlabel('X'); ylabel('Y'); zlabel('Z');
axis equal;
axis vis3d;
grid on;
view(45, 25);
xlim([-0.5, 11]);
ylim([-0.5, 11]);
zlim([0, 6]);

%% -------------------- ANIMATION --------------------
for i = 1:frame_skip:N
    clf;
    hold on;
    view(3);
    grid on;

    % Fixed axis limits
    xlim([-0.5, 11]);
    ylim([-0.5, 11]);
    zlim([0, 6]);

    % --- Ground Reference Points ---
    scatter3([8,6,4,2], [10,10,10,10], [0,0,0,0], 80, 'filled', 'k');

    % --- Current State ---
    p = pos(i, :);
    rpy = eul(i, :);

    % --- Rotation Matrix ---
    R = eul2rotm_XYZ(rpy);

    % --- Draw Arms ---
    for j = 1:2
        pt1 = (R * arms(2*j-1,:)')' + p;
        pt2 = (R * arms(2*j,:)')' + p;
        plot3([pt1(1), pt2(1)], [pt1(2), pt2(2)], [pt1(3), pt2(3)], ...
              'k.-', 'LineWidth', 2, 'MarkerSize', 20);
    end

    % --- Draw Propellers ---
    for j = 1:4
        center = (R * arms(j,:)')' + p;
        circ = [r*cos(theta); r*sin(theta); zeros(size(theta))];
        circ_rotated = (R * circ)' + center;
        plot3(circ_rotated(:,1), circ_rotated(:,2), circ_rotated(:,3), 'r');
    end

    % --- Draw Trajectory ---
    plot3(pos(1:i,1), pos(1:i,2), pos(1:i,3), 'b');

    % --- Title with Mass Displayed ---
    title(sprintf(['Time step %d / %d\n' ...
                   'X = %.2f, Y = %.2f, Z = %.2f\n' ...
                   'Roll = %.2f, Pitch = %.2f, Yaw = %.2f\n' ...
                   'Mass = %.2f kg'], ...
           i, N, p(1), p(2), p(3), rpy(1), rpy(2), rpy(3), m(i)));

    drawnow;

    % --- Save Frame to Video ---
    frame = getframe(gcf);
    writeVideo(video, frame);
end

close(video);
disp('? Video saved as quadcopter_fast_animation.mp4');

%% -------------------- ROTATION MATRIX FUNCTION --------------------
function R = eul2rotm_XYZ(eul)
    roll = eul(1); pitch = eul(2); yaw = eul(3);
    Rx = [1 0 0;
          0 cos(roll) -sin(roll);
          0 sin(roll) cos(roll)];
    Ry = [cos(pitch) 0 sin(pitch);
          0 1 0;
         -sin(pitch) 0 cos(pitch)];
    Rz = [cos(yaw) -sin(yaw) 0;
          sin(yaw) cos(yaw) 0;
          0 0 1];
    R = Rz * Ry * Rx;
end
