clc; clear; close all;

figure; hold on; axis equal;
set(gca,'YDir','reverse');
xlim([0 400]); ylim([0 200]);

lw = 2;

% ======================
% MAP (TIDAK DIUBAH)
% ======================
plot([60 300],[40 40],'k','LineWidth',lw)
plot([300 300],[40 140],'k','LineWidth',lw)
plot([300 60],[140 140],'k','LineWidth',lw)
plot([60 60],[140 40],'k','LineWidth',lw)

plot([180 180],[40 140],'k','LineWidth',lw)
plot([250 250],[40 140],'k','LineWidth',lw)

y_curve = linspace(40,140,300);
x_curve = 300 + 55*sin((y_curve-40)/100*pi).^1.2;

plot(x_curve,y_curve,'k','LineWidth',lw)
plot([300 x_curve(1)],[40 y_curve(1)],'k','LineWidth',lw)
plot([300 x_curve(end)],[140 y_curve(end)],'k','LineWidth',lw)

title('AGV PID Route A/B/C');

% ======================
% AGV INIT
% ======================
x = 60; y = 40;
theta = 0;
v = 1.5;

agv = plot(x,y,'ro','MarkerSize',8,'MarkerFaceColor','r');

% ======================
% GARIS UNTUK SENSOR
% ======================
lines = [
    60 40 300 40;
    300 40 300 140;
    300 140 60 140;
    60 140 60 40;
    180 40 180 140;
    250 40 250 140
];

% ======================
% PID
% ======================
Kp = 1.2; Ki = 0.01; Kd = 0.5;
last_error = 0; integral = 0;

% ======================
% SENSOR 8 BIT
% ======================
sensor_offset = linspace(-15,15,8);
threshold = 4;

% ======================
% ROUTE (PILIH DI SINI)
% ======================
route = 'C'; % 'A' / 'B' / 'C'
intersection_count = 0;

% ======================
% LOOP
% ======================
while true

    % ======================
    % SENSOR 8 BIT
    % ======================
    sensor = ones(1,8);

    for i=1:8

        sx = x + cos(theta)*10 - sin(theta)*sensor_offset(i);
        sy = y + sin(theta)*10 + cos(theta)*sensor_offset(i);

        % cek garis lurus
        for j=1:size(lines,1)
            x1 = lines(j,1); y1 = lines(j,2);
            x2 = lines(j,3); y2 = lines(j,4);

            A = y2 - y1;
            B = x1 - x2;
            C = x2*y1 - x1*y2;

            dist = abs(A*sx + B*sy + C) / sqrt(A^2 + B^2);

            if dist < threshold
                sensor(i) = 0;
                break;
            end
        end

        % cek kurva (route C)
        for k = 1:length(x_curve)
            dist_curve = sqrt((sx - x_curve(k))^2 + (sy - y_curve(k))^2);
            if dist_curve < threshold
                sensor(i) = 0;
                break;
            end
        end
    end

    % ======================
    % INTERSECTION DETECTION
    % ======================
    if sum(sensor)==0
        intersection_count = intersection_count + 1;

        % ======================
        % DECISION LOGIC
        % ======================
        if intersection_count == 1
            if route == 'A'
                theta = theta + pi/2; % belok kiri
            elseif route == 'B'
                % lurus
            elseif route == 'C'
                % lurus
            end
        elseif intersection_count == 2
            if route == 'C'
                theta = theta - pi/2; % belok kanan
            end
        end

        pause(0.2);
    end

    % ======================
    % ERROR (WEIGHTED)
    % ======================
    weight = [-3 -2 -1 0 0 1 2 3];
    active = (sensor==0);

    if sum(active)==0
        error = last_error;
    else
        error = sum(weight .* active) / sum(active);
    end

    % ======================
    % PID CONTROL
    % ======================
    integral = integral + error;
    derivative = error - last_error;

    correction = Kp*error + Ki*integral + Kd*derivative;
    last_error = error;

    % ======================
    % UPDATE GERAK
    % ======================
    theta = theta - correction*0.05;

    x = x + v*cos(theta);
    y = y + v*sin(theta);

    % ======================
    % VISUAL
    % ======================
    set(agv,'XData',x,'YData',y);

    pause(0.01);

end
