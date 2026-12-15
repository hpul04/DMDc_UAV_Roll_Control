function run_uav_animation()
% RUN_UAV_ANIMATION
% Data-driven LQR vs conventional PID
% Fixed-wing UAV roll dynamics animation.
%
% Animation is driven by previously saved
% S7 closed-loop simulation data.

clc;
close all;

load('results/robustness_results.mat', ...
    'Results','P0');

idx = find(strcmp({Results.ID},'S7'),1);

assert(~isempty(idx), ...
    'S7 simulation results not found.');

LQR = Results(idx).LQR.Sim;
PID = Results(idx).PID.Sim;

t = LQR.t;

N = length(t)-1;

assert(length(PID.t) == length(t));
assert(all(abs(PID.t-t) < 1e-12));
assert(all(abs(LQR.reference-PID.reference) < 1e-12));
assert(size(LQR.X,2) == N+1);
assert(size(PID.X,2) == N+1);
assert(length(LQR.U) == N);
assert(length(PID.U) == N);

% Convert simulation data to degrees

ref_deg = LQR.reference*180/pi;

phi_LQR = LQR.X(1,:)*180/pi;
phi_PID = PID.X(1,:)*180/pi;

p_LQR = LQR.X(2,:)*180/pi;
p_PID = PID.X(2,:)*180/pi;

u_LQR = LQR.U*180/pi;
u_PID = PID.U*180/pi;

% Extend input vectors for visualization only

u_plot_LQR = [u_LQR u_LQR(end)];
u_plot_PID = [u_PID u_PID(end)];


%% 3. Animation settings

FPS = 20;

frame_delay = 1/FPS;

frame_times = 0:frame_delay:t(end);

frame_indices = round(frame_times/P0.Ts)+1;

frame_indices = min(frame_indices,N+1);

% AVI export and optional MP4 conversion
save_AVI = true;
save_GIF = true;
avi_quality = 80;           % Motion JPEG quality (0-100)
convert_to_MP4 = true;      % Convert AVI to H.264 MP4 using FFmpeg
mp4_crf = 23;               % Lower CRF = higher quality / larger file
mp4_preset = 'slow';        % H.264 encoding preset
keep_AVI = false;           % false: remove AVI only after successful MP4 conversion

output_dir = 'animations';

if ~exist(output_dir,'dir')
    mkdir(output_dir);
end

avi_file = fullfile(output_dir, ...
    'UAV_LQR_vs_PID.avi');

mp4_file = fullfile(output_dir, ...
    'UAV_LQR_vs_PID.mp4');

gif_file = fullfile(output_dir, ...
    'UAV_LQR_vs_PID.gif');

%% 4. Define visualization colors

color_LQR = [0.10 0.35 0.85];

color_PID = [0.85 0.15 0.15];

color_ref = [0.20 0.20 0.20];

%% 5. Create animation figure

fig = figure( ...
    'Name','Data-Driven UAV Roll Control', ...
    'Color','w', ...
    'Units','pixels', ...
    'Position',[40 40 1000 636], ...
    'Resize','off');

% Reserve separate, non-overlapping normalized figure regions.
% [left bottom width height] in figure coordinates.
main_title = annotation(fig,'textbox',[0.02 0.952 0.96 0.043], ...
    'String','DMDc-LQR vs Conventional PID', ...
    'EdgeColor','none','FontSize',12, ...
    'HorizontalAlignment','center','VerticalAlignment','middle', ...
    'FitBoxToText','off','Interpreter','none','Margin',0);

%% 6. Create three-dimensional UAV axes

ax1 = axes('Parent',fig,'Units','normalized', ...
    'Position',[0.035 0.595 0.43 0.245], ...
    'PositionConstraint','innerposition');

H_LQR = create_uav( ...
    ax1,P0.b,color_LQR,[0.025 0.852 0.45 0.093]);

ax2 = axes('Parent',fig,'Units','normalized', ...
    'Position',[0.535 0.595 0.43 0.245], ...
    'PositionConstraint','innerposition');

H_PID = create_uav( ...
    ax2,P0.b,color_PID,[0.525 0.852 0.45 0.093]);

%% 7. Reference tracking graph

ax3 = axes('Parent',fig,'Units','normalized', ...
    'Position',[0.10 0.335 0.86 0.205], ...
    'PositionConstraint','innerposition');

hold(ax3,'on');

stairs(ax3,t,ref_deg, ...
    'Color',color_ref, ...
    'LineStyle','--', ...
    'LineWidth',1.5);

h_phi_LQR = plot(ax3,NaN,NaN, ...
    'Color',color_LQR, ...
    'LineWidth',1.8);

h_phi_PID = plot(ax3,NaN,NaN, ...
    'Color',color_PID, ...
    'LineWidth',1.5);

cursor_phi = xline(ax3,0,':k', ...
    'HandleVisibility','off');

yline(ax3,P0.phi_max*180/pi,'k:', ...
    'HandleVisibility','off');

yline(ax3,-P0.phi_max*180/pi,'k:', ...
    'HandleVisibility','off');

xlim(ax3,[0 t(end)]);

ylim(ax3,[-50 50]);

ylabel(ax3,'Roll Angle (deg)');

xlabel(ax3,'Time (s)');

title(ax3,'Reference Tracking');

legend(ax3, ...
    'Reference','LQR','PID', ...
    'Location','northeast');

grid(ax3,'on');

%% 8. Aileron control input graph

ax4 = axes('Parent',fig,'Units','normalized', ...
    'Position',[0.10 0.075 0.86 0.19], ...
    'PositionConstraint','innerposition');

hold(ax4,'on');

h_u_LQR = stairs(ax4,NaN,NaN, ...
    'Color',color_LQR, ...
    'LineWidth',1.8);

h_u_PID = stairs(ax4,NaN,NaN, ...
    'Color',color_PID, ...
    'LineWidth',1.5);

cursor_u = xline(ax4,0,':k', ...
    'HandleVisibility','off');

yline(ax4,P0.delta_a_max*180/pi, ...
    'k--','HandleVisibility','off');

yline(ax4,-P0.delta_a_max*180/pi, ...
    'k--','HandleVisibility','off');

xlim(ax4,[0 t(end)]);

ylim(ax4,[-25 25]);

ylabel(ax4,'Aileron Deflection (deg)');

xlabel(ax4,'Time (s)');

title(ax4,'Applied Control Input');

legend(ax4,'LQR','PID', ...
    'Location','northeast');

grid(ax4,'on');


%% 9. Initialize Motion JPEG AVI video writer

video_ready = false;

if save_AVI

    % Write to a temporary file first; keep the previous output
    % until the new video is complete.
    raw_avi = [tempname(output_dir) '.avi'];

    writer = VideoWriter(raw_avi,'Motion JPEG AVI');
    writer.FrameRate = FPS;
    writer.Quality = avi_quality;
    open(writer);
    video_ready = true;

end


%% 10. Animation loop

nFrames = length(frame_indices);

fprintf('\nStarting UAV animation...\n');

fprintf('Simulation duration: %.2f s\n',t(end));

fprintf('Frame rate: %d FPS\n',FPS);

fprintf('Number of frames: %d\n',nFrames);

try

    for i = 1:nFrames

        k = frame_indices(i);

        % Input index:
        % The final state has no new control input.

        ku = min(k,N);

        %% Update LQR aircraft

        update_uav( ...
            H_LQR, ...
            LQR.X(1,k), ...
            LQR.U(ku), ...
            LQR.reference(k));

        %% Update PID aircraft

        update_uav( ...
            H_PID, ...
            PID.X(1,k), ...
            PID.U(ku), ...
            PID.reference(k));

        %% Calculate instantaneous tracking errors

        error_LQR = ref_deg(k)-phi_LQR(k);

        error_PID = ref_deg(k)-phi_PID(k);

        %% Actuator saturation status

        sat_LQR = abs(LQR.U_command(ku)) ...
            > P0.delta_a_max+1e-12;

        sat_PID = abs(PID.U_command(ku)) ...
            > P0.delta_a_max+1e-12;

        status_LQR = saturation_label(sat_LQR);

        status_PID = saturation_label(sat_PID);

        if k == N+1

            status_LQR = [status_LQR ' (last)'];

            status_PID = [status_PID ' (last)'];

        end

        %% Update LQR information

        H_LQR.info.String = {
            'DMDc-Based LQR'
            sprintf('Roll: %+.2f deg | Rate: %+.2f deg/s', ...
                phi_LQR(k),p_LQR(k))
            sprintf('Ref/Err/Ail (deg): %+.1f / %+.2f / %+.2f | %s', ...
                ref_deg(k),error_LQR,u_LQR(ku),status_LQR)
        };

        %% Update PID information

        H_PID.info.String = {
            'Conventional PID'
            sprintf('Roll: %+.2f deg | Rate: %+.2f deg/s', ...
            phi_PID(k),p_PID(k))
            sprintf('Ref/Err/Ail (deg): %+.1f / %+.2f / %+.2f | %s', ...
            ref_deg(k),error_PID,u_PID(ku),status_PID)
            };

        %% Update roll angle graphs

        set(h_phi_LQR, ...
            'XData',t(1:k), ...
            'YData',phi_LQR(1:k));

        set(h_phi_PID, ...
            'XData',t(1:k), ...
            'YData',phi_PID(1:k));

        %% Update aileron graphs

        set(h_u_LQR, ...
            'XData',t(1:k), ...
            'YData',u_plot_LQR(1:k));

        set(h_u_PID, ...
            'XData',t(1:k), ...
            'YData',u_plot_PID(1:k));

        %% Update time cursors

        cursor_phi.Value = t(k);

        cursor_u.Value = t(k);

        %% Update main title

        main_title.String = sprintf( ...
            ['DMDc-LQR vs Conventional PID | ' ...
             'Time: %.2f / %.2f s | Reference: %+.1f deg'], ...
            t(k),t(end),ref_deg(k));

        %% Render current frame

        drawnow;

        %% Capture and export frame

        if video_ready || save_GIF

            frame = getframe(fig);

            RGB = frame.cdata;

            % Keep even frame dimensions for video encoding

            RGB = RGB( ...
                1:2*floor(size(RGB,1)/2), ...
                1:2*floor(size(RGB,2)/2),:);

            %% Write AVI frame

            if video_ready

                writeVideo(writer,RGB);

            end

            %% Write GIF frame

            if save_GIF

                [imind,cm] = rgb2ind(RGB,128,'nodither');

                if i == 1

                    imwrite(imind,cm,gif_file,'gif', ...
                        'LoopCount',Inf, ...
                        'DelayTime',frame_delay);

                else

                    imwrite(imind,cm,gif_file,'gif', ...
                        'WriteMode','append', ...
                        'DelayTime',frame_delay);

                end

            end

        end

        %% Display progress

        if mod(i,50) == 0 || i == nFrames

            fprintf('Frame %d/%d (%.1f%%)\n', ...
                i,nFrames,100*i/nFrames);

        end

    end

catch ME

    if video_ready
        close(writer);
    end

    rethrow(ME);

end

%% 11. Finalize output files

if video_ready

    close(writer);

    % Save the MATLAB-generated AVI without additional AVI compression.
    [ok,msg] = movefile(raw_avi,avi_file,'f');
    assert(ok,'Could not save AVI: %s',msg);

    file_info = dir(avi_file);
    fprintf('AVI saved: %s (%.2f MB)\n', ...
        avi_file,file_info.bytes/1e6);

    % Optionally convert AVI to H.264 MP4. Keep AVI on any failure.
    if convert_to_MP4

        [ffmpeg_status,~] = system('ffmpeg -version');

        if ffmpeg_status == 0

            temp_mp4 = [tempname(output_dir) '.mp4'];

            cmd = sprintf([ ...
                'ffmpeg -hide_banner -loglevel error -y ' ...
                '-i "%s" -an -c:v libx264 -crf %d ' ...
                '-preset %s -pix_fmt yuv420p ' ...
                '-movflags +faststart "%s"'], ...
                avi_file,mp4_crf,mp4_preset,temp_mp4);

            disp('Converting AVI to H.264 MP4...');
            [status,msg] = system(cmd);
            mp4_info = dir(temp_mp4);

            if status == 0 && ~isempty(mp4_info) && ...
                    mp4_info.bytes > 0

                [ok,msg] = movefile(temp_mp4,mp4_file,'f');

                if ok
                    file_info = dir(mp4_file);
                    fprintf('MP4 saved: %s (%.2f MB)\n', ...
                        mp4_file,file_info.bytes/1e6);

                    if ~keep_AVI
                        delete(avi_file);
                        disp('Intermediate AVI removed.');
                    end
                else
                    warning('Could not save MP4: %s. AVI retained.',msg);
                end

            else
                warning('FFmpeg MP4 conversion failed: %s. AVI retained.',msg);
            end

            if exist(temp_mp4,'file') == 2
                delete(temp_mp4);
            end

        else

            disp('FFmpeg not found. Keeping Motion JPEG AVI.');

        end

    end

end

if save_GIF

    fprintf('GIF saved: %s\n',gif_file);

end

disp('UAV animation completed successfully.');

end


%% =================================================
% Local function: Create three-dimensional UAV
% ==================================================

function H = create_uav(ax,wingspan,accent, info_position)

hold(ax,'on');

halfspan = wingspan/2;
H.halfspan = halfspan;
H.z_offset = 0; % Shared display offset for body and reference lines.

%% Create common body transformation

H.body = hgtransform('Parent',ax);

body_color = [0.72 0.77 0.82];

edge_color = [0.25 0.30 0.35];

%% 1. Fuselage

[X,Y,Z] = ellipsoid( ...
    0,0,0,0.78,0.105,0.13,36);

surface( ...
    'Parent',H.body, ...
    'XData',X, ...
    'YData',Y, ...
    'ZData',Z, ...
    'FaceColor',body_color, ...
    'EdgeColor','none');

%% 2. Aircraft canopy

[X,Y,Z] = ellipsoid( ...
    0.24,0,0.10,0.25,0.08,0.09,24);

surface( ...
    'Parent',H.body, ...
    'XData',X, ...
    'YData',Y, ...
    'ZData',Z, ...
    'FaceColor',[0.18 0.25 0.32], ...
    'EdgeColor','none');

%% 3. Left and right main wings

for side = [-1 1]

    % Main fixed wing panel

    V = [
         0.23   side*0.09       0.02
         0.12   side*halfspan   0.02
        -0.12   side*halfspan   0.02
        -0.12   side*0.09       0.02
    ];

    patch('Parent',H.body, ...
        'Vertices',V, ...
        'Faces',[1 2 3 4], ...
        'FaceColor',body_color, ...
        'EdgeColor',edge_color, ...
        'LineWidth',0.8);

    % Inner trailing edge

    V = [
        -0.12   side*0.09   0.02
        -0.12   side*0.58   0.02
        -0.30   side*0.58   0.02
        -0.30   side*0.09   0.02
    ];

    patch('Parent',H.body, ...
        'Vertices',V, ...
        'Faces',[1 2 3 4], ...
        'FaceColor',body_color, ...
        'EdgeColor',edge_color);

end

%% 4. Horizontal tail

for side = [-1 1]

    V = [
        -0.48   side*0.05   0.04
        -0.58   side*0.43   0.04
        -0.76   side*0.39   0.04
        -0.76   side*0.05   0.04
    ];

    patch('Parent',H.body, ...
        'Vertices',V, ...
        'Faces',[1 2 3 4], ...
        'FaceColor',body_color, ...
        'EdgeColor',edge_color);

end

%% 5. Vertical tail

V = [
    -0.43   0   0.07
    -0.62   0   0.38
    -0.78   0   0.34
    -0.78   0   0.07
];

patch('Parent',H.body, ...
    'Vertices',V, ...
    'Faces',[1 2 3 4], ...
    'FaceColor',accent, ...
    'EdgeColor',edge_color);

%% 6. Movable aileron surfaces

H.aileron = gobjects(1,2);

sides = [1 -1];

for j = 1:2

    V = aileron_vertices( ...
        sides(j),halfspan,0);

    H.aileron(j) = patch( ...
        'Parent',H.body, ...
        'Vertices',V, ...
        'Faces',[1 2 3 4], ...
        'FaceColor',accent, ...
        'EdgeColor',edge_color, ...
        'LineWidth',1.1);

end

%% 7. Fixed horizon reference

horizon_width = 1.12*halfspan;

H.horizon = plot3(ax, ...
    [-0.95 -0.95], ...
    [-horizon_width horizon_width], ...
    [H.z_offset H.z_offset], ...
    '--','Color',[0.65 0.65 0.65], ...
    'LineWidth',1.2);

%% 8. Desired roll reference indicator

H.reference = plot3(ax, ...
    [-0.98 -0.98], ...
    [-horizon_width horizon_width], ...
    [H.z_offset H.z_offset], ...
    '--','Color',[0.85 0.55 0.10], ...
    'LineWidth',1.8);

%% 9. Axes configuration

axis(ax,'equal');
axis(ax,'vis3d');

xlim(ax,[-1.05 0.9]);
ylim(ax,[-1.2*halfspan 1.2*halfspan]);
zlim(ax,H.z_offset+[-1.15 1.15]);

% Identical cameras centered on the shared roll axis.
campos(ax,[-8 -4 3+H.z_offset]);
camtarget(ax,[0 0 H.z_offset]);
camup(ax,[0 0 1]);
camva(ax,10);

camproj(ax,'orthographic');

axis(ax,'off');

%% 10. Controller information display

H.info = annotation( ...
    ancestor(ax,'figure'), ...
    'textbox',info_position, ...
    'String','', ...
    'EdgeColor','none', ...
    'BackgroundColor','w', ...
    'Color',accent, ...
    'FontSize',9, ...
    'FontWeight','bold', ...
    'HorizontalAlignment','center', ...
    'VerticalAlignment','top', ...
    'FitBoxToText','off', ...
    'Interpreter','none', ...
    'Margin',2);


end


%% =================================================
% Local function: Calculate aileron geometry
% ==================================================

function V = aileron_vertices(side,halfspan,delta)

hinge_x = -0.12;

hinge_z = 0.02;

chord = 0.18;

y_inner = side*0.58;

y_outer = side*(halfspan-0.07);

% Positive aileron command:
% Left trailing edge moves down.
% Right trailing edge moves up.

trailing_x = hinge_x-chord*cos(delta);

trailing_z = hinge_z ...
    -side*chord*sin(delta);

V = [
    hinge_x      y_inner   hinge_z
    hinge_x      y_outer   hinge_z
    trailing_x   y_outer   trailing_z
    trailing_x   y_inner   trailing_z
];

end


%% =================================================
% Local function: Update UAV orientation
% ==================================================

function update_uav(H,phi,delta,phi_ref)

%% 1. Roll transformation matrix

c = cos(phi);

s = sin(phi);

T = [
    1   0   0   0
    0   c  -s   0
    0   s   c   H.z_offset
    0   0   0   1
];

set(H.body,'Matrix',T);

%% 2. Update aileron surfaces

sides = [1 -1];

for j = 1:2

    V = aileron_vertices( ...
        sides(j),H.halfspan,delta);

    set(H.aileron(j),'Vertices',V);

end

%% 3. Update desired roll orientation

width = 1.12*H.halfspan;

y = [-width width];

set(H.reference, ...
    'YData',y*cos(phi_ref), ...
    'ZData',y*sin(phi_ref)+H.z_offset);

end


%% =================================================
% Local function: Saturation status
% ==================================================

function label = saturation_label(saturated)

if saturated

    label = 'SATURATED';

else

    label = 'NORMAL';

end

end
