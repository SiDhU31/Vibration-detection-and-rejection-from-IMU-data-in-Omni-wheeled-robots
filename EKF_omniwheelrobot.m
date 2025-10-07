%% =========================================================================
%% IMPROVED VIBRATION DETECTION AND REJECTION FROM IMU DATA 
%% CORRECTED EXTENDED KALMAN FILTER IMPLEMENTATION
%% =========================================================================

% MAIN EXECUTION BLOCK
disp('===============================================================')
disp('IMPROVED Omni-wheeled Robot Vibration Detection & Rejection Pipeline');
disp('===============================================================')

%% PARAMETERS
dt = 0.01; % 100Hz sampling
t_total = 60; % 60 seconds
t = 0:dt:t_total;
N = numel(t);

% Robot and IMU params
robotParams.wheel_radius = 0.05; % m
robotParams.robot_radius = 0.15; % m
robotParams.mass = 2.4;          % kg

imuParams.acc_noise_std = 0.01;   % m/s²
imuParams.gyro_noise_std = 0.001; % rad/s
imuParams.acc_bias_std = 0.005;   % m/s²
imuParams.gyro_bias_std = 0.0005; % rad/s

vibParams.motor_freq = [120 180 240];
vibParams.motor_amp = [0.05 0.03 0.02];
vibParams.struct_freq = [45 67];
vibParams.struct_amp = [0.08 0.04];
vibParams.wheel_freq_base = 15;
vibParams.wheel_amp = 0.06;

% GENERATE TRAJECTORY
disp('Generating robot trajectory...');
[true_pose, velocity_profile] = generate_robot_trajectory(t, dt);

% TRUE IMU SIGNALS
disp('Computing true IMU signals...');
[true_acc, true_gyro] = compute_true_imu_signals(true_pose, velocity_profile, dt);

% SENSOR BIASES
disp('Adding sensor biases...');
acc_bias = generate_sensor_bias(N, imuParams.acc_bias_std, dt);
gyro_bias = generate_sensor_bias(N, imuParams.gyro_bias_std, dt);

% VIBRATION
disp('Generating vibration patterns...');
[vibration_acc, vibration_labels] = generate_vibration_patterns(t, velocity_profile, vibParams);

% NOISE
disp('Adding sensor noise...');
acc_noise = imuParams.acc_noise_std * randn(N,3);
gyro_noise = imuParams.gyro_noise_std * randn(N,3);

% SYNTHETIC IMU DATA
imu_data.timestamp = t';
imu_data.acc_x = true_acc(:,1) + acc_bias(:,1) + vibration_acc(:,1) + acc_noise(:,1);
imu_data.acc_y = true_acc(:,2) + acc_bias(:,2) + vibration_acc(:,2) + acc_noise(:,2);
imu_data.acc_z = true_acc(:,3) + acc_bias(:,3) + vibration_acc(:,3) + acc_noise(:,3);
imu_data.gyro_x = true_gyro(:,1) + gyro_bias(:,1) + gyro_noise(:,1);
imu_data.gyro_y = true_gyro(:,2) + gyro_bias(:,2) + gyro_noise(:,2);
imu_data.gyro_z = true_gyro(:,3) + gyro_bias(:,3) + gyro_noise(:,3);
imu_data.true_acc = true_acc;
imu_data.true_gyro = true_gyro;
imu_data.vibration_acc = vibration_acc;
imu_data.acc_bias = acc_bias;
imu_data.gyro_bias = gyro_bias;

% Add wheel odometry as additional measurement (simulated)
imu_data.odom_x = true_pose(:,1) + 0.02*randn(N,1); % 2cm noise
imu_data.odom_y = true_pose(:,2) + 0.02*randn(N,1);
imu_data.odom_theta = true_pose(:,3) + 0.01*randn(N,1); % 0.6deg noise

% DATA TO CSV
disp('Exporting to CSV format...');
header = {'timestamp','acc_x','acc_y','acc_z','gyro_x','gyro_y','gyro_z','true_x','true_y','true_theta','vibration_level'};
data_matrix = [imu_data.timestamp, imu_data.acc_x, imu_data.acc_y, imu_data.acc_z, imu_data.gyro_x, imu_data.gyro_y, imu_data.gyro_z, true_pose, vibration_labels];
writecell([header; num2cell(data_matrix)],'improved_imu_dataset.csv');
disp(['CSV saved: improved_imu_dataset.csv']);

% OVERVIEW PLOTTING
plot_dataset_overview(imu_data,true_pose,vibration_labels);

% INITIAL FILTER POSE
initial_pose = [0; 0; 0];

% RUN IMPROVED VIBRATION-AWARE EKF
disp('Running IMPROVED vibration rejection EKF...');
[estimated_pose, filter_states] = improved_vibration_rejection_ekf(imu_data, initial_pose);

% ANALYSIS
disp('Analyzing improved filter performance...');
analyze_filter_performance(estimated_pose, true_pose, filter_states, imu_data);

%% ========== IMPROVED FUNCTIONS ============

function [poses, velocities] = generate_robot_trajectory(t, dt)
    N = numel(t); poses = zeros(N,3); velocities = zeros(N,3);
    A=2.0; B=1.5; freq=0.1; % Figure-8 params
    for i = 1:N
        speedf = 0.5 + 0.5*sin(0.05*t(i));
        poses(i,1)=A*sin(2*pi*freq*t(i))*speedf;
        poses(i,2)=B*sin(4*pi*freq*t(i))*speedf;
        if i>1
            velocities(i,1)=(poses(i,1)-poses(i-1,1))/dt;
            velocities(i,2)=(poses(i,2)-poses(i-1,2))/dt;
        end
        if norm([velocities(i,1),velocities(i,2)])>0.01
            poses(i,3)=atan2(velocities(i,2),velocities(i,1));
        elseif i>1
            poses(i,3)=poses(i-1,3);
        end
        if i>1
            a_diff=poses(i,3)-poses(i-1,3);
            a_diff=atan2(sin(a_diff),cos(a_diff));
            velocities(i,3)=a_diff/dt;
        end
    end
end

function [acc, gyro] = compute_true_imu_signals(poses, velocities, dt)
    N = size(poses,1); acc = zeros(N,3); gyro = zeros(N,3); g=9.81;
    for i=1:N
        gyro(i,1)=0; gyro(i,2)=0; gyro(i,3)=velocities(i,3);
        if i>1 && i<N
            % World frame accelerations
            axw = (velocities(i+1,1)-velocities(i-1,1))/(2*dt);
            ayw = (velocities(i+1,2)-velocities(i-1,2))/(2*dt);
            
            % Transform to body frame
            theta=poses(i,3);
            acc(i,1) = axw*cos(theta) + ayw*sin(theta);
            acc(i,2) = -axw*sin(theta) + ayw*cos(theta);
            acc(i,3) = g; % Gravity in Z
            
            % Add centripetal acceleration
            vmag=sqrt(velocities(i,1)^2+velocities(i,2)^2);
            if abs(velocities(i,3))>0.01 && vmag>0.1
                acc(i,2) = acc(i,2) - vmag*velocities(i,3);
            end
        else
            acc(i,:)=[0,0,g];
        end
    end
end

function bias = generate_sensor_bias(N, std_bias, dt)
    bias=zeros(N,3); drift_std = std_bias*sqrt(dt)*0.1;
    for i=2:N
        bias(i,:)=bias(i-1,:)+drift_std*randn(1,3);
    end
    bias=bias+std_bias*randn(1,3);
end

function [vib_acc, vib_labels] = generate_vibration_patterns(t, velocities, vib_params)
    N=numel(t); vib_acc=zeros(N,3); vib_labels=zeros(N,1);
    for i=1:N
        speed=sqrt(velocities(i,1)^2+velocities(i,2)^2);
        for j=1:numel(vib_params.motor_freq)
            freq=vib_params.motor_freq(j);
            amp=vib_params.motor_amp(j)*(0.5+0.5*speed/2);
            vib_acc(i,1)=vib_acc(i,1)+amp*sin(2*pi*freq*t(i));
            vib_acc(i,2)=vib_acc(i,2)+amp*cos(2*pi*freq*t(i)+pi/4);
        end
        if i>1
            acc_mag=sqrt(sum((velocities(i,:)-velocities(i-1,:)).^2));
            if acc_mag>0.5
                for j=1:numel(vib_params.struct_freq)
                    freq=vib_params.struct_freq(j);
                    amp=vib_params.struct_amp(j)*acc_mag;
                    vib_acc(i,1)=vib_acc(i,1)+amp*sin(2*pi*freq*t(i));
                    vib_acc(i,2)=vib_acc(i,2)+amp*sin(2*pi*freq*t(i)+pi/2);
                end
            end
        end
        if speed>0.1
            wheel_freq = vib_params.wheel_freq_base*speed/(2*pi*0.05);
            amp = vib_params.wheel_amp*speed/2;
            vib_acc(i,1)=vib_acc(i,1)+amp*sin(2*pi*wheel_freq*t(i));
            vib_acc(i,2)=vib_acc(i,2)+amp*cos(2*pi*wheel_freq*t(i));
        end
        
        % Improved vibration classification with lower thresholds
        mag = sqrt(vib_acc(i,1)^2+vib_acc(i,2)^2);
        if mag<0.01
            vib_labels(i)=0;
        elseif mag<0.03
            vib_labels(i)=1;
        elseif mag<0.08
            vib_labels(i)=2;
        else
            vib_labels(i)=3;
        end
    end
end

function plot_dataset_overview(imu_data,true_pose,vibration_labels)
    t=imu_data.timestamp;
    figure('Position',[100,100,1200,800]);
    subplot(2,3,1); plot(true_pose(:,1), true_pose(:,2), 'b-','LineWidth',2); grid on; title('Trajectory'); axis equal; xlabel('X (m)'); ylabel('Y (m)');
    subplot(2,3,2); plot(t,imu_data.acc_x,'r-',t,imu_data.acc_y,'g-',t,imu_data.acc_z,'b-'); grid on; title('Acc Data'); legend('X','Y','Z'); xlabel('Time (s)');
    subplot(2,3,3); plot(t,imu_data.gyro_x,'r-',t,imu_data.gyro_y,'g-',t,imu_data.gyro_z,'b-'); grid on; title('Gyro Data'); legend('X','Y','Z'); xlabel('Time (s)');
    subplot(2,3,4); plot(t,vibration_labels,'k-','LineWidth',2); grid on; title('Vibration Level'); ylim([-0.5,3.5]); yticks(0:3); yticklabels({'None','Low','Med','High'}); xlabel('Time (s)');
    subplot(2,3,5);
    vib_signal=sqrt(imu_data.vibration_acc(:,1).^2+imu_data.vibration_acc(:,2).^2); [psd,f]=pwelch(vib_signal,[],[],[],100);
    semilogy(f,psd); grid on; title('Vibration Spectrum'); xlabel('Hz'); ylabel('PSD');
    subplot(2,3,6);
    plot(t(1:1000),imu_data.true_acc(1:1000,1),'b-',t(1:1000),imu_data.acc_x(1:1000),'r--'); grid on; title('True vs Measured Acc X'); legend('True','Measured'); xlabel('Time (s)');
    sgtitle('Improved Synthetic IMU Dataset Overview');
end

% ========== IMPROVED EKF IMPLEMENTATION ==========
function [estimated_pose, filter_states] = improved_vibration_rejection_ekf(imu_data, initial_pose)
    dt=mean(diff(imu_data.timestamp)); N=length(imu_data.timestamp);
    
    % IMPROVED State vector: [px, py, theta, vx, vy, omega, bax, bay, bgz, avx, avy]
    n_states=11;
    x=zeros(n_states,1); x(1:3)=initial_pose(:);
    
    % IMPROVED Initial covariance - much more realistic
    P=eye(n_states);
    P(1:2,1:2) = 0.001*eye(2);    % Very confident about initial position
    P(3,3) = 0.01;                % 0.1 rad uncertainty in orientation
    P(4:6,4:6) = 0.01*eye(3);     % Small velocity uncertainty
    P(7:8,7:8) = 0.01*eye(2);     % Accelerometer bias uncertainty
    P(9,9) = 0.001;               % Gyroscope bias uncertainty
    P(10:11,10:11) = 0.01*eye(2); % Vibration state uncertainty
    
    % IMPROVED Process noise - more realistic values
    Q=zeros(n_states);
    Q(1:3,1:3) = diag([0.001, 0.001, 0.0005]); % Small position/orientation process noise
    Q(4:6,4:6) = diag([0.01, 0.01, 0.005]);     % Moderate velocity process noise
    Q(7:8,7:8) = diag([0.0001, 0.0001]);        % Small accelerometer bias noise
    Q(9,9) = 0.00001;                           % Small gyroscope bias noise
    Q(10:11,10:11) = diag([0.01, 0.01]);        % Vibration excitation noise
    
    % IMPROVED Base measurement noise
    R_base_imu = diag([0.01, 0.01, 0.001]);     % IMU measurements
    R_odom = diag([0.02, 0.02, 0.001]);          % Odometry measurements (added)
    
    % Detection parameters
    window_size=50; vibration_threshold=[0.01, 0.1, 0.2];
    
    % Storage
    estimated_pose=zeros(N,3); filter_states=struct();
    filter_states.x_history=zeros(N,n_states); 
    filter_states.P_diag=zeros(N,n_states); 
    filter_states.vibration_level=zeros(N,1); 
    filter_states.adaptive_R=zeros(N,3);
    filter_states.innovation=zeros(N,6); % Store innovations for debugging

    fprintf('Running improved EKF with odometry fusion...\n');
    
    for k=1:N
        % PREDICTION STEP
        [x_pred,F]=improved_predict_state(x,dt);
        P_pred=F*P*F'+Q;
        
        % VIBRATION DETECTION
        if k>=window_size
            vib_level=improved_detect_vibration_level(imu_data,k,window_size,vibration_threshold);
            R_imu=improved_adapt_measurement_noise(R_base_imu,vib_level);
        else
            vib_level=0; R_imu=R_base_imu;
        end
        
        % MEASUREMENT UPDATE - IMU
        z_imu=[imu_data.acc_x(k); imu_data.acc_y(k); imu_data.gyro_z(k)];
        [z_pred_imu,H_imu]=improved_measurement_model_imu(x_pred);
        
        % Innovation and update for IMU
        y_imu=z_imu-z_pred_imu;
        S_imu=H_imu*P_pred*H_imu'+R_imu;
        K_imu=P_pred*H_imu'/S_imu;
        
        x_temp=x_pred+K_imu*y_imu;
        P_temp=(eye(n_states)-K_imu*H_imu)*P_pred;
        
        % MEASUREMENT UPDATE - ODOMETRY (every 10 steps to simulate lower rate)
        if mod(k,5)==0 && k>1  % 20Hz odometry vs 100Hz IMU
            z_odom=[imu_data.odom_x(k); imu_data.odom_y(k); imu_data.odom_theta(k)];
            [z_pred_odom,H_odom]=improved_measurement_model_odom(x_temp);
            
            y_odom=z_odom-z_pred_odom;
            % Wrap angle difference
            y_odom(3)=atan2(sin(y_odom(3)),cos(y_odom(3)));
            
            S_odom=H_odom*P_temp*H_odom'+R_odom;
            K_odom=P_temp*H_odom'/S_odom;
            
            x=x_temp+K_odom*y_odom;
            P=(eye(n_states)-K_odom*H_odom)*P_temp;
            
            % Store combined innovation
            filter_states.innovation(k,:)=[y_imu' y_odom'];
        else
            x=x_temp; P=P_temp;
            filter_states.innovation(k,:)=[y_imu' 0 0 0];
        end
        
        % Ensure P remains positive definite
        P=(P+P')/2; [V,D]=eig(P); D=max(D,1e-8*eye(size(D))); P=V*D*V';
        
        % Wrap orientation
        x(3)=atan2(sin(x(3)),cos(x(3)));
        
        % STORE RESULTS
        estimated_pose(k,:)=x(1:3)';
        filter_states.x_history(k,:)=x';
        filter_states.P_diag(k,:)=diag(P)';
        filter_states.vibration_level(k)=vib_level;
        filter_states.adaptive_R(k,:)=diag(R_imu)';
        
        if mod(k,1000)==0
            fprintf('Processed %d/%d samples\n',k,N);
        end
    end
    fprintf('Improved EKF completed!\n');
end

% IMPROVED PREDICTION MODEL
function [x_pred,F]=improved_predict_state(x,dt)
    x_pred=x;
    c=cos(x(3)); s=sin(x(3));
    
    % IMPROVED kinematics with better integration
    x_pred(1)=x(1)+dt*(x(4)*c-x(5)*s);  % px
    x_pred(2)=x(2)+dt*(x(4)*s+x(5)*c);  % py
    x_pred(3)=x(3)+dt*x(6);             % theta
    
    % Velocity remains constant without external forces
    x_pred(4)=x(4)*0.99; % Small velocity decay to prevent drift
    x_pred(5)=x(5)*0.99;
    x_pred(6)=x(6)*0.95; % Angular velocity decay
    
    % Bias states (random walk)
    x_pred(7)=x(7); x_pred(8)=x(8); x_pred(9)=x(9);
    
    % IMPROVED Vibration states (better damping model)
    alpha_vib=0.9; % More damping
    x_pred(10)=alpha_vib*x(10); x_pred(11)=alpha_vib*x(11);
    
    x_pred(3)=atan2(sin(x_pred(3)),cos(x_pred(3))); % Wrap angle
    
    % IMPROVED Jacobian
    F=eye(length(x));
    F(1,3)=dt*(-x(4)*s-x(5)*c); F(1,4)=dt*c; F(1,5)=-dt*s;
    F(2,3)=dt*(x(4)*c-x(5)*s);  F(2,4)=dt*s; F(2,5)=dt*c;
    F(3,6)=dt;
    F(4,4)=0.99; F(5,5)=0.99; F(6,6)=0.95; % Velocity decay
    F(10,10)=alpha_vib; F(11,11)=alpha_vib;
end

% IMPROVED IMU MEASUREMENT MODEL
function [z_pred,H]=improved_measurement_model_imu(x)
    theta=x(3); vx=x(4); vy=x(5); omega=x(6);
    bax=x(7); bay=x(8); bgz=x(9); avx=x(10); avy=x(11);
    
    g=9.81;
    
    % CORRECTED Gravity in body frame (this was a major issue!)
    g_body_x=-g*sin(theta);  % Correct transformation
    g_body_y=g*cos(theta);   % Correct transformation
    
    % Centripetal acceleration (improved calculation)
    vmag=sqrt(vx^2+vy^2);
    centripetal_acc=0;
    if vmag>0.1 && abs(omega)>0.01
        centripetal_acc=vmag*omega; % This acts in the Y direction (lateral)
    end
    
    % IMPROVED predicted measurements
    z_pred=zeros(3,1);
    z_pred(1)=g_body_x+bax+avx;                    % acc_x
    z_pred(2)=g_body_y+bay+avy+centripetal_acc;   % acc_y (fixed sign)
    z_pred(3)=omega+bgz;                          % gyro_z
    
    % IMPROVED Jacobian
    H=zeros(3,length(x));
    H(1,3)=-g*cos(theta); H(1,7)=1; H(1,10)=1;
    H(2,3)=-g*sin(theta); H(2,8)=1; H(2,11)=1;
    if vmag>0.1
        H(2,4)=omega*vx/vmag; H(2,5)=omega*vy/vmag;
    end
    H(2,6)=vmag; % Centripetal acceleration derivative
    H(3,6)=1; H(3,9)=1;
end

% NEW ODOMETRY MEASUREMENT MODEL
function [z_pred,H]=improved_measurement_model_odom(x)
    % Direct position measurement
    z_pred=[x(1); x(2); x(3)]; % [px, py, theta]
    
    H=zeros(3,length(x));
    H(1,1)=1; H(2,2)=1; H(3,3)=1; % Direct observation of position states
end

% IMPROVED VIBRATION DETECTION
function vib_level=improved_detect_vibration_level(imu_data,idx,window,thresholds)
    s_idx=max(1,idx-window+1); e_idx=idx;
    acc_x=imu_data.acc_x(s_idx:e_idx); acc_y=imu_data.acc_y(s_idx:e_idx);
    
    % Remove gravity and bias (rough estimate)
    acc_x_hp=acc_x-mean(acc_x);
    acc_y_hp=acc_y-mean(acc_y);
    acc_mag=sqrt(acc_x_hp.^2+acc_y_hp.^2);
    
    if numel(acc_mag)>3
        % RMS of high-frequency component
        rms_vib=sqrt(mean(acc_mag.^2));
        
        if rms_vib < thresholds(1)
            vib_level=0;
        elseif rms_vib < thresholds(2)
            vib_level=1;
        elseif rms_vib < thresholds(3)
            vib_level=2;
        else
            vib_level=3;
        end
    else
        vib_level=0;
    end
end

% IMPROVED ADAPTIVE NOISE
function R=improved_adapt_measurement_noise(R_base,vib_level)
    % More conservative scaling
    scale_factors=[1.0, 1.5, 3.0, 5.0]; 
    scale=scale_factors(vib_level+1);
    R=R_base; R(1:2,1:2)=R(1:2,1:2)*scale;
end

% IMPROVED ANALYSIS FUNCTION
function analyze_filter_performance(estimated_pose, true_pose, filter_states, imu_data)
    pos_error = sqrt(sum((estimated_pose(:,1:2)-true_pose(:,1:2)).^2,2));
    ang_error = abs(estimated_pose(:,3)-true_pose(:,3)); 
    ang_error = min(ang_error,2*pi-ang_error); 
    
    fprintf('\n=== IMPROVED FILTER PERFORMANCE ===\n');
    fprintf('Position RMSE: %.4f m\n', sqrt(mean(pos_error.^2)));
    fprintf('Position Max Error: %.4f m\n', max(pos_error));
    fprintf('Position Mean Error: %.4f m\n', mean(pos_error));
    fprintf('Orientation RMSE: %.4f rad (%.2f deg)\n', sqrt(mean(ang_error.^2)), rad2deg(sqrt(mean(ang_error.^2))));
    fprintf('Orientation Max Error: %.4f rad (%.2f deg)\n', max(ang_error), rad2deg(max(ang_error)));
    fprintf('Orientation Mean Error: %.4f rad (%.2f deg)\n', mean(ang_error), rad2deg(mean(ang_error)));

    vib_levels=filter_states.vibration_level;
    fprintf('\nVibration Detection Statistics:\n');
    fprintf('No vib: %.1f%%\n',100*sum(vib_levels==0)/numel(vib_levels));
    fprintf('Low vib: %.1f%%\n',100*sum(vib_levels==1)/numel(vib_levels));
    fprintf('Med vib: %.1f%%\n',100*sum(vib_levels==2)/numel(vib_levels));
    fprintf('High vib: %.1f%%\n',100*sum(vib_levels==3)/numel(vib_levels));

    plot_improved_results(estimated_pose, true_pose, filter_states, imu_data);
end

function plot_improved_results(estimated_pose, true_pose, filter_states, imu_data)
    t = imu_data.timestamp;
    
    figure('Position',[200,100,1400,1000]);
    
    % Trajectory comparison
    subplot(3,3,1); 
    plot(true_pose(:,1),true_pose(:,2),'b-','LineWidth',3); hold on; 
    plot(estimated_pose(:,1),estimated_pose(:,2),'r--','LineWidth',2); 
    grid on; title('IMPROVED Trajectory Comparison'); 
    legend('True','EKF','Location','best'); axis equal;
    xlabel('X (m)'); ylabel('Y (m)');
    
    % Position error
    subplot(3,3,2); 
    pos_error = sqrt((estimated_pose(:,1)-true_pose(:,1)).^2+(estimated_pose(:,2)-true_pose(:,2)).^2); 
    plot(t,pos_error,'r-','LineWidth',1.5); grid on; title('Position Error'); 
    xlabel('Time (s)'); ylabel('Error (m)');
    
    % Orientation comparison
    subplot(3,3,3); 
    plot(t,rad2deg(true_pose(:,3)),'b-','LineWidth',2); hold on;
    plot(t,rad2deg(estimated_pose(:,3)),'r--','LineWidth',2); 
    grid on; title('Orientation'); xlabel('Time (s)'); ylabel('Angle (deg)');
    legend('True','EKF');
    
    % Vibration detection
    subplot(3,3,4); 
    plot(t,filter_states.vibration_level,'k-','LineWidth',2); 
    grid on; title('Vibration Detection'); xlabel('Time (s)'); ylabel('Level');
    ylim([-0.5,3.5]); yticks(0:3); yticklabels({'None','Low','Med','High'});
    
    % Innovation analysis
    subplot(3,3,5);
    plot(t,filter_states.innovation(:,1),'r-',t,filter_states.innovation(:,2),'g-',t,filter_states.innovation(:,3),'b-');
    grid on; title('IMU Innovations'); xlabel('Time (s)'); ylabel('Innovation');
    legend('Acc X','Acc Y','Gyro Z');
    
    % Position uncertainty
    subplot(3,3,6); 
    semilogy(t,sqrt(filter_states.P_diag(:,1)),'r-',t,sqrt(filter_states.P_diag(:,2)),'g-',t,sqrt(filter_states.P_diag(:,3)),'b-'); 
    grid on; title('Position Uncertainty (1σ)'); xlabel('Time (s)'); ylabel('Uncertainty');
    legend('X','Y','θ');
    
    % Velocity estimates
    subplot(3,3,7);
    plot(t,filter_states.x_history(:,4),'r-',t,filter_states.x_history(:,5),'g-',t,filter_states.x_history(:,6),'b-');
    grid on; title('Velocity Estimates'); xlabel('Time (s)'); ylabel('Velocity');
    legend('Vx','Vy','ω');
    
    % Bias estimates
    subplot(3,3,8); 
    plot(t,filter_states.x_history(:,7),'r-',t,filter_states.x_history(:,8),'g-',t,filter_states.x_history(:,9),'b-'); 
    grid on; title('Bias Estimates'); xlabel('Time (s)'); ylabel('Bias');
    legend('Acc X','Acc Y','Gyro Z');
    
    % Vibration states
    subplot(3,3,9); 
    plot(t,filter_states.x_history(:,10),'r-',t,filter_states.x_history(:,11),'g-'); 
    grid on; title('Vibration State Estimates'); xlabel('Time (s)'); ylabel('Vibration Accel');
    legend('X','Y');
    
    sgtitle('IMPROVED Extended Kalman Filter - Vibration Rejection Results');
    
    % Additional convergence plot
    figure('Position',[300,200,800,400]);
    subplot(1,2,1);
    semilogy(t,pos_error,'r-','LineWidth',2);
    grid on; title('Position Error Convergence'); xlabel('Time (s)'); ylabel('Position Error (m)');
    
    subplot(1,2,2);
    plot(t,rad2deg(abs(estimated_pose(:,3)-true_pose(:,3))),'b-','LineWidth',2);
    grid on; title('Orientation Error Convergence'); xlabel('Time (s)'); ylabel('Orientation Error (deg)');
end
