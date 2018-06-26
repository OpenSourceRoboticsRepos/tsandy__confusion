% This script imports the data from the confusion logger and plots a
% simplified version of it, just showing the data of the newest state
% in the batch of each iteration.

clear;
clc;

% *** Configuration ***
plot_state = true; % Plotting states
plot_static_parameters = true; % Plotting static parameters
plot_residuals = true; % Plotting residuals
separate_figures = false; % Separating the plots of the three options above into multiple figures

% Import data
importConFusionFromText;
disp('Finished importing data.');

%% Plotting variables
num_state_params = size(stateNames, 2);
num_state_params_ext = sum(stateLengths);
num_static_params = length(fieldnames(staticParameters));
num_process_sensors = max(processResidualBatches{end}(:,2)) + 1;
num_update_sensors = max(updateResidualBatches{end}(:,2)) + 1;
static_param_names = fieldnames(staticParameters);
num_plots = plot_state * num_state_params +  plot_static_parameters * num_static_params ...
    + plot_residuals * 3;
rows = ceil(sqrt(num_plots));
columns = ceil(num_plots / rows);
axes = zeros(num_plots);

% Plotting general
tot_plot_index = 1;
page_tot_plot_index = 1;
set(0,'defaultAxesColorOrder', [0 0 1; 1 0 0; 0 1 0; 0 1 1], ...
      'defaultAxesLineStyleOrder','-|--|:')
if not(separate_figures) 
    figure('name','ConFusion Analysis');
end

% Plot State parameters of the newest state of the batch
if plot_state
    if separate_figures
        figure('name','ConFusion Analysis - State');
        rows = ceil(sqrt(plot_state * num_state_params));
        columns = ceil(plot_state * num_state_params / rows);
    end

    num_states = size(batches, 2);
    states_new = zeros(1 + num_state_params_ext, num_states);
    for i=1:num_states
        states_new(1, i) = batches{i}.time(end); 
        param_index = 2;   
        for j=1:num_state_params  
            states_new(param_index:param_index+stateLengths(j)-1, i) = batches{i}.(stateNames{j})(end, :);
            param_index = param_index + stateLengths(j);
        end
    end

    param_index = 2;
    for i=1:num_state_params
        axes(tot_plot_index) = subplot(rows, columns, page_tot_plot_index); hold on; grid on;
        tot_plot_index = tot_plot_index + 1;
        page_tot_plot_index = page_tot_plot_index + 1;
        for j=1:stateLengths(i)
            plot(states_new(1,:), states_new(param_index,:));
            param_index = param_index + 1;
        end
        ylabel(stateNames{i}, 'interpreter', 'none');
    end
end

% Plot Static parameters
if plot_static_parameters
    if separate_figures
        figure('name','ConFusion Analysis - Static Parameters');
        rows = ceil(sqrt(plot_static_parameters * num_static_params));
        columns = ceil(plot_static_parameters * num_static_params / rows);
        page_tot_plot_index = 1;
    end

    for i=1:num_static_params
        axes(tot_plot_index) = subplot(rows, columns, page_tot_plot_index); hold on; grid on;
        tot_plot_index = tot_plot_index + 1;
        page_tot_plot_index = page_tot_plot_index + 1;
        param_index = 1;
        for j=1:size(staticParameters.(static_param_names{i}), 2)-1
            plot(staticParameters.(static_param_names{i})(:, 1), ...
                staticParameters.(static_param_names{i})(:, 1+param_index));
            param_index = param_index + 1;
        end
        ylabel(static_param_names(i), 'interpreter', 'none');
    end
end

% Plot the residual squared norms
if plot_residuals
    if separate_figures
        figure('name','ConFusion Analysis - Residuals');
        rows = ceil(sqrt(plot_residuals * 3));
        columns = ceil(plot_residuals * 3 / rows);
        page_tot_plot_index = 1;
    end
    
    % Prior residuals
    prior_residuals = zeros(2, size(priorResiduals, 1), 1);
    for i=1:size(priorResiduals, 1)
        prior_residuals(1, i) = priorResiduals(i, 1);
        prior_residuals(2, i) = priorResiduals(i, 2:end) * priorResiduals(i, 2:end)';
    end

    axes(tot_plot_index) = subplot(rows, columns, page_tot_plot_index); hold on; grid on;
    tot_plot_index = tot_plot_index + 1;
    page_tot_plot_index = page_tot_plot_index + 1;
    plot(states_new(1,:), prior_residuals(2, :));
    ylabel('e\_prior');
    
    % Process residuals of the newest states of the batches
    process_residuals = zeros(1 + num_process_sensors, size(processResidualBatches, 2));
    for i=1:size(processResidualBatches, 2)
        process_residuals(1, i) = processResidualBatches{i}(end, 1);
        for j=num_process_sensors:-1:1
            process_residuals(j+1, i) = processResidualBatches{i}(end-j+1, 3:end) * processResidualBatches{i}(end-j+1, 3:end)';
        end
    end
    
    axes(tot_plot_index) = subplot(rows, columns, page_tot_plot_index); hold on; grid on;
    tot_plot_index = tot_plot_index + 1;
    page_tot_plot_index = page_tot_plot_index + 1;
    for j=1:num_process_sensors
        plot(process_residuals(1, :), process_residuals(1+j, :));
    end
    ylabel('e\_process');
    
    % Update residuals of the newest states of the batches
    update_residuals = zeros(1 + num_update_sensors, size(updateResidualBatches, 2));
    for i=1:size(updateResidualBatches, 2)
        update_residuals(1, i) = updateResidualBatches{i}(end, 1);
        for j=num_update_sensors:-1:1
            update_residuals(j+1, i) = updateResidualBatches{i}(end-j+1, 3:end) * updateResidualBatches{i}(end-j+1, 3:end)';
        end
    end
    
    axes(tot_plot_index) = subplot(rows, columns, page_tot_plot_index); hold on; grid on;
    tot_plot_index = tot_plot_index + 1;
    page_tot_plot_index = page_tot_plot_index + 1;
    for j=1:num_update_sensors
        plot(update_residuals(1, :), update_residuals(1+j, :));
    end
    ylabel('e\_update');
end

linkaxes(axes,'x');
