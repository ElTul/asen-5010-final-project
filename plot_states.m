clear;
clc;
clear all;


set(groot, 'defaultLineLineWidth', 1.2);

data = readmatrix("integration__500s__u_0_0_0.csv");
fig_title = "Zero Control Torque";
filename  = "task07_u0";
plot_attitude(data, fig_title, filename)
plot_tracking_error(data, fig_title, filename)


data = readmatrix("integration__100s__u_1e-2_-1e-2_2e-2.csv");
fig_title = "Constant Control Torque";
filename  = "task07_u";
plot_attitude(data, fig_title, filename)
plot_tracking_error(data, fig_title, filename)


data = readmatrix("integration__500s__point_sun.csv");
fig_title = "Sun-Pointing Mode";
filename  = "task08";
plot_attitude(data, fig_title, filename)
plot_tracking_error(data, fig_title, filename)

data = readmatrix("integration__500s__point_nadir.csv");
fig_title = "Nadir-Pointing Mode";
filename  = "task09";
plot_attitude(data, fig_title, filename)
plot_tracking_error(data, fig_title, filename)


data = readmatrix("integration__500s__point_gmo.csv");
fig_title = "GMO-Pointing Mode";
filename  = "task10";
plot_attitude(data, fig_title, filename)
plot_tracking_error(data, fig_title, filename)



data = readmatrix("integration__6500s__final.csv");
fig_title = "Final Mission Simulation";
filename  = "task11";
plot_attitude(data, fig_title, filename)
plot_tracking_error(data, fig_title, filename)





function plot_attitude(data, fig_title, filename)
	f = figure("Visible", "off");
	t = tiledlayout(4, 1, 'TileSpacing', 'compact');

	sgtitle(sprintf("%s Response: Attitude, Angular Velocity, and Control Input w.r.t. Time", fig_title))
	fprintf("DESCRIPTION=%s Response: Attitude, Angular Velocity, and Control Input w.r.t. Time\n", fig_title)

    nexttile;
    plot(data(:, 2), data(:, 18), "k");
    ylim([-1.5, 2.5])
    yticks([-1, 0, 1, 2])
    yticklabels({"INVALID", "NADIR", "GMO", "SUN"})
    ylabel('Commanded Pointing State', 'Interpreter', 'latex')
    xlim([0 data(end, 2)])
    grid on;

    nexttile;
    plot(data(:, 2), data(:, 3:5))
    ylabel('$\mathbf{\sigma}_{B/N} [~]$', 'Interpreter', 'latex')
    xlim([0 data(end, 2)])
    grid on;
    legend('$\sigma_1$', '$\sigma_2$', '$\sigma_3$', 'Location', 'eastoutside', 'Orientation', 'vertical', 'Interpreter', 'latex');

    nexttile;
    plot(data(:, 2), data(:, 6:8))
    ylabel('${}^{B}\mathbf{\omega}_{B/N} [rad/s]$', 'Interpreter', 'latex')
    xlim([0 data(end, 2)])
    grid on;
    legend('$\omega_1$', '$\omega_2$', '$\omega_3$', 'Location', 'eastoutside', 'Orientation', 'vertical', 'Interpreter', 'latex');

    nexttile;
    plot(data(:, 2), data(:, 15:17));
    ylabel('$\mathbf{u} [N\,m]$', 'Interpreter', 'latex')
    xlabel('Time [s]', 'Interpreter', 'latex')
    xlim([0 data(end, 2)])
    grid on;
    legend('$u_1$', '$u_2$', '$u_3$', 'Location', 'eastoutside', 'Orientation', 'vertical', 'Interpreter', 'latex');

    saveas(f, sprintf("%s_attitude.png", filename))
    close(f)
    fprintf("Saved figure %s_attitude.png\n", filename)
end

function plot_tracking_error(data, fig_title, filename)
    f = figure("Visible", "off");
    t = tiledlayout(4, 1, 'TileSpacing', 'compact');

    sgtitle(sprintf("%s Tracking Error: Attitude, Angular Velocity, and Decoupled Tracking Error w.r.t. Time", fig_title))
    fprintf("DESCRIPTION=%s Tracking Error: Attitude, Angular Velocity, and Decoupled Tracking Error w.r.t. Time\n", fig_title)

    nexttile;
    plot(data(:, 2), data(:, 18), "k");
    ylim([-1.5, 2.5])
    yticks([-1, 0, 1, 2])
    yticklabels({"INVALID", "NADIR", "GMO", "SUN"})
    ylabel('Commanded Pointing State', 'Interpreter', 'latex')
    xlim([0 data(end, 2)])
    grid on;

    nexttile;
    plot(data(:, 2), data(:, 9:11));
    ylabel('$\mathbf{\sigma}_{B/R} [~]$', 'Interpreter', 'latex')
    xlim([0 data(end, 2)])
    grid on;
    legend('$\sigma_1$', '$\sigma_2$', '$\sigma_3$', 'Location', 'eastoutside', 'Orientation', 'vertical', 'Interpreter', 'latex');

    nexttile;
    plot(data(:, 2), data(:, 12:14));
    ylabel("${}^{B}\omega_{B/R} [rad/s]$", 'Interpreter', 'latex')
    xlim([0 data(end, 2)])
    grid on;
    legend('$\mathbf{\omega}_1$', '$\omega_2$', '$\omega_3$', 'Location', 'eastoutside', 'Orientation', 'vertical', 'Interpreter', 'latex');

    nexttile;
    epsilon = sqrt(data(:, 12:14).^2 + data(:, 9:11).^2);
    plot(data(:, 2), epsilon);
    ylabel('$\epsilon [~]$', 'Interpreter', 'latex');
    xlim([0 data(end, 2)])
    grid on;
    legend('$\epsilon_1$', '$\epsilon_2$', '$\epsilon_3$', 'Location', 'eastoutside', 'Orientation', 'vertical', 'Interpreter', 'latex');
    xlabel('Time [s]', 'Interpreter', 'latex')

    saveas(f, sprintf("%s_tracking_error.png", filename))
    close(f)
    fprintf("Saved figure %s_tracking_error.png\n", filename)
end



data = readmatrix("integration__1e5s__final.csv");

time        = data(:, 2);
comm_state  = data(:, 18);
n2          = data(:, 19);
delta_theta = data(:, 20);

f = figure('Visible', 'off');

sgtitle("Pointing Scenerio Logic Validation")

subplot(3,1,1)
plot(time, n2, "b")
ylabel('$\hat{n}_2$ [km]', 'Interpreter', 'latex')
xlabel("Time [s]")
xlim([0 1e5]);
grid on;

subplot(3,1,2)
plot(time, delta_theta)
yline(deg2rad(35), "--k", '35 deg', 'LabelHorizontalAlignment', 'right')
ylabel('$\Delta\theta$ [rad]', 'Interpreter', 'latex')
xlabel("Time [s]")
xlim([0 1e5]);
grid on;

subplot(3,1,3)
stairs(time, comm_state, "k");
ylabel('Commanded Pointing State', 'Interpreter', 'latex');
xlabel("Time [s]")
xlim([0 1e5]);
grid on;


saveas(f, "pointing_validation.png");
close(f);

fprintf("Analysis saved to integration_analysis.png\n");
