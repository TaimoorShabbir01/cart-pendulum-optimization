function systemOptimization
    % Define system parameters
    cartMass = 3; % Mass of the cart (kg)
    pendulumMass = 1; % Mass of the pendulum (kg)
    pendulumLength = 1; % Length of the pendulum (m)
    gravity = 9.81; % Acceleration due to gravity (m/s^2)

    % Define initial conditions and target
    initialConditions = [0, 0]; % Initial conditions: [cart position (m), pendulum angle (rad)]
    targetPosition = [1, 0.5]; % Target position: [cart position (m), pendulum angle (rad)]
    simulationEndTime = 2; % Duration of the simulation (seconds)

    % Set up the optimization problem
    % Define the objective function for the optimization
    objectiveFunction = @(controlCoefficients) objective(controlCoefficients, initialConditions, targetPosition, cartMass, pendulumMass, pendulumLength, gravity, simulationEndTime);

    % Initial guess for the polynomial coefficients for control input
    initialControlCoefficients = zeros(1, 6); 

    % Options for the optimization solver
    optimizationOptions = optimoptions('fmincon', 'Display', 'iter', 'Algorithm', 'sqp');

    % Constraint for pendulum tip velocity
    velocityConstraint = @(controlCoefficients) pendulum_tip_velocity_constraint(controlCoefficients, initialConditions, cartMass, pendulumMass, pendulumLength, gravity, simulationEndTime, targetPosition);

    % Solve the optimization problem without the velocity constraint
    [optimizedControlCoefficients, ~] = fmincon(objectiveFunction, initialControlCoefficients, [], [], [], [], [], [], [], optimizationOptions);
  
 
                                         %%%% For Part b%%%%
                                         
    % Solve the optimization problem with the velocity constraint
    %[optimizedControlCoefficients, ~] = fmincon(objectiveFunction, initialControlCoefficients, [], [], [], [], [], [], velocityConstraint, optimizationOptions);
  
    % Simulate the system with the optimal control input
    [timeVector, systemStates] = simulate_system(optimizedControlCoefficients, initialConditions, cartMass, pendulumMass, pendulumLength, gravity, simulationEndTime);

    % Generate and display figures
    create_figure(timeVector, systemStates, targetPosition, optimizedControlCoefficients, pendulumLength);

    % Animate the pendulum trajectory
    animate_pendulum_trajectory(timeVector, systemStates, targetPosition, pendulumLength);
end


                         % Objective function for the optimization problem %
 % This function calculates the value of the objective function for a given set of control coefficients.
 % It simulates the system's behavior with these coefficients and then calculates how far the final state
 % of the system is from the desired target position.

function J = objective(controlCoefficients, initialConditions, targetPosition, cartMass, pendulumMass, pendulumLength, gravity, simulationEndTime)

    % Simulate the system with the provided control coefficients
    [timeVector, systemStates] = simulate_system(controlCoefficients, initialConditions, cartMass, pendulumMass, pendulumLength, gravity, simulationEndTime);

    % Extract the final state from the simulation
    finalState = systemStates(end, :);
    cartPositionFinal = finalState(1);
    pendulumAngleFinal = finalState(2);

    % Calculate the position of the pendulum tip
    pendulumTipX = cartPositionFinal + pendulumLength * sin(pendulumAngleFinal);
    pendulumTipY = -pendulumLength * cos(pendulumAngleFinal);
    pendulumTipPosition = [pendulumTipX, pendulumTipY];

    % Compute the objective function value of the Euclidean distance
    % between the pendulum tip's final position and the target position
    J = (norm(pendulumTipPosition - targetPosition))^2;
end


             % This function simulates the motion of a cart-pendulum system over a given time span %
    % It integrates the system's differential equations using control coefficients for the cart's force.

function [t, states] = simulate_system(controlCoefficients, initialConditions, cartMass, pendulumMass, pendulumLength, gravity, simulationEndTime)
    
    % Define the time span for the simulation
    timeSpan = [0 simulationEndTime];

    % Nested function for the system's differential equations
    function dydt = cartPendulumODE(time, state)
        % Extract state variables
        cartPosition = state(1); % Cart's horizontal position
        pendulumAngle = state(2); % Pendulum's angle from the vertical
        cartVelocity = state(3); % Cart's horizontal velocity
        pendulumAngularVelocity = state(4); % Pendulum's angular velocity

        % Calculate the control input (force on the cart) using polynomial coefficients
        controlInput = polyval(controlCoefficients, time);

        % Equations of motion for the cart-pendulum system
        % These equations are derived from the system's Lagrangian.
        accelerationCart = (controlInput - pendulumMass * pendulumLength * pendulumAngularVelocity^2 * sin(pendulumAngle) + pendulumMass * gravity * cos(pendulumAngle) * sin(pendulumAngle)) / (cartMass + pendulumMass * (1 - cos(pendulumAngle)^2));
        angularAccelerationPendulum = -(gravity * sin(pendulumAngle) + accelerationCart * cos(pendulumAngle)) / pendulumLength;

        % Return the derivatives of state variables
        dydt = [cartVelocity; pendulumAngularVelocity; accelerationCart; angularAccelerationPendulum];
    end

    % Initial state of the system
    % Adding zeros for initial velocities of cart and pendulum
    initialState = [initialConditions, 0, 0]; % [cart position, pendulum angle, cart velocity, pendulum angular velocity]

    % Integrate the system's equations over the specified time span using ode45
    % ode45 is a MATLAB function for solving ordinary differential equations
    [t, states] = ode45(@cartPendulumODE, timeSpan, initialState);
end


                          % Constraint function for the optimization problem %
   % This function defines the constraints for the pendulum's tip position and velocity.
   % It simulates the system and ensures that at the final time, the pendulum's tip is at the target position and its velocity is zero.

function [inequalityConstraints, equalityConstraints] = pendulum_tip_velocity_constraint(controlCoefficients, initialConditions, cartMass, pendulumMass, pendulumLength, gravity, simulationEndTime, targetPosition)
   
    % Simulate the system with the given control coefficients
    [timeVector, systemStates] = simulate_system(controlCoefficients, initialConditions, cartMass, pendulumMass, pendulumLength, gravity, simulationEndTime);
    
    % Extract the final state of the system
    finalState = systemStates(end, :);
    finalCartPosition = finalState(1);       % Final horizontal position of the cart
    finalPendulumAngle = finalState(2);      % Final angle of the pendulum
    finalCartVelocity = finalState(3);       % Final horizontal velocity of the cart
    finalPendulumAngularVelocity = finalState(4); % Final angular velocity of the pendulum

    % Calculate the final position and velocity of the pendulum's tip
    pendulumTipX = finalCartPosition + pendulumLength * sin(finalPendulumAngle);
    pendulumTipY = -pendulumLength * cos(finalPendulumAngle);
    pendulumTipVelocityX = finalCartVelocity + pendulumLength * finalPendulumAngularVelocity * cos(finalPendulumAngle); % Horizontal component
    pendulumTipVelocityY = -pendulumLength * finalPendulumAngularVelocity * sin(finalPendulumAngle);                    % Vertical component
    pendulumTipVelocityMagnitude = sqrt(pendulumTipVelocityX^2 + pendulumTipVelocityY^2);                              % Total velocity magnitude

    % Define the position constraint: Pendulum tip should be at the target position
    positionConstraint = [pendulumTipX - targetPosition(1), pendulumTipY - targetPosition(2)];

    % Define the velocity constraint: Velocity of the pendulum tip should be zero
    velocityConstraint = pendulumTipVelocityMagnitude;

    % Set up the constraints for the optimization problem
    equalityConstraints = [positionConstraint, velocityConstraint]; % These constraints are to be zero
    inequalityConstraints = []; % No inequality constraints in this problem
end


                                   % Extract system states for plotting. %
    % The states include the cart position (x), cart velocity (x_dot), pendulum angle (phi), and pendulum angular velocity (phi_dot).
function create_figure(t, states, target_position, c, l)
    
    x = states(:, 1);        % Cart position (meters)
    x_dot = states(:, 3);    % Cart velocity (meters/second)
    phi = states(:, 2);      % Pendulum angle (radians)
    phi_dot = states(:, 4);  % Pendulum angular velocity (radians/second)

    % Compute the control input over time. The control input is calculated
    % using the polynomial coefficients 'c' and the time vector 't'.
    u = polyval(c, t);

    % Create a figure to plot the system states. Each state is plotted as a
    % function of time to visualize how it changes over the course of the simulation.
    figure;
    plot(t, x, 'Color', [0 0.4470 0.7410], 'LineStyle', '-', 'DisplayName', '$x $', 'LineWidth', 2);
    hold on;
    plot(t, x_dot, 'Color', [0.8500 0.3250 0.0980], 'LineStyle', '-', 'DisplayName', '$\dot{x}$', 'LineWidth', 2);
    plot(t, phi, 'Color', [0.9290 0.6940 0.1250], 'LineStyle', '-', 'DisplayName', ['$\phi $'], 'LineWidth', 2);
    plot(t, phi_dot, 'Color', [0.5, 0, 0.5], 'LineStyle', '-', 'DisplayName', ['$\dot{\phi}$ '], 'LineWidth', 2);
    legend('Interpreter', 'latex');
    hold off;

    % Customize the plot with a title, labels, and grid.
    title('States');
    xlabel('time (s)');
    ylabel('States');
    legend('show');
    grid on;

    % Create a separate figure to plot the control input. This plot shows how the control input changes over time.
    figure;
    plot(t, u, 'Color', [0 0.4470 0.7410], 'LineStyle', '-', 'DisplayName', 'Control Input u(t)', 'LineWidth', 2);
    title('Input');
    xlabel('time (s)');
    ylabel('u(N)');
    grid on;
end


                % Initialize a figure to animate the pendulum's trajectory % 
    % The figure's axes are set to be equal for accurate representation of motion.
function animate_pendulum_trajectory(t, states, target_position, l)
    
    figure;
    axis equal;
    grid on;
    xlim([-2, 3]); % Set x-axis limits based on expected motion range of the pendulum
    ylim([-2, 2]); % Set y-axis limits
    hold on;

    % Plot the target position as a blue cross. This marks the goal position for the pendulum.
    target_plot = plot(target_position(1), target_position(2), 'bx', 'MarkerSize', 15, 'LineWidth', 1, 'Color', [0 0.4470 0.7410]);

    % Select a set of time intervals to capture snapshots of the pendulum's motion. 
    % This helps in visualizing the trajectory with 100 discrete points.
    snapshot_intervals = round(linspace(1, length(t), 100)); % Choose 100 intervals for snapshots

    % Initialize arrays to store the trajectory path of the pendulum's tip.
    trajectory_x = [];
    trajectory_y = [];

    % Define the color gradient for the pendulum: starting from black and gradually turning to orange.
    start_color = [0, 0, 0]; % Black
    end_color = [255, 153, 51] / 255; % Orange (normalized RGB values)

    % Loop through each interval, plotting the pendulum's position at that instance.
    for k = 1:length(snapshot_intervals)
        idx = snapshot_intervals(k);

        % Get the position of the cart and the angle of the pendulum at the current snapshot.
        x_cart = states(idx, 1);
        phi = states(idx, 2);

        % Calculate the positions of the pendulum  for visualization.
        stick_x = [x_cart, x_cart + l*sin(phi)];
        stick_y = [0, -l*cos(phi)];
        head_x = x_cart + l*sin(phi);
        head_y = -l*cos(phi);

        % Append the current pendulum tip position to the trajectory path.
        trajectory_x = [trajectory_x, head_x];
        trajectory_y = [trajectory_y, head_y];

        % Interpolate the current color based on the snapshot's sequence in the animation.
        fraction = (k-1) / (length(snapshot_intervals)-1);
        current_color = (1 - fraction) * start_color + fraction * end_color;

        % Draw the pendulum and its path at the current snapshot.
        final_state_plot = line(stick_x, stick_y, 'Color', current_color, 'LineWidth', 2);
        plot(x_cart, 0, 'o', 'Color', current_color, 'MarkerFaceColor', current_color, 'MarkerSize', 5);
        plot(head_x, head_y, 'o', 'Color', current_color, 'MarkerFaceColor', current_color, 'MarkerSize', 5);
    end

    
    % Highlight the initial state of the pendulum.
    initial_state_idx = snapshot_intervals(1);
    x_cart_initial = states(initial_state_idx, 1);
    phi_initial = states(initial_state_idx, 2);
    stick_x_initial = [x_cart_initial, x_cart_initial + l*sin(phi_initial)];
    stick_y_initial = [0, -l*cos(phi_initial)];
    initial_state_plot = line(stick_x_initial, stick_y_initial, 'Color', [0, 0, 0], 'LineWidth', 2);

    % Add a dashed line to show the trajectory
    plot(trajectory_x, trajectory_y, '--', 'Color', [0, 0, 0]);
    legend([initial_state_plot, final_state_plot, target_plot], 'Initial State', 'Final State', 'Target');

    hold off;
end
