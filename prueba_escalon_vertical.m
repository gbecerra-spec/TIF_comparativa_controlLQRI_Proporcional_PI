function resultado = prueba_escalon_vertical

    % Conexión con ROS 2
    nodo = ros2node("/matlab_prueba_escalon", 0);

    % Medición de la pose del BlueROV2
    subPose = ros2subscriber( ...
        nodo, "/bluerov2/pose_gt", "geometry_msgs/Pose");

    % Entradas de empuje de los dos propulsores verticales
    pub5 = ros2publisher( ...
        nodo, "/bluerov2/cmd_thruster5", "std_msgs/Float64");
    pub6 = ros2publisher( ...
        nodo, "/bluerov2/cmd_thruster6", "std_msgs/Float64");

    % Garantiza empuje cero si la función termina o ocurre un error
    apagar = onCleanup(@() enviarCero(pub5, pub6));

    msg5 = ros2message(pub5);
    msg6 = ros2message(pub6);

    % Inicia con los propulsores en cero
    msg5.data = 0.0;
    msg6.data = 0.0;
    send(pub5, msg5);
    send(pub6, msg6);
    pause(1);

    % Posición inicial: z positivo apunta hacia arriba
    poseInicial = receive(subPose, 5);
    z0 = poseInicial.position.z;

    % Escalón acotado: 1 N por propulsor durante 5 s
    Fescalon = 5.0;
    tiempoEscalon = 5.0;
    tiempoTotal = 30.0;

    t = [];
    z = [];
    u = [];

    reloj = tic;
    k = 0;

    while toc(reloj) < tiempoTotal
        tiempoActual = toc(reloj);

        if tiempoActual < tiempoEscalon
            empuje = Fescalon;
        else
            empuje = 0.0;
        end

        msg5.data = -empuje;
        msg6.data = empuje;
        send(pub5, msg5);
        send(pub6, msg6);

        poseActual = subPose.LatestMessage;

        k = k + 1;
        t(k) = toc(reloj);
        z(k) = poseActual.position.z;
        u(k) = empuje;

        pause(0.1);
    end

    % Profundidad relativa positiva hacia abajo
    profundidad = z0 - z;

    % Guarda los datos medidos en una tabla de MATLAB
    resultado = table(t(:), u(:), z(:), profundidad(:), ...
        'VariableNames', ...
        {'Tiempo_s', 'EmpujePorPropulsor_N', 'z_Mundo_m', ...
         'ProfundidadRelativa_m'});

    % Detiene el empuje antes de mostrar las gráficas
    clear apagar

    figure;

    subplot(2, 1, 1);
    stairs(t, u, 'LineWidth', 1.5);
    xline(tiempoEscalon, '--');
    grid on;
    ylabel('Empuje por propulsor [N]');
    title('Entrada escalón aplicada desde MATLAB');

    subplot(2, 1, 2);
    plot(t, profundidad, 'LineWidth', 1.5);
    xline(tiempoEscalon, '--');
    grid on;
    xlabel('Tiempo [s]');
    ylabel('Cambio de profundidad [m]');
    title('Respuesta vertical del BlueROV2');

end

function enviarCero(pub5, pub6)
    try
        msg5 = ros2message(pub5);
        msg6 = ros2message(pub6);
        msg5.data = 0.0;
        msg6.data = 0.0;
        send(pub5, msg5);
        send(pub6, msg6);
    catch
        % Si ROS 2 ya se desconectó, no hay nada más que enviar.
    end
end