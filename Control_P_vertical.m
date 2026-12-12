
function resultado = Control_P_vertical
clear       % Elimina todas las variables del Workspace (memoria)
clc         % Limpia todo el texto de la Command Window (consola)
close all   % Cierra todas las ventanas de figuras/gráficos abiertas
    % Conexión con ROS 2
    nodo = ros2node("/matlab_control_p_vertical", 0);

    % Lectura de la pose del BlueROV2
    subPose = ros2subscriber( ...
        nodo, "/bluerov2/pose_gt", "geometry_msgs/Pose");

    % Publicadores para los propulsores verticales
    pub5 = ros2publisher( ...
        nodo, "/bluerov2/cmd_thruster5", "std_msgs/Float64");
    pub6 = ros2publisher( ...
        nodo, "/bluerov2/cmd_thruster6", "std_msgs/Float64");

    % Si la función termina, intenta enviar empuje cero
    apagar = onCleanup(@() enviarCero(pub5, pub6));

    msg5 = ros2message(pub5);
    msg6 = ros2message(pub6);

    % Inicio seguro con empuje cero
    msg5.data = 0.0;
    msg6.data = 0.0;
    send(pub5, msg5);
    send(pub6, msg6);
    pause(1);

    % Posición vertical inicial
    poseInicial = receive(subPose, 5);
    z0 = poseInicial.position.z;

    % Referencia y parámetros del controlador
    referenciaDeseada = 1.0;  % m, profundidad hacia abajo
    Kp = 15.0;                   % N/m por propulsor
    empujeMaximo = 40.0;         % N por propulsor
    bandaMuerta = 0.005;        % m
    Ts = 0.20;                  % s: muestreo a 5 Hz
    tiempoTotal = 30;           % s: duración máxima

    % Límites de seguridad respecto a la posición inicial
    profundidadMinima = -0.05;  % m
    profundidadMaxima = 2;   % m

    N = round(tiempoTotal / Ts);
    tiempo = zeros(N, 1);
    referencia = referenciaDeseada * ones(N, 1);
    profundidad = zeros(N, 1);
    errorProfundidad = zeros(N, 1);
    empuje = zeros(N, 1);

    reloj = tic;
    muestras = 0;

    for k = 1:N
        pause(Ts);

        % Lee la pose más reciente y calcula profundidad y error
        poseActual = subPose.LatestMessage;
        profundidad(k) = z0 - poseActual.position.z;
        errorProfundidad(k) = ...
            referenciaDeseada - profundidad(k);
        tiempo(k) = toc(reloj);

        muestras = k;

        % Detiene la prueba si se supera el intervalo permitido
        if profundidad(k) < profundidadMinima || ...
                profundidad(k) > profundidadMaxima
            empuje(k) = 0.0;
            msg5.data = 0.0;
            msg6.data = 0.0;
            send(pub5, msg5);
            send(pub6, msg6);
            warning('Se alcanzó el límite de profundidad configurado.');
            break;
        end

        % Control proporcional con límite y banda muerta
        if abs(errorProfundidad(k)) <= bandaMuerta
            empuje(k) = 0.0;
        else
            empuje(k) = Kp * errorProfundidad(k);
            empuje(k) = min(max(empuje(k), -empujeMaximo), ...
                empujeMaximo);
        end

        % Para profundidad positiva hacia abajo:
        % el modelo usa signos opuestos en los propulsores 5 y 6
        msg5.data = -empuje(k);
        msg6.data =  empuje(k);
        send(pub5, msg5);
        send(pub6, msg6);
    end

    % Recorta los vectores si la prueba terminó antes del tiempo máximo
    tiempo = tiempo(1:muestras);
    referencia = referencia(1:muestras);
    profundidad = profundidad(1:muestras);
    errorProfundidad = errorProfundidad(1:muestras);
    empuje = empuje(1:muestras);

    % La limpieza envía empuje cero antes de mostrar las gráficas
    clear apagar

    resultado = table(tiempo, referencia, profundidad, ...
        errorProfundidad, empuje, ...
        'VariableNames', ...
        {'Tiempo_s', 'Referencia_m', 'Profundidad_m', ...
         'Error_m', 'EmpujePorPropulsor_N'});

    figure;

    subplot(3, 1, 1);
    plot(tiempo, referencia, '--', 'LineWidth', 1.4);
    hold on;
    plot(tiempo, profundidad, 'LineWidth', 1.4);
    hold off;
    grid on;
    ylabel('Profundidad [m]');
    legend('Referencia', 'Medida', 'Location', 'best');
    title('Control proporcional de profundidad');

    subplot(3, 1, 2);
    plot(tiempo, errorProfundidad, 'LineWidth', 1.4);
    grid on;
    ylabel('Error [m]');

    subplot(3, 1, 3);
    plot(tiempo, empuje, 'LineWidth', 1.4);
    grid on;
    xlabel('Tiempo [s]');
    ylabel('Empuje [N]');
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
        % No hay acción si ROS 2 ya se desconectó.
    end
end