function resultado = Control_PI_vertical

    % Etapa 5: control proporcional más acción integral.
    % El LQI formal se calculará cuando se identifique el modelo
    % de estados de la planta.

    % Conexión con ROS 2
    nodo = ros2node("/matlab_control_pi_vertical", 0);

    % Lectura de la pose del BlueROV2
    subPose = ros2subscriber( ...
        nodo, "/bluerov2/pose_gt", "geometry_msgs/Pose");

    % Publicadores para los propulsores verticales
    pub5 = ros2publisher( ...
        nodo, "/bluerov2/cmd_thruster5", "std_msgs/Float64");
    pub6 = ros2publisher( ...
        nodo, "/bluerov2/cmd_thruster6", "std_msgs/Float64");

    % Envía empuje cero si la función termina o se interrumpe
    apagar = onCleanup(@() enviarCero(pub5, pub6));

    msg5 = ros2message(pub5);
    msg6 = ros2message(pub6);

    % Inicia con empuje cero
    msg5.data = 0.0;
    msg6.data = 0.0;
    send(pub5, msg5);
    send(pub6, msg6);
    pause(1);

    % Profundidad relativa inicial
    poseInicial = receive(subPose, 5);
    z0 = poseInicial.position.z;

    % Referencia y parámetros del controlador
    referenciaDeseada = 1.0;  % m, positiva hacia abajo
    Kp = 15.0;                 % N/m por propulsor
    Ki = 0.50;                 % N/(m*s), valor inicial de prueba
    empujeMaximo = 15.0;       % N por propulsor
    bandaMuerta = 0.005;       % m
    Ts = 0.20;                 % s, periodo nominal
    tiempoTotal = 60;          % s

    % Límites de profundidad respecto a la posición inicial
    profundidadMinima = -0.05; % m
    profundidadMaxima = 1.10;  % m

    % Reserva memoria para los datos
    N = round(tiempoTotal / Ts);
    tiempo = zeros(N, 1);
    deltaT = zeros(N, 1);
    referencia = referenciaDeseada * ones(N, 1);
    profundidad = zeros(N, 1);
    errorProfundidad = zeros(N, 1);
    integralError = zeros(N, 1);
    controlP = zeros(N, 1);
    controlI = zeros(N, 1);
    empuje = zeros(N, 1);

    acumuladoError = 0;
    tiempoAnterior = 0;
    reloj = tic;
    muestras = 0;

    for k = 1:N
        pause(Ts);

        % Lee la pose más reciente
        poseActual = subPose.LatestMessage;

        % Calcula el tiempo real entre muestras
        tiempo(k) = toc(reloj);
        deltaT(k) = tiempo(k) - tiempoAnterior;
        if deltaT(k) <= 0
            deltaT(k) = Ts;
        end
        tiempoAnterior = tiempo(k);

        % Profundidad relativa y error
        profundidad(k) = z0 - poseActual.position.z;
        errorProfundidad(k) = ...
            referenciaDeseada - profundidad(k);
        muestras = k;

        % Detiene el ensayo si se supera el límite de profundidad
        if profundidad(k) < profundidadMinima || ...
                profundidad(k) > profundidadMaxima
            controlP(k) = 0.0;
            controlI(k) = 0.0;
            empuje(k) = 0.0;

            msg5.data = 0.0;
            msg6.data = 0.0;
            send(pub5, msg5);
            send(pub6, msg6);

            warning('Se alcanzó el límite de profundidad configurado.');
            break;
        end

        % Término proporcional
        controlP(k) = Kp * errorProfundidad(k);

        % Integra el error usando el tiempo real entre muestras.
        % Dentro de la banda muerta, conserva el acumulado sin aumentarlo.
        if abs(errorProfundidad(k)) > bandaMuerta
            integralTentativa = acumuladoError + ...
                errorProfundidad(k) * deltaT(k);
        else
            integralTentativa = acumuladoError;
        end

        % Evita que el integrador aumente mientras el empuje
        % está saturado en la misma dirección que el error.
        empujeTentativo = controlP(k) + Ki * integralTentativa;

        if abs(empujeTentativo) <= empujeMaximo || ...
                sign(errorProfundidad(k)) ~= sign(empujeTentativo)
            acumuladoError = integralTentativa;
        end

        % Término integral y orden total limitada
        integralError(k) = acumuladoError;
        controlI(k) = Ki * acumuladoError;

        empuje(k) = controlP(k) + controlI(k);
        empuje(k) = min(max(empuje(k), -empujeMaximo), ...
            empujeMaximo);

        % Asignación para profundidad positiva hacia abajo
        msg5.data = -empuje(k);
        msg6.data =  empuje(k);
        send(pub5, msg5);
        send(pub6, msg6);
    end

    % Recorta los vectores si el ensayo terminó antes
    tiempo = tiempo(1:muestras);
    deltaT = deltaT(1:muestras);
    referencia = referencia(1:muestras);
    profundidad = profundidad(1:muestras);
    errorProfundidad = errorProfundidad(1:muestras);
    integralError = integralError(1:muestras);
    controlP = controlP(1:muestras);
    controlI = controlI(1:muestras);
    empuje = empuje(1:muestras);

    % Envía empuje cero antes de presentar resultados
    clear apagar

    % Organiza los resultados
    resultado = table(tiempo, deltaT, referencia, profundidad, ...
        errorProfundidad, integralError, controlP, controlI, empuje, ...
        'VariableNames', ...
        {'Tiempo_s', 'DeltaT_s', 'Referencia_m', 'Profundidad_m', ...
         'Error_m', 'IntegralError_m_s', 'ControlP_N', ...
         'ControlI_N', 'EmpujePorPropulsor_N'});

    % Gráficas
    figure;

    subplot(3, 1, 1);
    plot(tiempo, referencia, '--', 'LineWidth', 1.4);
    hold on;
    plot(tiempo, profundidad, 'LineWidth', 1.4);
    hold off;
    grid on;
    ylabel('Profundidad [m]');
    legend('Referencia', 'Medida', 'Location', 'best');
    title('Control proporcional con acción integral');

    subplot(3, 1, 2);
    plot(tiempo, errorProfundidad, 'LineWidth', 1.4);
    grid on;
    ylabel('Error [m]');

    subplot(3, 1, 3);
    plot(tiempo, controlP, '--', ...
        tiempo, controlI, ':', ...
        tiempo, empuje, 'LineWidth', 1.3);
    grid on;
    xlabel('Tiempo [s]');
    ylabel('Empuje [N]');
    legend('Acción P', 'Acción I', 'Orden aplicada', ...
        'Location', 'best');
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