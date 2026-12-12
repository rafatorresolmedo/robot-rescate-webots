/**
 * @file    MyRobot.cpp
 * @brief   Controlador de rescate para el Pioneer II (Trabajo Final de Robótica, UC3M).
 */

#include "MyRobot.h"

//////////////////////////////////////////////
// CONSTRUCTOR / DESTRUCTOR
//////////////////////////////////////////////

MyRobot::MyRobot() : Robot()
{
    _paso_tiempo = (int)getBasicTimeStep();

    _motor_izq = getMotor("left wheel motor");
    _motor_der = getMotor("right wheel motor");
    _motor_izq->setPosition(INFINITY);
    _motor_der->setPosition(INFINITY);
    _motor_izq->setVelocity(0.0);
    _motor_der->setVelocity(0.0);

    _encoder_izq = getPositionSensor("left wheel sensor");
    _encoder_der = getPositionSensor("right wheel sensor");
    _encoder_izq->enable(_paso_tiempo);
    _encoder_der->enable(_paso_tiempo);

    for (int i = 0; i < NUM_SONARS; i++) {
        _sensor[i] = getDistanceSensor("ds" + to_string(i));
        _sensor[i]->enable(_paso_tiempo);
        _dist_sensor[i] = SENSOR_RANGE;
    }
    _sensores_iniciados = false;

    _brujula = getCompass("compass");
    _brujula->enable(_paso_tiempo);
    _gps = getGPS("gps");
    _gps->enable(_paso_tiempo);

    _camara = getCamera("camera_f");
    _camara->enable(_paso_tiempo);

    _fase = PHASE_GO;
    _estado = ORIENT;
    _vel_izq = _vel_der = 0.0;
    _cmd_izq = _cmd_der = 0.0;
    _x = _z = _yaw = _yaw_ant = 0.0;
    _enc_izq_ant = _enc_der_ant = 0.0;
    _gps_ant_x = _gps_ant_z = 0.0;
    _distancia_recorrida = 0.0;
    _localizacion_lista = false;
    _yaw_meta = M_PI;
    _avance_meta = SEARCH_Z;
    _error_ant = 0.0;
    _primer_paso_pd = true;
    _lado_rodeo = _ultimo_lado = RIGHT_SIDE;
    _avance_choque = 0.0;
    _ultimo_avance_choque = -100.0;
    _dist_inicio_rodeo = 0.0;
    _invertido = false;
    _inicio_escape = 0.0;
    _estado_antes_escape = GO_TO_GOAL;
    _victima.encontrada = false;
    _victima_vista = -100.0;
    _girado = 0.0;
    _rescate_victima_x = _rescate_victima_z = _rescate_robot_x = _rescate_robot_z = 0.0;
    _victimas_encontradas = 0;
    for (int i = 0; i < NUM_SCAN_POINTS; i++)
        _punto_visitado[i] = false;
    _fallos_aprox = 0;
    _indice_miga = -1;
    _usar_migas = false;
    _recto = false;
    _z_reintento_recto = 1e9;
    _volviendo_zona = false;
    _x_corregida = _z_corregida = false;
    _cam_libre = CAM_MAX_DIST;
    _cam_ok = true;
    _cam_confirmada = false;
    _cam_pasos_malos = 0;
}

MyRobot::~MyRobot()
{
    _motor_izq->setVelocity(0.0);
    _motor_der->setVelocity(0.0);
    _encoder_izq->disable();
    _encoder_der->disable();
    for (int i = 0; i < NUM_SONARS; i++)
        _sensor[i]->disable();
    _brujula->disable();
    _gps->disable();
    _camara->disable();
}

//////////////////////////////////////////////
// BUCLE PRINCIPAL
//////////////////////////////////////////////

void MyRobot::run()
{
    while (step(_paso_tiempo) != -1) {
        leer_sensores();

        if (!_localizacion_lista) {
            iniciar_localizacion();
            continue;
        }
        actualizar_odometria();
        corregir_con_gps();
        if (_fase == PHASE_GO || _fase == PHASE_SEARCH)
            guardar_miga();

        double dyaw = normalizar_angulo(_yaw - _yaw_ant);
        _yaw_ant = _yaw;
        if (_estado == SCAN || _estado == RESCUE_SPIN)
            _girado += fabs(dyaw);

        if (_fase == PHASE_SEARCH) {
            _victima = detectar_victima();
            if (_victima.encontrada)
                _victima_vista = getTime();
        } else {
            _victima.encontrada = false;
        }
        if (_cam_ok && _estado != SCAN && _estado != RESCUE_SPIN && _estado != FINISHED) {
            obstaculos_camara();
            comprobar_camara();
        }

        if (_fase == PHASE_SEARCH && !_volviendo_zona && _z < SEARCH_ZONE_MIN_Z
            && (_estado == GO_TO_GOAL || _estado == FOLLOW_BORDER)) {
            _volviendo_zona = true;
            fijar_meta(M_PI, SEARCH_Z);
        }

        bool en_movimiento = (_estado == ORIENT || _estado == GO_TO_GOAL || _estado == FOLLOW_PATH ||
                       _estado == FOLLOW_BORDER || _estado == APPROACH_VICTIM);
        if (en_movimiento && distancia_frente() <= TOO_CLOSE_DIST) {
            if (_estado == APPROACH_VICTIM && _victima.encontrada && fabs(_victima.angulo) < 0.35)
                iniciar_rescate();
            else
                iniciar_escape();
        }

        switch (_estado) {
        case ORIENT: {
            double error = error_rumbo_meta();
            if (fabs(error) < ORIENT_TOL)
                cambiar_estado(GO_TO_GOAL);
            else
                girar_sobre_si(error);
            break;
        }
        case GO_TO_GOAL:      ir_a_meta();      break;
        case FOLLOW_BORDER:   seguir_borde();   break;
        case ESCAPE:          escapar();          break;
        case SCAN:            escanear();            break;
        case APPROACH_VICTIM: acercarse_victima(); break;
        case RESCUE_SPIN:     vuelta_rescate();     break;
        case FOLLOW_PATH:     seguir_migas();     break;
        case FINISHED:        parar();            break;
        }

        aplicar_velocidades();
    }
}

//////////////////////////////////////////////
// NAVEGACIÓN Y OBSTÁCULOS
//////////////////////////////////////////////

void MyRobot::ir_a_meta()
{
    if (_fase == PHASE_SEARCH && _victima.encontrada) {
        cambiar_estado(APPROACH_VICTIM);
        return;
    }
    if (avance() >= _avance_meta) {
        meta_alcanzada();
        return;
    }
    if (distancia_frente() < FRONT_AVOID_DIST) {
        if (_fase == PHASE_RETURN && _recto && _indice_miga >= 0) {
            _recto = false;
            _usar_migas = true;
            _z_reintento_recto = _z - DIRECT_RETRY_DZ;
            cambiar_estado(FOLLOW_PATH);
            return;
        }
        iniciar_rodeo();
        return;
    }

    double error = error_rumbo_meta();
    if (fabs(error) > M_PI / 4.0) {
        cambiar_estado(ORIENT);
        return;
    }

    double d = fmin(distancia_frente(), fmin(_dist_sensor[2], _dist_sensor[13]));
    double velocidad = (d < FRONT_SLOW_DIST) ? CRUISE_SPEED * MIN_SPEED_FACTOR
                 : (obstaculo_cerca() ? CRUISE_SPEED : velocidad_camara(CRUISE_SPEED, FAST_SPEED, error));
    pd_rumbo(error, velocidad);

    double d_izq = fmin(_dist_sensor[2], _dist_sensor[3]);
    double d_der = fmin(_dist_sensor[13], _dist_sensor[12]);
    double repulsion = K_REPULSION * (d_izq - d_der);
    _vel_izq -= repulsion;
    _vel_der += repulsion;
}

void MyRobot::iniciar_rodeo(int lado_forzado)
{
    double libre_izq = fmin(_dist_sensor[1], _dist_sensor[2]);
    double libre_der = fmin(_dist_sensor[14], _dist_sensor[13]);
    double izq_x = -cos(_yaw);

    bool girar_izq = (libre_izq >= libre_der);
    if (fabs(libre_izq - libre_der) < 0.03) {
        girar_izq = (izq_x * _x < 0.0);
    }
    if (fabs(_x + (girar_izq ? izq_x : -izq_x)) > ARENA_HALF_WIDTH - 0.6) {
        girar_izq = !girar_izq;
    }
    if (avance() < _ultimo_avance_choque + SAME_SIDE_WINDOW) {
        girar_izq = (_ultimo_lado == RIGHT_SIDE);
    }
    if (lado_forzado != 0) {
        girar_izq = (lado_forzado > 0);
    }

    _lado_rodeo = girar_izq ? RIGHT_SIDE : LEFT_SIDE;
    _ultimo_lado = _lado_rodeo;
    _ultimo_avance_choque = fmax(_ultimo_avance_choque, avance());
    _avance_choque = avance();
    _dist_inicio_rodeo = _distancia_recorrida;
    _invertido = false;

    cambiar_estado(FOLLOW_BORDER);
}

void MyRobot::seguir_borde()
{
    double frente = distancia_frente();
    double recorrido = _distancia_recorrida - _dist_inicio_rodeo;

    if (_fase == PHASE_SEARCH && _victima.encontrada && _victima.distancia < 2.5) {
        cambiar_estado(APPROACH_VICTIM);
        return;
    }

    double requerido = _avance_choque - LEAVE_MARGIN
                      - fmax(0.0, recorrido - RELAX_AFTER_DIST) * RELAX_RATE;
    if ((recorrido > MIN_FOLLOW_DIST && fabs(error_rumbo_meta()) < LEAVE_HEADING_TOL
         && frente >= FRONT_SLOW_DIST && avance() >= requerido)
        || avance() >= _avance_meta) {
        reanudar_navegacion();
        return;
    }

    if (_fase == PHASE_RETURN && _usar_migas && recorrido > 0.8) {
        for (int i = 0; i <= _indice_miga; i++) {
            if (hypot(_migas_x[i] - _x, _migas_z[i] - _z) < CRUMB_LOOP_DIST) {
                _indice_miga = i;
                reanudar_navegacion();
                return;
            }
        }
    }

    double lado_x = (_lado_rodeo == LEFT_SIDE) ? -cos(_yaw) : cos(_yaw);
    bool siguiendo_pared_exterior = lado_x * (_x > 0.0 ? 1.0 : -1.0) > 0.5;
    if (!_invertido && fabs(cos(_yaw_meta)) > 0.7 && siguiendo_pared_exterior
        && fabs(_x) > ARENA_HALF_WIDTH - REVERSE_WALL_DIST
        && fabs(error_rumbo_meta()) > REVERSE_HEADING) {
        _lado_rodeo = (_lado_rodeo == RIGHT_SIDE) ? LEFT_SIDE : RIGHT_SIDE;
        _ultimo_lado = _lado_rodeo;
        _invertido = true;
        _dist_inicio_rodeo = _distancia_recorrida;
    }

    double s = (_lado_rodeo == RIGHT_SIDE) ? 1.0 : -1.0;
    if (frente < FRONT_BLOCKED_DIST) {
        _vel_izq = -s * TURN_SPEED;
        _vel_der = s * TURN_SPEED;
        return;
    }

    double d = distancia_lado(_lado_rodeo);
    double w;
    if (frente < FRONT_SLOW_DIST)
        w = s * 1.5;
    else if (d >= SENSOR_RANGE - 0.005)
        w = -s * LOST_BORDER_TURN;
    else {
        int lat_del = (_lado_rodeo == RIGHT_SIDE) ? 12 : 3;
        int lat_tras  = (_lado_rodeo == RIGHT_SIDE) ? 11 : 4;
        double pendiente = 0.0;
        if (_dist_sensor[lat_del] < SENSOR_RANGE - 0.005 && _dist_sensor[lat_tras] < SENSOR_RANGE - 0.005)
            pendiente = (_dist_sensor[lat_del] - _dist_sensor[lat_tras]) / LATERAL_SENSOR_GAP;
        w = -s * (K_FOLLOW * (d - FOLLOW_DIST) + K_ANGLE_FOLLOW * pendiente);
        w = fmax(-MAX_FOLLOW_TURN, fmin(MAX_FOLLOW_TURN, w));
    }

    double d_otro = distancia_lado(_lado_rodeo == RIGHT_SIDE ? LEFT_SIDE : RIGHT_SIDE);
    if (d_otro < FOLLOW_DIST)
        w -= s * K_REPULSION * (FOLLOW_DIST - d_otro);

    double base = FOLLOW_SPEED;
    if (frente >= FRONT_SLOW_DIST && d < SENSOR_RANGE - 0.005 && fabs(d - FOLLOW_DIST) < 0.06)
        base = velocidad_camara(FOLLOW_SPEED, FOLLOW_FAST_SPEED, 0.0);
    _vel_izq = base - w;
    _vel_der = base + w;
}

void MyRobot::iniciar_escape()
{
    _estado_antes_escape = (_estado == ORIENT) ? GO_TO_GOAL : _estado;
    _inicio_escape = getTime();
    cambiar_estado(ESCAPE);
}

void MyRobot::escapar()
{
    double t = getTime() - _inicio_escape;
    double sentido_giro;
    if (_estado_antes_escape == FOLLOW_BORDER)
        sentido_giro = (_lado_rodeo == RIGHT_SIDE) ? 1.0 : -1.0;
    else
        sentido_giro = (fmin(_dist_sensor[1], _dist_sensor[2]) >= fmin(_dist_sensor[14], _dist_sensor[13])) ? 1.0 : -1.0;

    if (t < ESCAPE_BACK_TIME) {
        double v = (distancia_atras() > REAR_CLEAR_DIST) ? -TURN_SPEED : 0.0;
        _vel_izq = _vel_der = v;
    } else if (t < ESCAPE_BACK_TIME + ESCAPE_TURN_TIME) {
        _vel_izq = -sentido_giro * TURN_SPEED;
        _vel_der = sentido_giro * TURN_SPEED;
    } else if (_estado_antes_escape == FOLLOW_BORDER) {
        cambiar_estado(FOLLOW_BORDER);
    } else if (_estado_antes_escape == APPROACH_VICTIM) {
        iniciar_escaneo();
    } else if (_estado_antes_escape == FOLLOW_PATH) {
        reanudar_navegacion();
    } else {
        iniciar_rodeo();
    }
}

//////////////////////////////////////////////
// VÍCTIMAS
//////////////////////////////////////////////

void MyRobot::iniciar_escaneo()
{
    _girado = 0.0;
    cambiar_estado(SCAN);
}

void MyRobot::escanear()
{
    if (_victima.encontrada) {
        cambiar_estado(APPROACH_VICTIM);
        return;
    }
    if (_girado >= 2.0 * M_PI) {
        ir_al_siguiente_punto();
        return;
    }
    _vel_izq = -SCAN_SPEED;
    _vel_der = SCAN_SPEED;
}

void MyRobot::acercarse_victima()
{
    if (!_victima.encontrada) {
        parar();
        if (getTime() - _victima_vista > LOST_VICTIM_TIME) {
            if (++_fallos_aprox >= MAX_APPROACH_TRIES) {
                _fallos_aprox = 0;
                ir_al_siguiente_punto();
            } else {
                iniciar_escaneo();
            }
        }
        return;
    }

    bool llena_imagen = (_victima.col_ini == 0 && _victima.col_fin == _camara->getWidth() - 1);
    bool cerca_delante = (distancia_frente() < FRONT_AVOID_DIST && fabs(_victima.angulo) < 0.35
                        && _victima.distancia < 1.4);
    if ((!_victima.cortada && _victima.distancia <= RESCUE_DIST) || llena_imagen || cerca_delante) {
        iniciar_rescate();
        return;
    }

    if (distancia_frente() < FRONT_AVOID_DIST) {
        _yaw_meta = normalizar_angulo(_yaw + _victima.angulo);
        _avance_meta = avance() + fmax(0.0, _victima.distancia - 1.0);
        _ultimo_avance_choque = -100.0;
        iniciar_rodeo();
        return;
    }

    if (fabs(_victima.angulo) > 0.5) {
        girar_sobre_si(_victima.angulo);
        return;
    }
    pd_rumbo(_victima.angulo, (_victima.distancia > 1.6) ? APPROACH_SPEED : APPROACH_SLOW_SPEED);
}

void MyRobot::iniciar_rescate()
{
    _girado = 0.0;
    double dist = fmin(_victima.distancia, RESCUE_EST_DIST);
    _rescate_victima_x = _x - dist * sin(_yaw + _victima.angulo);
    _rescate_victima_z = _z - dist * cos(_yaw + _victima.angulo);
    _rescate_robot_x = _x;
    _rescate_robot_z = _z;
    _fallos_aprox = 0;
    cambiar_estado(RESCUE_SPIN);
}

void MyRobot::vuelta_rescate()
{
    if (_girado < 0.1 && (_cmd_izq + _cmd_der) / 2.0 > 0.3) {
        parar();
        return;
    }
    if (_girado < 2.0 * M_PI) {
        _vel_izq = -SPIN_SPEED;
        _vel_der = SPIN_SPEED;
        return;
    }
    parar();
    _victimas_x[_victimas_encontradas] = _rescate_victima_x;
    _victimas_z[_victimas_encontradas] = _rescate_victima_z;
    _sitio_rescate_x[_victimas_encontradas] = _rescate_robot_x;
    _sitio_rescate_z[_victimas_encontradas] = _rescate_robot_z;
    _victimas_encontradas++;

    cout << "==============================================" << endl;
    cout << "  VICTIMA " << _victimas_encontradas << " ENCONTRADA EN " << fixed << setprecision(2)
         << getTime() / 60.0 << " MINUTOS" << endl;
    cout << "==============================================" << endl;

    if (_victimas_encontradas >= NUM_VICTIMS)
        iniciar_vuelta();
    else
        iniciar_escaneo();
}

//////////////////////////////////////////////
// MISIÓN
//////////////////////////////////////////////

void MyRobot::fijar_meta(double yaw_meta, double avance_meta)
{
    _yaw_meta = yaw_meta;
    _avance_meta = avance_meta;
    _ultimo_avance_choque = -100.0;
    cambiar_estado(ORIENT);
}

void MyRobot::meta_alcanzada()
{
    if (_fase == PHASE_GO) {
        cambiar_fase(PHASE_SEARCH);
        iniciar_escaneo();
    } else if (_fase == PHASE_SEARCH) {
        _volviendo_zona = false;
        iniciar_escaneo();
    } else if (_fase == PHASE_RETURN) {
        cambiar_fase(PHASE_DONE);
        cambiar_estado(FINISHED);
        double t = getTime();
        cout << "==============================================" << endl;
        cout << "  COMPLETADO EN " << fixed << setprecision(2)
             << t / 60.0 << " MINUTOS" << endl;
        cout << "==============================================" << endl;
    }
}

void MyRobot::ir_al_siguiente_punto()
{
    double px[NUM_SCAN_POINTS] = {-SCAN_POINT_X, 0.0, SCAN_POINT_X};

    for (int i = 0; i < NUM_SCAN_POINTS; i++)
        if (fabs(px[i] - _x) < 1.2)
            _punto_visitado[i] = true;

    int mejor = -1;
    for (int i = 0; i < NUM_SCAN_POINTS; i++)
        if (!_punto_visitado[i] && (mejor < 0 || fabs(px[i] - _x) < fabs(px[mejor] - _x)))
            mejor = i;

    if (mejor < 0) {
        for (int i = 0; i < NUM_SCAN_POINTS; i++)
            _punto_visitado[i] = false;
        mejor = (_x > 0) ? 0 : NUM_SCAN_POINTS - 1;
    }

    _volviendo_zona = false;
    if (px[mejor] > _x)
        fijar_meta(-M_PI / 2.0, px[mejor]);
    else
        fijar_meta(M_PI / 2.0, -px[mejor]);
}

void MyRobot::iniciar_vuelta()
{
    cambiar_fase(PHASE_RETURN);
    fijar_meta(0.0, -HOME_Z);

    _indice_miga = -1;
    double mejor = 1e9;
    for (int i = 0; i < (int)_migas_x.size(); i++) {
        double d = hypot(_migas_x[i] - _x, _migas_z[i] - _z);
        if (d < mejor) { mejor = d; _indice_miga = i; }
    }
    _usar_migas = (_indice_miga >= 0);
    if (_usar_migas)
        cambiar_estado(FOLLOW_PATH);
}

void MyRobot::guardar_miga()
{
    int n = _migas_x.size();
    if (n > 0 && hypot(_x - _migas_x[n - 1], _z - _migas_z[n - 1]) < CRUMB_SPACING)
        return;
    for (int i = 0; i < n - 3; i++) {
        if (hypot(_x - _migas_x[i], _z - _migas_z[i]) < CRUMB_LOOP_DIST) {
            _migas_x.resize(i + 1);
            _migas_z.resize(i + 1);
            break;
        }
    }
    _migas_x.push_back(_x);
    _migas_z.push_back(_z);
}

void MyRobot::desplazar_migas(double dx, double dz)
{
    for (int i = 0; i < (int)_migas_x.size(); i++) {
        _migas_x[i] += dx;
        _migas_z[i] += dz;
    }
    for (size_t i = 0; i < _cam_memoria.size(); i++) {
        _cam_memoria[i].x += dx;
        _cam_memoria[i].z += dz;
    }
}

void MyRobot::seguir_migas()
{
    if (avance() >= _avance_meta) {
        meta_alcanzada();
        return;
    }
    while (_indice_miga >= 0) {
        double d = hypot(_migas_x[_indice_miga] - _x, _migas_z[_indice_miga] - _z);
        bool siguiente_mas_cerca = (_indice_miga > 0) &&
            hypot(_migas_x[_indice_miga - 1] - _x, _migas_z[_indice_miga - 1] - _z) < d;
        if (d > CRUMB_REACHED_DIST && !siguiente_mas_cerca)
            break;
        _indice_miga--;
    }
    if ((_z < RETURN_DIRECT_Z && _z < _z_reintento_recto) || _indice_miga < 0) {
        _usar_migas = false;
        _recto = true;
        fijar_meta(0.0, -HOME_Z);
        return;
    }

    double tx = _migas_x[_indice_miga], tz = _migas_z[_indice_miga];
    double yaw_objetivo = atan2(-(tx - _x), -(tz - _z));
    double error = normalizar_angulo(yaw_objetivo - _yaw);

    int j = (_indice_miga >= 3) ? _indice_miga - 3 : 0;
    double yaw_camino = atan2(-(_migas_x[j] - _x), -(_migas_z[j] - _z));
    int lado_camino = (normalizar_angulo(yaw_camino - _yaw) > 0.0) ? 1 : -1;

    bool bloqueado = (distancia_frente() < FRONT_AVOID_DIST);
    bool pared_al_girar = fabs(error) > M_PI / 3.0 &&
        distancia_lado(error > 0.0 ? LEFT_SIDE : RIGHT_SIDE) < FOLLOW_DIST;
    if (bloqueado || pared_al_girar) {
        _yaw_meta = yaw_objetivo;
        _avance_meta = avance() + hypot(tx - _x, tz - _z);
        _ultimo_avance_choque = -100.0;
        iniciar_rodeo(pared_al_girar ? (error > 0.0 ? -1 : 1) : lado_camino);
        return;
    }
    if (fabs(error) > M_PI / 3.0) {
        girar_sobre_si(error);
        return;
    }
    double d = fmin(distancia_frente(), fmin(_dist_sensor[2], _dist_sensor[13]));
    bool recto = fabs(normalizar_angulo(yaw_camino - _yaw)) < PATH_STRAIGHT_TOL;
    double velocidad = (recto && !obstaculo_cerca()) ? velocidad_camara(CRUISE_SPEED, FAST_SPEED, error) : CRUISE_SPEED;
    pd_rumbo(error, (d < FRONT_SLOW_DIST) ? CRUISE_SPEED * MIN_SPEED_FACTOR : velocidad);
    double d_izq = fmin(_dist_sensor[2], _dist_sensor[3]);
    double d_der = fmin(_dist_sensor[13], _dist_sensor[12]);
    double repulsion = K_REPULSION * (d_izq - d_der);
    _vel_izq -= repulsion;
    _vel_der += repulsion;
}

void MyRobot::reanudar_navegacion()
{
    if (_fase == PHASE_RETURN) {
        _yaw_meta = 0.0;
        _avance_meta = -HOME_Z;
        if (_usar_migas) {
            cambiar_estado(FOLLOW_PATH);
            return;
        }
    }
    cambiar_estado(GO_TO_GOAL);
}

void MyRobot::cambiar_fase(Phase p)
{
    _fase = p;
}

//////////////////////////////////////////////
// VISIÓN
//////////////////////////////////////////////

DeteccionVictima MyRobot::detectar_victima()
{
    DeteccionVictima mejor;
    mejor.encontrada = false;
    mejor.pixeles = 0;

    const unsigned char *imagen = _camara->getImage();
    if (imagen == NULL)
        return mejor;

    int w = _camara->getWidth();
    int h = _camara->getHeight();
    double f = (w / 2.0) / tan(_camara->getFov() / 2.0);

    vector<int> columnas(w, 0);
    for (int x = 0; x < w; x++) {
        for (int y = 0; y < h; y += 2) {
            int r = Camera::imageGetRed(imagen, w, x, y);
            int g = Camera::imageGetGreen(imagen, w, x, y);
            int b = Camera::imageGetBlue(imagen, w, x, y);
            int mx = (r > b) ? r : b;
            if (g - mx > GREEN_MIN_DIFF && g > GREEN_MIN_RATIO * mx)
                columnas[x]++;
        }
    }

    int x = 0;
    while (x < w) {
        if (columnas[x] < MIN_COLUMN_PIXELS) { x++; continue; }

        int inicio = x, fin = x, hueco = 0, pixeles = 0;
        double suma_col = 0.0;
        while (x < w && hueco <= 2) {
            if (columnas[x] >= MIN_COLUMN_PIXELS) {
                fin = x;
                hueco = 0;
                pixeles += columnas[x];
                suma_col += x * columnas[x];
            } else {
                hueco++;
            }
            x++;
        }
        if (pixeles < MIN_BLOB_PIXELS)
            continue;

        DeteccionVictima d;
        d.encontrada = true;
        d.pixeles = pixeles;
        d.col_ini = inicio;
        d.col_fin = fin;
        d.angulo = atan((w / 2.0 - suma_col / pixeles) / f);
        double ancho_ang = atan((fin + 0.5 - w / 2.0) / f) - atan((inicio - 0.5 - w / 2.0) / f);
        d.distancia = VICTIM_RADIUS / sin(fmax(ancho_ang, 0.01) / 2.0);
        d.cortada = (inicio == 0 || fin == w - 1);
        d.mundo_x = _x - d.distancia * sin(_yaw + d.angulo);
        d.mundo_z = _z - d.distancia * cos(_yaw + d.angulo);

        bool rescatada = ya_rescatada(d);
        if (!rescatada && d.pixeles > mejor.pixeles)
            mejor = d;
    }
    return mejor;
}

bool MyRobot::ya_rescatada(const DeteccionVictima &d)
{
    for (int i = 0; i < _victimas_encontradas; i++) {
        if (hypot(d.mundo_x - _victimas_x[i], d.mundo_z - _victimas_z[i]) < SAME_VICTIM_DIST) {
            return true;
        }

        double dx = _victimas_x[i] - _x, dz = _victimas_z[i] - _z;
        double dist = hypot(dx, dz);
        double angulo = normalizar_angulo(atan2(-dx, -dz) - _yaw);
        double medio_ancho = asin(fmin(1.0, VICTIM_RADIUS / fmax(dist, VICTIM_RADIUS)));
        if (hypot(_x - _sitio_rescate_x[i], _z - _sitio_rescate_z[i]) < RESCUE_SPOT_DIST
            && d.distancia < SPOT_VICTIM_DIST && fabs(normalizar_angulo(angulo - d.angulo)) < SPOT_ANGLE) {
            return true;
        }
        if (fabs(normalizar_angulo(angulo - d.angulo)) < medio_ancho + 0.15 && dist < d.distancia + 1.0) {
            return true;
        }
    }
    return false;
}

bool MyRobot::es_suelo(int r, int g, int b)
{
    int mx = max(r, max(g, b)), mn = min(r, min(g, b));
    if (mx < 60)
        return true;
    if (mx - mn < 0.18 * mx + 8)
        return true;
    if (b < 0.6 * min(r, g) && abs(r - g) < 0.25 * max(r, g))
        return true;
    return false;
}

void MyRobot::obstaculos_camara()
{
    int w = _camara->getWidth();
    int h = _camara->getHeight();
    if ((int)_cam_profundidad.size() != w)
        _cam_profundidad.assign(w, CAM_MAX_DIST);
    _cam_libre = CAM_MAX_DIST;
    const unsigned char *imagen = _camara->getImage();
    if (imagen == NULL)
        return;

    double f = (w / 2.0) / tan(_camara->getFov() / 2.0);
    int fila_max = (int)(h / 2.0 + f * CAM_HEIGHT / CAM_MAX_DIST);
    double del_x = -sin(_yaw), del_z = -cos(_yaw);
    double izq_x = -cos(_yaw), izq_z = sin(_yaw);
    for (int x = 0; x < w; x++) {
        double profundidad = CAM_MAX_DIST;
        bool debajo = false;
        for (int y = h - 1; y >= fila_max; y--) {
            int r = Camera::imageGetRed(imagen, w, x, y);
            int g = Camera::imageGetGreen(imagen, w, x, y);
            int b = Camera::imageGetBlue(imagen, w, x, y);
            bool obstaculo = !es_suelo(r, g, b);
            if (obstaculo && debajo) {
                profundidad = CAM_HEIGHT * f / (y + 1.5 - h / 2.0);
                break;
            }
            debajo = obstaculo;
        }
        _cam_profundidad[x] = profundidad;
        if (x % 4 == 0 && profundidad < CAM_MAX_DIST && profundidad > CAM_HEIGHT * f / (h / 2.0 - 0.5) + 0.01) {
            double delante = profundidad + CAM_FORWARD;
            double lateral = profundidad * (w / 2.0 - x - 0.5) / f;
            PuntoCamara p;
            p.x = _x + delante * del_x + lateral * izq_x;
            p.z = _z + delante * del_z + lateral * izq_z;
            p.tiempo = getTime();
            _cam_memoria.push_back(p);
        }
        double lateral = profundidad * (w / 2.0 - x - 0.5) / f;
        if (profundidad < CAM_MAX_DIST && fabs(lateral) < CAM_HALF_WIDTH)
            _cam_libre = fmin(_cam_libre, profundidad + CAM_FORWARD);
    }

    while (!_cam_memoria.empty() && getTime() - _cam_memoria.front().tiempo > CAM_MEMORY_TIME)
        _cam_memoria.pop_front();
    for (size_t i = 0; i < _cam_memoria.size(); i++) {
        double dx = _cam_memoria[i].x - _x, dz = _cam_memoria[i].z - _z;
        double delante = dx * del_x + dz * del_z;
        double lateral = dx * izq_x + dz * izq_z;
        if (delante > 0.0 && fabs(lateral) < CAM_HALF_WIDTH)
            _cam_libre = fmin(_cam_libre, delante);
    }
}

void MyRobot::comprobar_camara()
{
    bool ir_frente = fmin(_dist_sensor[0], _dist_sensor[15]) < FRONT_SLOW_DIST;
    if (!_cam_confirmada && ir_frente && _cam_libre < CAM_SLOW_DIST + 0.2) {
        _cam_confirmada = true;
    }
    if (fmin(_dist_sensor[0], _dist_sensor[15]) < 0.38 && _cam_libre > 1.6)
        _cam_pasos_malos++;
    else
        _cam_pasos_malos = 0;
    if (_cam_pasos_malos >= CAM_BAD_STEPS) {
        _cam_ok = false;
        _cam_libre = 0.0;
    }
}

bool MyRobot::obstaculo_cerca()
{
    const int ids[] = {0, 1, 2, 3, 12, 13, 14, 15};
    for (int i = 0; i < 8; i++)
        if (_dist_sensor[ids[i]] < SENSOR_RANGE - 0.01)
            return true;
    return false;
}

double MyRobot::velocidad_camara(double lenta, double rapida, double error_rumbo)
{
    if (!_cam_ok || !_cam_confirmada)
        return lenta;
    double k = (_cam_libre - CAM_SLOW_DIST) / (CAM_FAST_DIST - CAM_SLOW_DIST);
    k = fmax(0.0, fmin(1.0, k));
    k *= fmax(0.0, 1.0 - fabs(error_rumbo) / CAM_ALIGN_ERROR);
    return lenta + k * (rapida - lenta);
}

//////////////////////////////////////////////
// SENSORES Y LOCALIZACIÓN
//////////////////////////////////////////////

void MyRobot::leer_sensores()
{
    const double *norte = _brujula->getValues();
    if (!std::isnan(norte[0]))
        _yaw = atan2(norte[2], norte[0]);

    for (int i = 0; i < NUM_SONARS; i++) {
        double d = bruto_a_metros(_sensor[i]->getValue());
        _dist_sensor[i] = _sensores_iniciados ? FILTER_ALPHA * d + (1.0 - FILTER_ALPHA) * _dist_sensor[i] : d;
    }
    _sensores_iniciados = true;
}

void MyRobot::iniciar_localizacion()
{
    const double *gps = _gps->getValues();
    if (std::isnan(gps[0]) || std::isnan(gps[2]))
        return;

    double lo, hi;
    celda_gps(gps[0], lo, hi);
    _x = (fmax(lo, -ARENA_X_LIMIT) + fmin(hi, ARENA_X_LIMIT)) / 2.0;
    celda_gps(gps[2], lo, hi);
    _z = (fmax(lo, -ARENA_Z_LIMIT) + fmin(hi, ARENA_Z_LIMIT)) / 2.0;
    _gps_ant_x = gps[0];
    _gps_ant_z = gps[2];

    _enc_izq_ant = _encoder_izq->getValue();
    _enc_der_ant = _encoder_der->getValue();
    _yaw_ant = _yaw;
    _localizacion_lista = true;
}

void MyRobot::actualizar_odometria()
{
    double enc_izq = _encoder_izq->getValue();
    double enc_der = _encoder_der->getValue();
    double ds = ((enc_izq - _enc_izq_ant) + (enc_der - _enc_der_ant)) / 2.0 * WHEEL_RADIUS;
    _enc_izq_ant = enc_izq;
    _enc_der_ant = enc_der;

    _x += ds * (-sin(_yaw));
    _z += ds * (-cos(_yaw));
    _distancia_recorrida += fabs(ds);
}

void MyRobot::celda_gps(double r, double &lo, double &hi)
{
    if (r > 0.5)       { lo = r - 1.5; hi = r + 1.5; }
    else if (r < -0.5) { lo = r - 4.5; hi = r - 1.5; }
    else               { lo = -4.5;    hi = 1.5; }
}

void MyRobot::corregir_con_gps()
{
    const double *gps = _gps->getValues();
    double lo, hi;

    if (fabs(gps[0] - _gps_ant_x) > 1.5) {
        celda_gps(fmax(gps[0], _gps_ant_x), lo, hi);
        if (!_x_corregida) {
            desplazar_migas(lo - _x, 0.0);
            _x_corregida = true;
        }
        _x = lo;
    }
    celda_gps(gps[0], lo, hi);
    _x = fmax(lo - 0.1, fmin(hi + 0.1, _x));

    if (fabs(gps[2] - _gps_ant_z) > 1.5) {
        celda_gps(fmax(gps[2], _gps_ant_z), lo, hi);
        if (!_z_corregida) {
            desplazar_migas(0.0, lo - _z);
            _z_corregida = true;
        }
        _z = lo;
    }
    celda_gps(gps[2], lo, hi);
    _z = fmax(lo - 0.1, fmin(hi + 0.1, _z));

    _gps_ant_x = gps[0];
    _gps_ant_z = gps[2];
}

double MyRobot::bruto_a_metros(double bruto)
{
    if (bruto >= 1024.0) return SENSOR_MIN_DIST;
    if (bruto <= 0.0)    return SENSOR_RANGE;
    return SENSOR_MIN_DIST + (1024.0 - bruto) / 1024.0 * (SENSOR_RANGE - SENSOR_MIN_DIST);
}

double MyRobot::distancia_frente()
{
    return fmin(fmin(_dist_sensor[0], _dist_sensor[15]), fmin(_dist_sensor[1], _dist_sensor[14]));
}

double MyRobot::distancia_lado(Side lado)
{
    int frente = (lado == RIGHT_SIDE) ? 12 : 3;
    int tras  = (lado == RIGHT_SIDE) ? 11 : 4;
    int diag  = (lado == RIGHT_SIDE) ? 13 : 2;

    double d = fmin(_dist_sensor[frente], _dist_sensor[tras]);
    if (_dist_sensor[diag] < SENSOR_RANGE - 0.005)
        d = fmin(d, _dist_sensor[diag] * sin(50.0 * M_PI / 180.0));
    return d;
}

double MyRobot::distancia_atras()
{
    return fmin(fmin(_dist_sensor[6], _dist_sensor[7]), fmin(_dist_sensor[8], _dist_sensor[9]));
}

//////////////////////////////////////////////
// NAVEGACIÓN BÁSICA
//////////////////////////////////////////////

double MyRobot::avance()
{
    return -sin(_yaw_meta) * _x - cos(_yaw_meta) * _z;
}

double MyRobot::error_rumbo_meta()
{
    return normalizar_angulo(_yaw_meta - _yaw);
}

void MyRobot::pd_rumbo(double error, double velocidad_base)
{
    double dt = _paso_tiempo / 1000.0;
    double derivada = _primer_paso_pd ? 0.0 : normalizar_angulo(error - _error_ant) / dt;
    _error_ant = error;
    _primer_paso_pd = false;

    double correccion = KP * error + KD * derivada;
    correccion = fmax(-velocidad_base, fmin(velocidad_base, correccion));
    _vel_izq = velocidad_base - correccion;
    _vel_der = velocidad_base + correccion;
}

void MyRobot::girar_sobre_si(double error)
{
    double velocidad = fmin(TURN_SPEED, fmax(0.5, 2.0 * fabs(error)));
    _vel_izq = (error > 0) ? -velocidad : velocidad;
    _vel_der = -_vel_izq;
}

void MyRobot::cambiar_estado(State s)
{
    if (s == GO_TO_GOAL || s == APPROACH_VICTIM || s == FOLLOW_BORDER)
        _primer_paso_pd = true;
    _estado = s;
}

void MyRobot::parar()
{
    _vel_izq = _vel_der = 0.0;
}

double MyRobot::rampa(double actual, double objetivo)
{
    bool frenando = (actual * objetivo < 0.0 || fabs(objetivo) < fabs(actual));
    double limite = frenando ? RAMP_DOWN : RAMP_UP;
    return actual + fmax(-limite, fmin(limite, objetivo - actual));
}

void MyRobot::aplicar_velocidades()
{
    _vel_izq = fmax(-MAX_SPEED, fmin(MAX_SPEED, _vel_izq));
    _vel_der = fmax(-MAX_SPEED, fmin(MAX_SPEED, _vel_der));
    _cmd_izq = rampa(_cmd_izq, _vel_izq);
    _cmd_der = rampa(_cmd_der, _vel_der);
    _motor_izq->setVelocity(_cmd_izq);
    _motor_der->setVelocity(_cmd_der);
}

//////////////////////////////////////////////
// UTILIDADES
//////////////////////////////////////////////

double MyRobot::normalizar_angulo(double a)
{
    while (a > M_PI)  a -= 2.0 * M_PI;
    while (a < -M_PI) a += 2.0 * M_PI;
    return a;
}
