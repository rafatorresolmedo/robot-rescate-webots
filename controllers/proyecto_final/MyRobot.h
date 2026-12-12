#ifndef MY_ROBOT_H_
#define MY_ROBOT_H_

/**
 * @file    MyRobot.h
 * @brief   Controlador de rescate para el Pioneer II (Trabajo Final de Robótica, UC3M).
 */

#include <iostream>
#include <cmath>
#include <vector>
#include <string>
#include <iomanip>
#include <cstdlib>
#include <algorithm>
#include <deque>
#include <webots/Robot.hpp>
#include <webots/Motor.hpp>
#include <webots/PositionSensor.hpp>
#include <webots/DistanceSensor.hpp>
#include <webots/Compass.hpp>
#include <webots/GPS.hpp>
#include <webots/Camera.hpp>

using namespace std;
using namespace webots;

// ---------------- Robot ----------------
#define NUM_SONARS          16
#define WHEEL_RADIUS        0.0825

// ---------------- Velocidades [rad/s] ----------------
#define MAX_SPEED           10.0
#define CRUISE_SPEED        5.0
#define FOLLOW_SPEED        3.0
#define TURN_SPEED          3.0
#define SCAN_SPEED          3.0
#define SPIN_SPEED          6.0
#define APPROACH_SPEED      4.0
#define APPROACH_SLOW_SPEED 2.0
#define MIN_SPEED_FACTOR    0.30
#define RAMP_UP             0.4
#define RAMP_DOWN           1.0

// ---------------- Control PD de orientación ----------------
#define KP                  4.0
#define KD                  0.3
#define ORIENT_TOL          (5.0 * M_PI / 180.0)

// ---------------- Algoritmo Bug ----------------
#define LEAVE_HEADING_TOL   (20.0 * M_PI / 180.0)
#define LEAVE_MARGIN        0.1
#define MIN_FOLLOW_DIST     0.5
#define RELAX_AFTER_DIST    4.0
#define RELAX_RATE          0.5
#define REVERSE_WALL_DIST   0.9
#define REVERSE_HEADING     (115.0 * M_PI / 180.0)
#define SAME_SIDE_WINDOW    0.8

// ---------------- Mapa y misión ----------------
#define SEARCH_Z            8.4
#define HOME_Z              (-8.5)
#define RETURN_DIRECT_Z     (-6.0)
#define DIRECT_RETRY_DZ     0.7
#define SEARCH_ZONE_MIN_Z   7.0
#define NUM_VICTIMS         2
#define ARENA_HALF_WIDTH    4.9
#define ARENA_X_LIMIT       4.65
#define ARENA_Z_LIMIT       9.65
#define NUM_SCAN_POINTS     3
#define SCAN_POINT_X        3.0

// ---------------- Migas de pan (vuelta) ----------------
#define CRUMB_SPACING       0.5
#define CRUMB_LOOP_DIST     0.6
#define CRUMB_REACHED_DIST  0.35

// ---------------- Sensores de distancia ----------------
#define SENSOR_MIN_DIST     0.2
#define SENSOR_RANGE        0.4
#define FILTER_ALPHA        0.6
#define FRONT_SLOW_DIST     0.39
#define FRONT_AVOID_DIST    0.35
#define FRONT_BLOCKED_DIST  0.36
#define FOLLOW_DIST         0.28
#define K_FOLLOW            9.0
#define K_ANGLE_FOLLOW      2.0
#define LATERAL_SENSOR_GAP  0.231
#define MAX_FOLLOW_TURN     2.0
#define LOST_BORDER_TURN    1.6
#define K_REPULSION         15.0

// ---------------- Escape ----------------
#define TOO_CLOSE_DIST      0.215
#define REAR_CLEAR_DIST     0.30
#define ESCAPE_BACK_TIME    0.6
#define ESCAPE_TURN_TIME    0.6

// ---------------- Visión ----------------
#define VICTIM_RADIUS       0.3
#define GREEN_MIN_DIFF      25
#define GREEN_MIN_RATIO     1.25
#define MIN_COLUMN_PIXELS   2
#define MIN_BLOB_PIXELS     12
#define RESCUE_DIST         0.75
#define RESCUE_EST_DIST     0.6
#define RESCUE_SPOT_DIST    0.3
#define SPOT_VICTIM_DIST    1.4
#define SPOT_ANGLE          1.0
#define SAME_VICTIM_DIST    0.6
#define LOST_VICTIM_TIME    1.0
#define MAX_APPROACH_TRIES  3

// ---------------- Cámara frontal como sensor de distancia ----------------
#define CAM_HEIGHT          0.255
#define CAM_FORWARD         0.155
#define CAM_MAX_DIST        4.0
#define CAM_HALF_WIDTH      0.32
#define CAM_SLOW_DIST       1.1
#define CAM_FAST_DIST       2.0
#define CAM_ALIGN_ERROR     0.25
#define CAM_MEMORY_TIME     2.0
#define PATH_STRAIGHT_TOL   0.4
#define CAM_BAD_STEPS       3
#define FAST_SPEED          9.0
#define FOLLOW_FAST_SPEED   5.0

enum Phase { PHASE_GO, PHASE_SEARCH, PHASE_RETURN, PHASE_DONE };

enum State {
    ORIENT,
    GO_TO_GOAL,
    FOLLOW_BORDER,
    ESCAPE,
    SCAN,
    APPROACH_VICTIM,
    RESCUE_SPIN,
    FOLLOW_PATH,
    FINISHED
};

enum Side { LEFT_SIDE, RIGHT_SIDE };

struct PuntoCamara {
    double x, z, tiempo;
};

struct DeteccionVictima {
    bool encontrada;
    int pixeles;
    int col_ini, col_fin;
    double angulo;
    double distancia;
    bool cortada;
    double mundo_x, mundo_z;
};

class MyRobot : public Robot {
public:
    MyRobot();
    ~MyRobot();
    void run();

private:
    int _paso_tiempo;

    // Dispositivos
    Motor *_motor_izq, *_motor_der;
    PositionSensor *_encoder_izq, *_encoder_der;
    DistanceSensor *_sensor[NUM_SONARS];
    Compass *_brujula;
    GPS *_gps;
    Camera *_camara;

    // Estado
    Phase _fase;
    State _estado;
    double _vel_izq, _vel_der;
    double _cmd_izq, _cmd_der;

    // Localización
    double _x, _z, _yaw, _yaw_ant;
    double _enc_izq_ant, _enc_der_ant;
    double _gps_ant_x, _gps_ant_z;
    double _distancia_recorrida;
    bool _localizacion_lista;

    // Meta
    double _yaw_meta, _avance_meta;

    // PD
    double _error_ant;
    bool _primer_paso_pd;

    // Sensores de distancia
    double _dist_sensor[NUM_SONARS];
    bool _sensores_iniciados;

    // Bug
    Side _lado_rodeo, _ultimo_lado;
    double _avance_choque, _ultimo_avance_choque;
    double _dist_inicio_rodeo;
    bool _invertido;

    // Escape
    double _inicio_escape;
    State _estado_antes_escape;

    // Víctimas
    DeteccionVictima _victima;
    double _victima_vista;
    double _girado;
    double _rescate_victima_x, _rescate_victima_z, _rescate_robot_x, _rescate_robot_z;
    double _sitio_rescate_x[NUM_VICTIMS], _sitio_rescate_z[NUM_VICTIMS];
    int _victimas_encontradas;
    double _victimas_x[NUM_VICTIMS], _victimas_z[NUM_VICTIMS];
    bool _punto_visitado[NUM_SCAN_POINTS];
    int _fallos_aprox;

    // Migas de pan
    vector<double> _migas_x, _migas_z;
    int _indice_miga;
    bool _recto;
    double _z_reintento_recto;
    bool _volviendo_zona;
    bool _usar_migas;
    bool _x_corregida, _z_corregida;


    // Cámara frontal
    vector<double> _cam_profundidad;
    double _cam_libre;
    bool _cam_ok;
    bool _cam_confirmada;
    int _cam_pasos_malos;
    deque<PuntoCamara> _cam_memoria;

    // Sensores y localización
    void leer_sensores();
    void iniciar_localizacion();
    void actualizar_odometria();
    void corregir_con_gps();
    void celda_gps(double lectura, double &lo, double &hi);
    double bruto_a_metros(double bruto);
    double distancia_frente();
    double distancia_lado(Side lado);
    double distancia_atras();

    // Visión
    DeteccionVictima detectar_victima();
    bool ya_rescatada(const DeteccionVictima &d);
    void obstaculos_camara();
    static bool es_suelo(int r, int g, int b);
    double velocidad_camara(double lenta, double rapida, double error_rumbo);
    bool obstaculo_cerca();
    void comprobar_camara();

    // Comportamientos
    void ir_a_meta();
    void iniciar_rodeo(int lado_forzado = 0);
    void seguir_borde();
    void iniciar_escape();
    void escapar();
    void iniciar_escaneo();
    void escanear();
    void acercarse_victima();
    void iniciar_rescate();
    void vuelta_rescate();

    // Misión
    void fijar_meta(double yaw_meta, double avance_meta);
    void meta_alcanzada();
    void ir_al_siguiente_punto();
    void iniciar_vuelta();
    void guardar_miga();
    void desplazar_migas(double dx, double dz);
    void seguir_migas();
    void reanudar_navegacion();
    void cambiar_fase(Phase p);

    // Navegación
    double avance();
    double error_rumbo_meta();
    void pd_rumbo(double error, double velocidad_base);
    void girar_sobre_si(double error);
    void cambiar_estado(State s);
    void parar();
    void aplicar_velocidades();
    static double rampa(double actual, double objetivo);

    // Utilidades
    static double normalizar_angulo(double a);
};

#endif