/*
 * =====================================================================================
 *  ARCHIVO      : rover_config.h
 *  PROYECTO     : MobRobFPGA / ROB3D  (robot movil sobre FPGA DE0-Nano + Nios II + FreeRTOS)
 *  DESCRIPCION  : Archivo UNICO de configuracion del firmware.
 *
 *  Aqui se encuentran TODAS las constantes que un usuario normalmente necesita cambiar:
 *    - Dimensiones fisicas del robot (radio de rueda, separacion de orugas, encoders).
 *    - Periodos de las tareas de tiempo real.
 *    - Valores POR DEFECTO de todos los parametros de los controladores.
 *    - Habilitacion / deshabilitacion de sensores.
 *    - Formato y velocidad del registro de datos (telemetria).
 *
 *  IMPORTANTE:
 *    * Este archivo NO incluye ninguna cabecera de hardware (io.h, system.h, FreeRTOS...).
 *      Por eso puede compilarse tanto en el Nios II como en el simulador de PC (carpeta sim/).
 *    * Casi todos los valores marcados como "DEFAULT_" se copian al iniciar a la estructura
 *      g_params (ver rover_params.c) y luego se pueden modificar EN CALIENTE por radio (XBee)
 *      con el comando:   SET <nombre> <valor>
 *      Asi no hace falta recompilar para sintonizar un controlador.
 *    * Unidades del sistema internacional en todo el codigo de control:
 *        distancias [m], angulos [rad], tiempo [s], velocidad lineal [m/s], angular [rad/s].
 *      Las excepciones (mm, grados, ms) se indican explicitamente en el nombre (_MM, _DEG, _MS).
 *
 *  HISTORIAL    : 2.0 (2026) - Reestructuracion completa del firmware: 5 controladores de pose,
 *                 2 controladores de rueda, todos los sensores, registro de datos y simulador.
 *                 Basado en la version 1.3 de Andres David Suarez Gomez (UPTC - GIRA).
 * =====================================================================================
 */
#ifndef ROVER_CONFIG_H_
#define ROVER_CONFIG_H_

/* ------------------------------------------------------------------------------------
 * 1. IDENTIFICACION
 * ------------------------------------------------------------------------------------ */
#define ROVER_FW_VERSION            "2.0.0"     /* version del firmware (se envia en $BOOT)   */
#define ROVER_ROBOT_ID              1           /* identificador del robot (campo "from")     */
#define ROVER_BASE_STATION_ID       0           /* identificador del PC/estacion base ("to")  */

/* ------------------------------------------------------------------------------------
 * 2. GEOMETRIA DEL ROBOT  (valores por defecto, modificables con SET)
 * ------------------------------------------------------------------------------------
 * El robot es de traccion diferencial tipo oruga (skid-steer): dos lados (izquierdo y
 * derecho) que giran de forma independiente. Cada lado tiene dos motores y dos encoders.
 *
 *  - DEFAULT_WHEEL_RADIUS_M : radio de la rueda motriz que mueve la oruga [m]
 *                             (original: R_WHEEL_ONLY = 30 mm).
 *  - DEFAULT_TICKS_PER_REV  : pulsos de encoder por vuelta de rueda, YA multiplicados x4
 *                             por el IP de cuadratura (original: N = 343).
 *  - TRACK_WIDTH_PHYSICAL_M : separacion fisica entre las dos orugas [m] (original 190 mm).
 *  - DEFAULT_TRACK_EFFECTIVE_M : separacion EFECTIVA usada por la odometria y la cinematica.
 *        En un robot con orugas las cadenas patinan lateralmente al girar, por lo que el robot
 *        gira MENOS de lo que predice la separacion fisica. El codigo original corregia esto
 *        con   theta = 0.5107 * theta_calculado  ->  equivale a usar una separacion efectiva
 *        L_ef = 0.190 / 0.5107 = 0.372 m.  Ver el manual, seccion "Calibracion", para medirla.
 */
#define DEFAULT_WHEEL_RADIUS_M      0.030f
#define DEFAULT_TICKS_PER_REV       343.0f
#define TRACK_WIDTH_PHYSICAL_M      0.190f
#define DEFAULT_TRACK_EFFECTIVE_M   0.372f

/* ------------------------------------------------------------------------------------
 * 3. ENCODERS (IP QUADRATURE_ENCODER_IP en la FPGA)
 * ------------------------------------------------------------------------------------
 * El IP entrega un registro de 32 bits con cuatro contadores de 8 bits con signo:
 *      bits [31:24] = L1   bits [23:16] = L2   bits [15:8] = R1   bits [7:0] = R2
 * Esta configurado en modo "reset on read": cada lectura devuelve los pulsos acumulados
 * desde la lectura anterior y pone los contadores a cero.
 *
 * ENCODER_SIGN_xx : signo de cada encoder para que "avanzar" sea positivo. En el codigo
 *                   original el lado izquierdo estaba invertido (delta_left = -l2).
 * ENCODER_SOURCE_LEFT/RIGHT : que encoder(es) usar para cada lado:
 *        ENC_SRC_1   -> solo el encoder 1 de ese lado
 *        ENC_SRC_2   -> solo el encoder 2 (comportamiento del codigo original)
 *        ENC_SRC_AVG -> promedio de los dos (recomendado si ambos funcionan bien)
 * ENCODER_DOUBLE_READ : 0 = una lectura por periodo (comportamiento original, probado).
 *        1 = dos lecturas seguidas sumadas. Elimina el retardo de un periodo que introduce
 *        el registro de salida del IP. Activar SOLO despues de verificarlo (ver manual).
 */
#define ENC_SRC_1                   1
#define ENC_SRC_2                   2
#define ENC_SRC_AVG                 3

#define ENCODER_SIGN_L1             (-1)
#define ENCODER_SIGN_L2             (-1)
#define ENCODER_SIGN_R1             (+1)
#define ENCODER_SIGN_R2             (+1)
#define ENCODER_SOURCE_LEFT         ENC_SRC_2
#define ENCODER_SOURCE_RIGHT        ENC_SRC_2
#define ENCODER_DOUBLE_READ         0

/* ------------------------------------------------------------------------------------
 * 4. MOTORES (puente H + PWM)
 * ------------------------------------------------------------------------------------
 * PIO "MOTORES" (6 bits):  bits[1:0] -> lado DERECHO,  bits[3:2] -> lado IZQUIERDO,
 *                          bits[5:4] -> se mantienen en '1' (habilitacion / standby,
 *                          igual que en los codigos originales 0x35, 0x36, 0x39, 0x3A).
 *   Por cada lado:  01 = adelante,  10 = atras,  00 = freno/libre.
 * PIO "PWM1" (8 bits) -> ciclo util lado DERECHO;  PIO "PWM2" (8 bits) -> lado IZQUIERDO.
 *   0 = 0 %   ...   255 = 99.6 %   (frecuencia PWM = 25 kHz, ver PWM.vhd)
 *
 * MOTOR_INVERT_LEFT/RIGHT : poner en 1 si un lado avanza al reves de lo esperado.
 */
#define MOTOR_DIR_FORWARD           0x1u
#define MOTOR_DIR_BACKWARD          0x2u
#define MOTOR_DIR_STOP              0x0u
#define MOTOR_ENABLE_BITS           0x30u       /* bits [5:4] = 11                           */
#define MOTOR_RIGHT_SHIFT           0           /* bits [1:0]                                */
#define MOTOR_LEFT_SHIFT            2           /* bits [3:2]                                */
#define MOTOR_INVERT_LEFT           0
#define MOTOR_INVERT_RIGHT          0
#define PWM_MAX                     255         /* resolucion del PWM (8 bits)               */

/* ------------------------------------------------------------------------------------
 * 5. TAREAS DE TIEMPO REAL (FreeRTOS)  -  periodos en milisegundos
 * ------------------------------------------------------------------------------------
 * CONTROL_PERIOD_MS : lazo de control (odometria + controlador + motores + registro).
 *                     50 ms = 20 Hz. Con 8 bits por contador el IP desborda a 127 pulsos
 *                     por periodo -> velocidad maxima medible = 127*(2*pi*R/N)/0.05 = 1.4 m/s.
 */
#define CONTROL_PERIOD_MS           50
#define SENSING_PERIOD_MS           10
#define SUPERVISOR_PERIOD_MS        20
#define COMM_PERIOD_MS              2

/* ------------------------------------------------------------------------------------
 * 6. SENSORES
 * ------------------------------------------------------------------------------------ */
/* 6.1 Ultrasonidos (8 sensores MaxBotix por UART 9600 8N1, trama "Rxxxx<CR>") */
#define ROVER_ENABLE_ULTRASONIC     1
#define ULTRASONIC_COUNT            8
#define ULTRASONIC_RAW_TO_MM        1.0f    /* HRLV-MaxSonar: mm (1.0). XL: cm (10.0). LV: pulgadas (25.4) */
#define ULTRASONIC_MAX_MM           5000    /* lectura >= este valor se interpreta como "sin objeto"      */
#define ULTRASONIC_TIMEOUT_MS       500     /* lectura mas vieja que esto se considera invalida           */
#define ULTRASONIC_SEQUENTIAL       0       /* 1 = disparo por grupos para evitar interferencia (ver manual) */
#define ULTRASONIC_SLOT_MS          100     /* duracion de cada grupo en modo secuencial                  */
/* Angulo de montaje de cada sensor respecto al frente del robot [grados] (solo documentacion
 * y telemetria; AJUSTAR a la disposicion real). Sentido antihorario positivo. */
#define ULTRASONIC_MOUNT_DEG        { 0, 45, 90, 135, 180, -135, -90, -45 }

/* 6.2 Acelerometro ADXL345 (en la placa DE0-Nano, core SPI de Altera University Program) */
#define ROVER_ENABLE_ACCEL          1
#define ACCEL_MG_PER_LSB            3.9f    /* resolucion completa (FULL_RES): 3.9 mg por LSB           */
#define ACCEL_LPF_ALPHA             0.3f    /* filtro paso bajo: 0 = no actualiza, 1 = sin filtro       */
#define ACCEL_PERIOD_MS             20

/* 6.3 ADC de la DE0-Nano (ADC128S022, 8 canales, 12 bits, 0 - 3.3 V) */
#define ROVER_ENABLE_ADC            1
#define ADC_CHANNELS                8
#define ADC_VREF_V                  3.3f
#define ADC_FULL_SCALE              4095.0f
#define ADC_PERIOD_MS               50
#define ADC_CH_BATTERY              0       /* canal con el divisor de la bateria                       */
#define ADC_CH_CURRENT_LEFT         1       /* canal del sensor de corriente lado izquierdo             */
#define ADC_CH_CURRENT_RIGHT        2       /* canal del sensor de corriente lado derecho               */
#define ADC_VBAT_DIVIDER            4.0f    /* Vbat = Vadc * divisor   (ej: 30k / 10k -> 4.0)           */
#define ADC_CURRENT_OFFSET_V        1.65f   /* tension de salida del sensor con 0 A                     */
#define ADC_CURRENT_V_PER_A         0.185f  /* sensibilidad del sensor de corriente [V/A] (ACS712-5A)   */

/* 6.4 GPS (UART 9600, NMEA 0183: GGA y RMC).
 * ATENCION: en ROB3D.v la senal gps_RXD NO esta conectada a ningun pin. El software queda
 * listo; para usarlo hay que asignar un pin GPIO libre a gps_RXD y recompilar la FPGA. */
#define ROVER_ENABLE_GPS            1

/* ------------------------------------------------------------------------------------
 * 7. COMUNICACION (XBee, UART 115200 8N1)
 * ------------------------------------------------------------------------------------
 * COMM_LINE_TERMINATOR : fin de linea de cada mensaje enviado. "\r\n" es el estandar que
 *        entiende cualquier terminal (PuTTY, RealTerm, Python...). El protocolo original
 *        usaba "\0\r"; si se necesita compatibilidad con una herramienta antigua, cambiarlo.
 * Las lineas RECIBIDAS se aceptan terminadas en '\r', '\n' o "\0\r".
 */
#define COMM_LINE_TERMINATOR        "\r\n"
#define COMM_LINE_MAX               300     /* longitud maxima de una linea (bytes)                   */
#define COMM_TX_QUEUE_LEN           48      /* lineas en cola de transmision                          */
#define COMM_RX_LINE_MAX            128     /* longitud maxima de un comando recibido                 */
#define COMM_RX_QUEUE_LEN           8
#define COMM_MIRROR_TO_STDOUT       0       /* 1 = copiar tambien a la JTAG-UART (solo modo Debug)    */

/* ------------------------------------------------------------------------------------
 * 8. REGISTRO DE DATOS
 * ------------------------------------------------------------------------------------
 * LOG_RAM_SAMPLES : muestras del lazo de control guardadas en la SDRAM del robot durante
 *                   cada experimento (a 20 Hz, 6000 muestras = 5 minutos). Se descargan con
 *                   el comando DUMP aunque se hayan perdido paquetes por radio.
 */
#define LOG_RAM_SAMPLES             6000
#define DEFAULT_TEL_DIV             2       /* enviar $TEL cada N periodos de control (2 -> 10 Hz)   */
#define DEFAULT_SEN_DIV             10      /* enviar $SEN cada N periodos del supervisor (10 -> 5 Hz)*/
#define DEFAULT_TEL_FORMAT          0       /* 0 = CSV ($TEL), 1 = JSON heredado del codigo original */

/* ------------------------------------------------------------------------------------
 * 9. LIMITES DE MOVIMIENTO (comunes a TODOS los controladores, para comparar en igualdad)
 * ------------------------------------------------------------------------------------ */
#define DEFAULT_V_MAX               0.25f   /* velocidad lineal maxima [m/s]                         */
#define DEFAULT_W_MAX               1.20f   /* velocidad angular maxima [rad/s]                      */
#define DEFAULT_ACC_V               0.50f   /* aceleracion lineal maxima [m/s^2]                     */
#define DEFAULT_ACC_W               4.00f   /* aceleracion angular maxima [rad/s^2]                  */

/* ------------------------------------------------------------------------------------
 * 10. OBJETIVOS Y EXPERIMENTOS
 * ------------------------------------------------------------------------------------ */
#define DEFAULT_GOAL_X              1.0f    /* objetivo por defecto (igual al original 1000,1000,pi/2) */
#define DEFAULT_GOAL_Y              1.0f
#define DEFAULT_GOAL_TH_DEG         90.0f
#define DEFAULT_GOAL_RADIUS         0.04f   /* radio de llegada al objetivo final [m]                 */
#define DEFAULT_WP_RADIUS           0.10f   /* radio de paso por puntos intermedios [m]               */
#define DEFAULT_ANGLE_TOL           0.06f   /* tolerancia de orientacion final [rad] (~3.4 grados)    */
#define DEFAULT_FINAL_KP            1.5f    /* ganancia P de la etapa comun de orientacion final      */
#define DEFAULT_FINAL_WMIN          0.60f   /* velocidad angular minima en orientacion final [rad/s]  */
#define DEFAULT_SQUARE_SIDE         1.0f    /* lado del cuadrado de la mision SQUARE [m]              */
#define DEFAULT_EXP_TIMEOUT_S       90.0f   /* tiempo maximo de un experimento [s]                    */
#define MISSION_MAX_WAYPOINTS       16

/* ------------------------------------------------------------------------------------
 * 11. CONTROLADOR 0 : PID de orientacion (go-to-goal)
 * ------------------------------------------------------------------------------------ */
#define DEFAULT_PID_KP              2.0f
#define DEFAULT_PID_KI              0.10f
#define DEFAULT_PID_KD              0.10f
#define DEFAULT_PID_TAU             0.10f   /* constante del filtro del derivativo [s]               */
#define DEFAULT_PID_KV              0.60f   /* v = kv * distancia (saturado a v_max) [1/s]            */
#define DEFAULT_PID_TURN            0.80f   /* si |alfa| > este valor gira en el sitio [rad]          */

/* 12. CONTROLADOR 1 : Lyapunov (Aicardi, Casalino, Bicchi y Balestrino, 1995) */
#define DEFAULT_LY_GAMMA            0.60f
#define DEFAULT_LY_K                1.80f
#define DEFAULT_LY_H                1.50f

/* 13. CONTROLADOR 2 : coordenadas polares lineal (Astolfi / Siegwart) */
#define DEFAULT_PO_KRHO             0.50f
#define DEFAULT_PO_KALPHA           1.60f
#define DEFAULT_PO_KBETA            (-0.50f)
#define DEFAULT_PO_REVERSE          1.0f    /* 1 = permite marcha atras si el objetivo queda detras  */

/* 14. CONTROLADOR 3 : modos deslizantes (SMC) con capa limite */
#define DEFAULT_SMC_ETA_W           0.60f   /* ganancia de conmutacion angular [rad/s]                */
#define DEFAULT_SMC_K_W             1.20f   /* ganancia proporcional angular [1/s]                    */
#define DEFAULT_SMC_PHI_W           0.15f   /* espesor de la capa limite angular [rad]                */
#define DEFAULT_SMC_ETA_V           0.08f   /* ganancia de conmutacion lineal [m/s]                   */
#define DEFAULT_SMC_K_V             0.50f   /* ganancia proporcional lineal [1/s]                     */
#define DEFAULT_SMC_PHI_V           0.05f   /* espesor de la capa limite lineal [m]                   */
#define DEFAULT_SMC_RHO_MIN         0.10f   /* distancia minima usada en el termino equivalente [m]   */

/* 15. CONTROLADOR 4 : logica difusa (Takagi-Sugeno de orden cero, 15 reglas) */
#define DEFAULT_FZ_RHO_MID          0.30f   /* centro del conjunto "distancia media" [m]              */
#define DEFAULT_FZ_RHO_FAR          0.80f   /* inicio del conjunto "distancia lejana" [m]             */
#define DEFAULT_FZ_ALPHA_S          0.52f   /* centro de "angulo pequeno" (30 grados) [rad]           */
#define DEFAULT_FZ_ALPHA_B          1.57f   /* inicio de "angulo grande" (90 grados) [rad]            */

/* ------------------------------------------------------------------------------------
 * 16. CONTROL DE BAJO NIVEL DE LAS RUEDAS (velocidad de cada lado)
 * ------------------------------------------------------------------------------------
 * Pre-alimentacion (feedforward) obtenida de las curvas experimentales del codigo original:
 *      PWM ~= 35 + 375 * v[m/s]     (tramo 0.18 - 0.35 m/s)   y  zona muerta ~0.14 m/s.
 * Recalibrar con el modo IDENT (ver manual).
 */
#define DEFAULT_WH_KP               250.0f  /* PWM por (m/s) de error                                 */
#define DEFAULT_WH_KI               800.0f  /* PWM por (m/s * s) de error                             */
#define DEFAULT_WH_FF_GAIN          375.0f  /* PWM por (m/s)                                          */
#define DEFAULT_WH_FF_OFFSET        35.0f   /* PWM minimo para vencer la friccion                     */
#define DEFAULT_WH_VMAX             0.40f   /* velocidad maxima de cada oruga [m/s]                   */
#define DEFAULT_WH_VMIN             0.010f  /* por debajo de esto la referencia se trata como cero    */
#define DEFAULT_WH_LPF              0.60f   /* filtro de la velocidad medida (1 = sin filtro)         */
#define DEFAULT_WH_SLEW             60.0f   /* cambio maximo de PWM por periodo de control            */
#define DEFAULT_WH_TREF             0.20f   /* constante del modelo de referencia del PI [s]          */

/* ------------------------------------------------------------------------------------
 * 17. SEGURIDAD
 * ------------------------------------------------------------------------------------ */
#define DEFAULT_SAFE_ON             1.0f    /* 1 = detener avance si hay obstaculo cerca              */
#define DEFAULT_SAFE_MM             200.0f  /* distancia de parada [mm]                               */
#define DEFAULT_SAFE_FRONT_MASK     1.0f    /* bits de los sensores frontales (bit0 = sensor 1)       */
#define DEFAULT_SAFE_REAR_MASK      16.0f   /* bits de los sensores traseros  (bit4 = sensor 5)       */
#define DEFAULT_BUMP_G              0.80f   /* aceleracion horizontal que se registra como choque [g] */
#define DEFAULT_MANUAL_TIMEOUT_MS   500.0f  /* modo MANUAL: parar si no llegan comandos VW            */

/* 18. BATERIA Y CORRIENTE (desactivado por defecto: requiere cableado en el ADC) */
#define DEFAULT_VBAT_MON            0.0f
#define DEFAULT_VBAT_LOW            6.6f    /* [V] para bateria 2S LiPo                                */
#define DEFAULT_CUR_MON             0.0f

/* 19. MODOS DE PRUEBA */
#define DEFAULT_ID_STEP_S           1.5f    /* IDENT: duracion de cada escalon de PWM [s]             */
#define DEFAULT_ID_PWM_MAX          240.0f  /* IDENT: PWM del ultimo escalon                          */
#define IDENT_STEPS                 12      /* IDENT: escalones (alternando sentido, numero par)      */
#define DEFAULT_WT_STEP_S           2.0f    /* WHEEL: duracion de cada escalon de velocidad [s]       */
#define DEFAULT_WT_VMAX             0.30f   /* WHEEL: velocidad del ultimo escalon [m/s]              */
#define WHEELTEST_STEPS             6       /* WHEEL: escalones (alternando sentido, numero par)      */

#endif /* ROVER_CONFIG_H_ */
