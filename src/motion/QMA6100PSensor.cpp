#include "QMA6100PSensor.h"
#include <math.h>

#if !defined(ARCH_STM32WL) && !MESHTASTIC_EXCLUDE_I2C && defined(HAS_QMA6100P)

// Flag when an interrupt has been detected
volatile static bool QMA6100P_IRQ = false;

#ifdef ENABLE_MONITOR_ASSIST
// Variables de estado para enlazar los eventos de hardware
static bool fall_detected = false;
static bool userImmobile = false;
static uint32_t last_impact_time = 0;
static uint32_t first_impact_time = 0;
#endif

// Interrupt service routine
void QMA6100PSetInterrupt()
{
    QMA6100P_IRQ = true;
}

// === CONFIGURACIÓN DE SENSIBILIDAD PARA EL USUARIO FINAL ===
// En modo ±32G (el usado por defecto), cada unidad Hexadecimal equivale a ~0.0625 G.
//
// Tabla de valores para la sensibilidad de la IMU:
// 0x01 = 0.0625 G (Extremadamente hipersensible)
// 0x02 = 0.125 G (Extremadamente hipersensible)
// 0x04 = 0.25 G (Extremadamente sensible, detecta una caída desde 1mt de altura)
// 0x08 = 0.5 G (Hipersensible)
// 0x0C = 0.75 G (Sensible, pero sigue sin detectar una caida desde 1mt de altura)
// 0x10 = 1.0 G (Sensible)
// 0x18 = 1.5 G (Medio)
// 0x20 = 2.0 G (Impacto medio-fuerte)
// 0x28 = 2.5 G (Caída notable)
// 0x30 = 3.0 G (Caída muy dura)
// 0x40 = 4.0 G (Golpe extremo)
//
// Ajusta estos umbrales a tu gusto:
#define UMBRAL_CAIDA_GRAVE           0x04 // 0.25G (HIPERSENSIBLE) -> Fuerza necesaria para que el sistema considere que te has caído
#define UMBRAL_MOVIMIENTO_POST_CAIDA 0x02 // 0.125G -> Fuerza necesaria para considerar que te estás moviendo por el suelo

// Ajustes de tiempos (en milisegundos):
#define TIMEOUT_INMOVILIDAD_MS  10000 // Si estás quieto 10s tras la caída, salta la emergencia
#define TIMEOUT_RECUPERACION_MS 40000 // Si te pasas 40s seguidos moviéndote, asumimos que estás bien

#ifdef ENABLE_MONITOR_ASSIST
void QMA6100PSensor::resetFallState() {
    LOG_INFO("QMA6100P: Resetting state...");
    fall_detected = false;
    userImmobile = false;
    last_impact_time = 0;
    first_impact_time = 0;

    // Restaurar umbral y duración nominales y resetear el motor hardware ANY_MOT
    QMA6100PSingleton *sensor = QMA6100PSingleton::GetInstance();
    if (sensor) {
        sensor->writeRegisterByte(SFE_QMA6100P_MOT_CONF2, UMBRAL_CAIDA_GRAVE);
        sensor->writeRegisterByte(SFE_QMA6100P_MOT_CONF0, 0x03);

        // Pulso selectivo sobre ANY_MOT_RST_N (Bit 0 de 0x30): 0 -> reset, 1 -> operación normal
        sensor->writeRegisterByte(SFE_QMA6100P_REG_30, 0x3E);
        sensor->writeRegisterByte(SFE_QMA6100P_REG_30, 0x3F);

        // Limpieza de seguridad (flush): libera posibles interrupciones latcheadas en INT_ST0
        uint8_t dummy = 0;
        sensor->readRegisterRegion(SFE_QMA6100P_INT_ST0, &dummy, 1);
    }
    QMA6100P_IRQ = false;
}
#endif

// ===========================================================

QMA6100PSensor::QMA6100PSensor(ScanI2C::FoundDevice foundDevice) : MotionSensor::MotionSensor(foundDevice) {}

bool QMA6100PSensor::init()
{
    // Initialise the sensor
    sensor = QMA6100PSingleton::GetInstance();
    if (!sensor->init(device))
        return false;

#ifdef ENABLE_MONITOR_ASSIST
    // Enable fall detection
    return sensor->setFallDetection();
#else
    // Enable simple Wake on Motion
    return sensor->setWakeOnMotion();
#endif // ENABLE_MONITOR_ASSIST
}

#ifdef QMA_6100P_INT_PIN

int32_t QMA6100PSensor::runOnce()
{
#ifdef ENABLE_MONITOR_ASSIST
    // SPY DIAGNOSTICO - NO BORRAR HASTA QUE FUNCIONE
    // static uint32_t last_spy_time = 0;
    // if (millis() - last_spy_time > 2000) {
    //     uint8_t reg2F = 0, reg2E = 0, reg30 = 0, reg20 = 0, reg09 = 0, reg2C = 0, reg2D = 0, reg18 = 0, reg1A = 0;
    //     sensor->readRegisterRegion(0x2F, &reg2F, 1);
    //     sensor->readRegisterRegion(0x2E, &reg2E, 1);
    //     sensor->readRegisterRegion(0x30, &reg30, 1);
    //     sensor->readRegisterRegion(0x20, &reg20, 1);
    //     sensor->readRegisterRegion(0x09, &reg09, 1);
    //     sensor->readRegisterRegion(0x2C, &reg2C, 1);
    //     sensor->readRegisterRegion(0x2D, &reg2D, 1);
    //     sensor->readRegisterRegion(0x18, &reg18, 1);
    //     sensor->readRegisterRegion(0x1A, &reg1A, 1);

    //     LOG_INFO("[Accelerometer] [QMA SPY] PIN: %d | 0x09:%02X | 2C:%02X | 2D:%02X | 18:%02X | 1A:%02X | 30:%02X | 2F:%02X",
    //              digitalRead(QMA_6100P_INT_PIN), reg09, reg2C, reg2D, reg18, reg1A, reg30, reg2F);
                 
    //     last_spy_time = millis();
    // }

    // Evaluamos los timeouts de software
    if (fall_detected) {
        if (millis() - last_impact_time > TIMEOUT_INMOVILIDAD_MS) {

            if (!userImmobile){
                
                // Tiempo sin NINGÚN movimiento -> INMOVILIDAD REAL
                LOG_WARN("QMA6100P: Immobility timeout reached! ALERT FSM...");

                userImmobile = true;

                if (sensor) {
                    sensor->notifyObservers((void*)true); // Notifica caída confirmada
                    // sensor->writeRegisterByte(0x2E, UMBRAL_CAIDA_GRAVE); // Restaurar umbral principal
                    // sensor->writeRegisterByte(0x2C, 0x03);
                }
            }
            
        } else if (millis() - first_impact_time > TIMEOUT_RECUPERACION_MS) {
            // Han pasado X segundos desde la caída. ¿Debemos desarmar?
            // BUGFIX: Si el usuario lleva ya un buen rato quieto (ej. 5 segundos), NO desarmamos,
            // porque podría estar perdiendo el conocimiento justo ahora y el temporizador de 
            // inmovilidad de 15s debe tener prioridad para terminar de contar.
            // Solo desarmamos si el usuario se ha movido "recientemente" (hace menos de 5s).
            if (millis() - last_impact_time < 5000) {
                LOG_DEBUG("QMA6100P: User recovered and active. Disarming and restoring original sensitivity...");
                resetFallState();
            }
        }
    }
#endif

    // Wake on motion using hardware interrupts - this is the most efficient way to check for motion
    if (QMA6100P_IRQ) {
        QMA6100P_IRQ = false;

#ifdef ENABLE_MONITOR_ASSIST
        detectFall();
#else
        // Original functionality for IMU sensor
        wakeScreen();
#endif
    }
    
    return MOTION_SENSOR_CHECK_INTERVAL_MS;
}

#else

int32_t QMA6100PSensor::runOnce()
{
    // Wake on motion using polling  - this is not as efficient as using hardware interrupt pin (see above)
    if (!sensor)
        return MOTION_SENSOR_CHECK_INTERVAL_MS;

    uint8_t tempVal;
    if (!sensor->readRegisterRegion(SFE_QMA6100P_INT_ST0, &tempVal, 1)) {
        LOG_DEBUG("QMA6100PS isWakeOnMotion failed to read interrupts");
        return MOTION_SENSOR_CHECK_INTERVAL_MS;
    }

    if ((tempVal & 7) != 0) {
        // Wake up!
        wakeScreen();       
    }
    return MOTION_SENSOR_CHECK_INTERVAL_MS;
}

#endif

#ifdef ENABLE_MONITOR_ASSIST

// Member fall detection helper used by the interrupt path.
/**
 * @brief Algoritmo de Detección de Caídas para Personas Mayores (Man-Down)
 * 
 * Este mecanismo combina el motor de interrupciones interno del QMA6100P 
 * con una máquina de estados por software para evitar falsos positivos.
 * 
 * === 1. EL HARDWARE (QMA6100P) ===
 * El chip no evalúa la fuerza G absoluta, sino la "Pendiente" o "Delta" 
 * entre muestras consecutivas: |Accel(t) - Accel(t-1)|. 
 * Gracias a esto, el detector es INMUNE a la gravedad estática y a los 
 * posibles defectos de calibración de fábrica (offsets).
 * 
 * - ANY_MOTION (Impacto): El chip dispara esta interrupción (Bits 1-3) si 
 *   la aceleración cambia bruscamente superando el umbral ANY_MOT_TH 
 *   (ej. 1.75G). Esto ocurre en caídas, tropiezos o al levantarse de golpe.
 * 
 * - NO_MOTION (Quietu): El chip dispara esta interrupción (Bit 0) si 
 *   la aceleración se mantiene por DEBAJO del umbral NO_MOT_TH (ej. 1.0G) 
 *   durante un tiempo prolongado (ej. 15 segundos). Permite respirar o 
 *   moverse suavemente sin resetear el contador.
 * 
 * === 2. EL SOFTWARE (Máquina de Estados) ===
 * Como sentarse a ver la tele también dispara la interrupción de Quietud, 
 * el software actúa como filtro:
 * 
 * 1. IMPACTO: Si el hardware detecta un golpe, ponemos `fall_detected = true`
 *    y empezamos a vigilar (Armado).
 * 2. QUIETUD: Si el hardware detecta inmovilidad prolongada, SOLO lanzamos la
 *    emergencia si previamente hubo un impacto (`fall_detected == true`). 
 *    Si no hubo impacto previo, asumimos que el usuario está durmiendo.
 * 3. RECUPERACIÓN: Si han pasado 30 segundos desde el impacto y el usuario
 *    ha seguido moviéndose (la Quietud nunca saltó), asumimos que fue un
 *    tropiezo sin consecuencias y desarmamos el sistema (`fall_detected = false`).
 */
void QMA6100PSensor::detectFall()
{
    uint8_t int_status = 0;

    if (!sensor) {
        LOG_WARN("QMA6100P: on detectFall sensor instance is null");
        return;
    }

    /*
        Mapa de bits del registro INT_ST0 (0x09) según el datasheet del QMA6100P:
        - Bit 0 (0x01): ANY_MOT_FIRST_X (primer eje en superar el umbral: X)
        - Bit 1 (0x02): ANY_MOT_FIRST_Y (primer eje en superar el umbral: Y)
        - Bit 2 (0x04): ANY_MOT_FIRST_Z (primer eje en superar el umbral: Z)
        - Bit 3 (0x08): ANY_MOT_SIGN (0 = positivo, 1 = negativo)
        - Bits [5:4]:   Reservados
        - Bit 6 (0x40): STEP_FLAG
        - Bit 7 (0x80): NO_MOT (inmovilidad por hardware, no utilizado)
    */
     if (sensor->readRegisterRegion(SFE_QMA6100P_INT_ST0, &int_status, 1)) {
        LOG_INFO("QMA6100P: on detectFall interrupt status is 0x%02X", int_status);
        
        // Leemos impacto del registro de la IMU (Bits 0, 1, 2)
        // 0x07 = 0000 0111 -> X, Y, Z. Ignoramos el bit de signo (Bit 3).
        if (int_status & 0x07) {
            if (!fall_detected) {
                // PRIMER IMPACTO GRAVE (Caída)
                LOG_WARN("QMA6100P: Detected fall on sensor...");
                fall_detected = true;
                last_impact_time = millis();
                first_impact_time = millis();
                userImmobile = false;
                
                // Subimos la sensibilidad para el suelo.
                sensor->writeRegisterByte(SFE_QMA6100P_MOT_CONF2, UMBRAL_MOVIMIENTO_POST_CAIDA);
                // Filtro de duración del movimiento a 2 muestras seguidas (0x01) para que sea casi instantáneo.
                sensor->writeRegisterByte(SFE_QMA6100P_MOT_CONF0, 0x01);
            } else {
                // MOVIMIENTO DESPUÉS DE LA CAÍDA
                // La persona se está moviendo (intentando levantarse). Reseteamos el contador de 15s.
                LOG_DEBUG("QMA6100P: User is moving on the floor, resetting 15s immobility timer...");
                last_impact_time = millis();

                // Si la FSM estaba en emergencia (inmóvil), la desarmamos
                if (userImmobile) {
                    LOG_INFO("QMA6100P: Motion detected! Canceling FSM emergency...");
                    userImmobile = false;
                    sensor->notifyObservers((void*)false); // Notifica cancelación de emergencia
                }
            }
        }
    }
}
#endif


// ----------------------------------------------------------------------
// QMA6100PSingleton
// ----------------------------------------------------------------------

// Get a singleton wrapper for an Sparkfun QMA_6100P_I2C
QMA6100PSingleton *QMA6100PSingleton::GetInstance()
{
    if (pinstance == nullptr) {
        pinstance = new QMA6100PSingleton();
    }
    return pinstance;
}

QMA6100PSingleton::QMA6100PSingleton() {}

QMA6100PSingleton::~QMA6100PSingleton() {}

QMA6100PSingleton *QMA6100PSingleton::pinstance{nullptr};

// Initialise the QMA6100P Sensor
bool QMA6100PSingleton::init(ScanI2C::FoundDevice device)
{
    // startup
#ifdef Wire1
    bool status = begin(device.address.address, device.address.port == ScanI2C::I2CPort::WIRE1 ? &Wire1 : &Wire);
#else
    // check chip id
    bool status = begin(device.address.address, &Wire);
#endif
    if (status != true) {
        LOG_WARN("QMA6100P init begin failed");
        return false;
    }
    delay(20);
    // SW reset to make sure the device starts in a known state
    if (softwareReset() != true) {
        LOG_WARN("QMA6100P init reset failed");
        return false;
    }
    delay(20);
    // Set range
    if (!setRange(QMA_6100P_MPU_ACCEL_SCALE)) {
        LOG_WARN("QMA6100P init range failed");
        return false;
    }
    // set active mode
    if (!enableAccel()) {
        LOG_WARN("ERROR QMA6100P active mode set failed");
    }
    // set calibrateoffsets
    if (!calibrateOffsets()) {
        LOG_WARN("ERROR QMA6100P calibration failed");
    }
#ifdef QMA_6100P_INT_PIN

    // Active low & Open Drain
    uint8_t tempVal;
    if (!readRegisterRegion(SFE_QMA6100P_INTPINT_CONF, &tempVal, 1)) {
        LOG_WARN("QMA6100P init failed to read interrupt pin config");
        return false;
    }

    tempVal |= 0b00000010; // Active low & Open Drain

    if (!writeRegisterByte(SFE_QMA6100P_INTPINT_CONF, tempVal)) {
        LOG_WARN("QMA6100P init failed to write interrupt pin config");
        return false;
    }

    // Latch until cleared, all reads clear the latch
    if (!readRegisterRegion(SFE_QMA6100P_INT_CFG, &tempVal, 1)) {
        LOG_WARN("QMA6100P init failed to read interrupt config");
        return false;
    }

    tempVal |= 0b10000001; // Latch until cleared, INT_RD_CLR1

    if (!writeRegisterByte(SFE_QMA6100P_INT_CFG, tempVal)) {
        LOG_WARN("QMA6100P init failed to write interrupt config");
        return false;
    }
    // Set up an interrupt pin with an internal pullup for active low
    pinMode(QMA_6100P_INT_PIN, INPUT_PULLUP);

    // Set up an interrupt service routine
    attachInterrupt(QMA_6100P_INT_PIN, QMA6100PSetInterrupt, FALLING);

#endif
    return true;
}

bool QMA6100PSingleton::setWakeOnMotion()
{
    // Enable 'Any Motion' interrupt
    if (!writeRegisterByte(SFE_QMA6100P_INT_EN2, 0b00000111)) {
        LOG_WARN("QMA6100P :setWakeOnMotion failed to write interrupt enable");
        return false;
    }

    // Set 'Significant Motion' interrupt map to INT1
    uint8_t tempVal;

    if (!readRegisterRegion(SFE_QMA6100P_INT_MAP1, &tempVal, 1)) {
        LOG_WARN("QMA6100P setWakeOnMotion failed to read interrupt map");
        return false;
    }

    sfe_qma6100p_int_map1_bitfield_t int_map1;
    int_map1.all = tempVal;
    int_map1.bits.int1_any_mot = 1; // any motion interrupt to INT1
    tempVal = int_map1.all;

    if (!writeRegisterByte(SFE_QMA6100P_INT_MAP1, tempVal)) {
        LOG_WARN("QMA6100P setWakeOnMotion failed to write interrupt map");
        return false;
    }

    // Clear any current interrupts
    QMA6100P_IRQ = false;
    return true;
}

#ifdef ENABLE_MONITOR_ASSIST

/**
 * @brief Configura los registros internos del QMA6100P para la detección de caídas (MonitorAssist).
 *
 * Habilita únicamente el motor hardware ANY_MOTION en modo diferencial/pendiente (Slope)
 * sobre los ejes X, Y y Z, ignorando así la gravedad estática y los offsets. La detección de
 * inmovilidad post-caída se delega a los temporizadores software en runOnce(), por lo que el
 * motor hardware NO_MOT permanece deshabilitado.
 *
 * Secuencia de configuración:
 * 1. Motores y parámetros de movimiento (0x30, 0x2F, 0x2E, 0x2D, 0x2C): modo Slope, umbral
 *    inicial UMBRAL_CAIDA_GRAVE y filtro de duración de 4 muestras (~40 ms a ~100 Hz).
 * 2. Configuración eléctrica del pin INT1 (0x20): salida Push-Pull y lógica Active Low.
 * 3. Enrutado y habilitación de interrupciones (0x1A, 0x18): mapeo de ANY_MOT al pin INT1.
 * 4. Limpieza de seguridad (flush): lectura de INT_ST0 (0x09) y borrado de QMA6100P_IRQ.
 *
 * @return true si todos los registros se configuraron correctamente, false ante fallo I2C.
 */
bool QMA6100PSingleton::setFallDetection()
{
    LOG_INFO("QMA6100P [MonitorAssist]: Configuring fall detection...");

    // 1. Configuración de motores y filtros (0x30 / RST_MOTION_CFG)
    // 0x3F = 0011 1111 (valor por defecto): MO_BP_LPF=0 y STEP_BP_LPF=0 (filtros LPF/HPF activos),
    // bits reservados [4:3]=11 y todos los *_RST_N=1 en operación normal (NO_MOT se deshabilita en INT_EN2).
    if (!writeRegisterByte(SFE_QMA6100P_REG_30, 0x3F)) {
        LOG_WARN("QMA6100P: Error configuring motion engines (0x30)");
        return false;
    }

    // 2. Parámetros del detector de movimiento (0x2F, 0x2E, 0x2D, 0x2C)
    // 0x2F (MOT_CONF3): 0x00 -> Modo diferencial/pendiente (Slope), inmune a la gravedad estática.
    if (!writeRegisterByte(SFE_QMA6100P_MOT_CONF3, 0x00)) {
        LOG_WARN("QMA6100P: Error configuring Any-Motion mode (0x2F)");
        return false;
    }

    // 0x2E (MOT_CONF2): Umbral de impacto inicial (ANY_MOT_TH). En modo Slope, 16 LSB por unidad.
    if (!writeRegisterByte(SFE_QMA6100P_MOT_CONF2, UMBRAL_CAIDA_GRAVE)) {
        LOG_WARN("QMA6100P: Error configuring fall threshold (0x2E)");
        return false;
    }

    // 0x2D (MOT_CONF1): Limpieza del umbral NO_MOT (motor deshabilitado, gestión por software).
    if (!writeRegisterByte(SFE_QMA6100P_MOT_CONF1, 0x00)) {
        LOG_WARN("QMA6100P: Error clearing No-Motion threshold (0x2D)");
        return false;
    }

    // 0x2C (MOT_CONF0): ANY_MOT_DUR = 0x03 (4 muestras consecutivas a ~100 Hz ≈ 40 ms)
    // para filtrar golpes secos muy breves y evitar falsos positivos.
    if (!writeRegisterByte(SFE_QMA6100P_MOT_CONF0, 0x03)) {
        LOG_WARN("QMA6100P: Error configuring Any-Motion duration (0x2C)");
        return false;
    }

    // 3. Configuración eléctrica del pin INT1 (0x20)
    // Forzamos Push-Pull (Bit 1 = 0) y Active Low (Bit 0 = 0) para garantizar un flanco de bajada limpio.
    uint8_t int_conf = 0;
    if (!readRegisterRegion(SFE_QMA6100P_INTPINT_CONF, &int_conf, 1)) {
        LOG_WARN("QMA6100P: Error reading INT1 pin config (0x20)");
        return false;
    }
    int_conf = (int_conf & 0xFC) | 0x00;
    if (!writeRegisterByte(SFE_QMA6100P_INTPINT_CONF, int_conf)) {
        LOG_WARN("QMA6100P: Error writing INT1 pin config (0x20)");
        return false;
    }

    // 4. Enrutado y habilitación de interrupciones (0x1A, 0x18)
    // 0x1A (INT_MAP1): Bit 0 = 1 -> Enruta ANY_MOT al pin físico INT1.
    if (!writeRegisterByte(SFE_QMA6100P_INT_MAP1, 0x01)) {
        LOG_WARN("QMA6100P: Error configuring INT1 map (0x1A)");
        return false;
    }

    // 0x18 (INT_EN2): 0x07 (0000 0111) -> Habilita solo ANY_MOT en los ejes X, Y y Z.
    if (!writeRegisterByte(SFE_QMA6100P_INT_EN2, 0x07)) {
        LOG_WARN("QMA6100P: Error enabling Any-Motion interrupts (0x18)");
        return false;
    }

    // 5. Limpieza de seguridad (Flush)
    // Lee INT_ST0 (0x09) para liberar posibles interrupciones latcheadas durante el arranque.
    uint8_t dummy = 0;
    readRegisterRegion(SFE_QMA6100P_INT_ST0, &dummy, 1);
    QMA6100P_IRQ = false;

    return true;
}
#endif // ENABLE_MONITOR_ASSIST

#endif
