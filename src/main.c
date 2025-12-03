/* src/main.c - Nivelador digital para micro:bit V2 (Zephyr) + alerta sonora PWM
   Versión corregida para compilar con checks de devicetree y API PWM correcta.
*/

#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/sensor.h>
#include <zephyr/drivers/pwm.h>
#include <zephyr/display/mb_display.h>
#include <zephyr/sys/printk.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/bluetooth/bluetooth.h>
#include <zephyr/bluetooth/conn.h>
#include <zephyr/bluetooth/gatt.h>
#include <zephyr/bluetooth/uuid.h>
#include <math.h>
#include <string.h>
#include <stdint.h>
#include <stdbool.h>

/* Si M_PI no está definido, definimos una constante */
#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

/* Intervalo de muestreo (ms) */
#define SAMPLE_INTERVAL_MS 120

/* Ángulo que mapeará a borde de la matriz (ajusta para sensibilidad) */
#define CALIB_ANGLE 30.0f

/* Parámetros de beep (ajusta si quieres otro comportamiento) */
#define BEEP_FREQ_HZ        1500U   /* frecuencia del tono (Hz) */
#define MIN_DUTY_PCT        10U     /* duty cycle mínimo (%) */
#define MAX_DUTY_PCT        90U     /* duty cycle máximo (%) */
#define BEEP_THRESHOLD      0.02f   /* loudness mínimo para que suene (0..1) */

/* UUIDs 128-bit de ejemplo */
static struct bt_uuid_128 lvl_svc_uuid = BT_UUID_INIT_128(
    0x78,0x56,0x34,0x12, 0x34,0x12, 0x78,0x56, 0x12,0x34, 0x56,0x78, 0x12,0x34,0x56,0x78);
static struct bt_uuid_128 lvl_char_uuid = BT_UUID_INIT_128(
    0x79,0x56,0x34,0x12, 0x34,0x12, 0x78,0x56, 0x12,0x34, 0x56,0x78, 0x12,0x34,0x56,0x79);

/* Buffer donde construiremos la cadena UTF-8 con el valor en decimal */
static char angle_str[32] = "0.00";
static float angle_value = 0.0f;
static bool notify_enabled = false;

static void ccc_cfg_changed(const struct bt_gatt_attr *attr, uint16_t value)
{
    notify_enabled = (value == BT_GATT_CCC_NOTIFY);
}

/* Handler de lectura: formatea angle_value a cadena y la devuelve */
static ssize_t read_angle(struct bt_conn *conn, const struct bt_gatt_attr *attr,
                          void *buf, uint16_t len, uint16_t offset)
{
    /* casteo a double para evitar advertencias de promoción */
    int written = snprintf(angle_str, sizeof(angle_str), "%.2f", (double)angle_value);
    if (written < 0) {
        angle_str[0] = '\0';
    }
    size_t vlen = strlen(angle_str);
    return bt_gatt_attr_read(conn, attr, buf, len, offset, angle_str, vlen);
}

/* Servicio GATT: característica con Read + Notify, CUD (UTF-8 string) */
BT_GATT_SERVICE_DEFINE(level_svc,
    BT_GATT_PRIMARY_SERVICE(&lvl_svc_uuid.uuid),
    BT_GATT_CHARACTERISTIC(&lvl_char_uuid.uuid,
                           BT_GATT_CHRC_READ | BT_GATT_CHRC_NOTIFY,
                           BT_GATT_PERM_READ,
                           read_angle, NULL, NULL),
    BT_GATT_CUD("Inclination (deg)", BT_GATT_PERM_READ),
    BT_GATT_CCC(ccc_cfg_changed, BT_GATT_PERM_READ | BT_GATT_PERM_WRITE)
);

static void connected(struct bt_conn *conn, uint8_t err)
{
    if (err) {
        printk("BLE conn failed (err %u)\n", err);
    } else {
        printk("BLE connected\n");
    }
}

static void disconnected(struct bt_conn *conn, uint8_t reason)
{
    printk("BLE disconnected (reason %u)\n", reason);
}

static struct bt_conn_cb conn_callbacks = {
    .connected = connected,
    .disconnected = disconnected,
};

static inline double sv_to_double(const struct sensor_value *v)
{
    return sensor_value_to_double(v);
}

/* Cálculo de roll y pitch (grados) a partir de ax,ay,az (unidades de g preferiblemente) */
static void accel_to_angles(double ax, double ay, double az, double *roll, double *pitch)
{
    *roll = atan2(ay, az) * 180.0 / M_PI;
    *pitch = atan2(-ax, sqrt(ay * ay + az * az)) * 180.0 / M_PI;
}

/* Mapear ángulo (-CALIB_ANGLE..+CALIB_ANGLE) a coordenada 0..4 */
static int angle_to_coord(float ang)
{
    float clamped = ang;
    if (clamped > CALIB_ANGLE) clamped = CALIB_ANGLE;
    if (clamped < -CALIB_ANGLE) clamped = -CALIB_ANGLE;

    float norm = clamped / CALIB_ANGLE; /* -1..1 */
    int coord = (int)roundf(norm * 2.0f) + 2; /* -2..2 -> 0..4 */
    if (coord < 0) coord = 0;
    if (coord > 4) coord = 4;
    return coord;
}

/* ----------------------- PWM / Buzzer setup ----------------------- */
/* Comprueba si existe alias pwm0 en el devicetree y obtiene la especificación */
#if DT_NODE_HAS_STATUS(DT_ALIAS(pwm0), okay)
static const struct pwm_dt_spec buzzer = PWM_DT_SPEC_GET(DT_ALIAS(pwm0));
#define HAVE_BUZZER 1
#else
#define HAVE_BUZZER 0
#endif

/* Determina el duty en microsegundos y programa el PWM */
static void set_buzzer_loudness(float loudness)
{
#if HAVE_BUZZER
    if (!device_is_ready(buzzer.dev)) {
        /* Si no está listo, no hacemos nada */
        return;
    }

    if (loudness <= 0.0f || loudness < BEEP_THRESHOLD) {
        /* stop (pulse = 0) */
        uint32_t period_us = 1000000U / BEEP_FREQ_HZ;
        int r = pwm_set_dt(&buzzer, period_us, 0U);
        if (r) {
            printk("pwm_set_dt stop err %d\n", r);
        }
        return;
    }

    if (loudness > 1.0f) loudness = 1.0f;

    uint32_t period_us = 1000000U / BEEP_FREQ_HZ;
    uint32_t min_pulse = (period_us * MIN_DUTY_PCT) / 100U;
    uint32_t max_pulse = (period_us * MAX_DUTY_PCT) / 100U;

    uint32_t pulse = min_pulse + (uint32_t)((float)(max_pulse - min_pulse) * loudness);

    int ret = pwm_set_dt(&buzzer, period_us, pulse);
    if (ret) {
        printk("pwm_set_dt err %d\n", ret);
    }
#else
    ARG_UNUSED(loudness);
    /* Sin buzzer disponible, nada que hacer */
#endif
}

/* ----------------------- fin PWM / Buzzer ----------------------- */

void main(void)
{
    int err;

    printk("Inicializando micro:bit nivelador + alerta sonora...\n");

    struct mb_display *disp = mb_display_get();
    if (!disp) {
        printk("Error: no se pudo obtener mb_display\n");
    }

    err = bt_enable(NULL);
    if (err) {
        printk("Bluetooth init failed (err %d)\n", err);
    } else {
        printk("Bluetooth initialized\n");
    }
    bt_conn_cb_register(&conn_callbacks);

    /* Advertising: parámetros explícitos (compatible con distintas versiones Zephyr) */
    static const struct bt_le_adv_param adv_params = {
        .options = BT_LE_ADV_OPT_CONNECTABLE,
        .interval_min = BT_GAP_ADV_FAST_INT_MIN_2,
        .interval_max = BT_GAP_ADV_FAST_INT_MAX_2,
    };

    const struct bt_data ad[] = {
        BT_DATA_BYTES(BT_DATA_FLAGS, (BT_LE_AD_GENERAL | BT_LE_AD_NO_BREDR)),
    };
    const struct bt_data sd[] = {
        BT_DATA(BT_DATA_NAME_COMPLETE, CONFIG_BT_DEVICE_NAME, strlen(CONFIG_BT_DEVICE_NAME))
    };

    err = bt_le_adv_start(&adv_params, ad, ARRAY_SIZE(ad), sd, ARRAY_SIZE(sd));
    if (err) {
        printk("Advertising failed to start (err %d)\n", err);
    } else {
        printk("Advertising successfully started\n");
    }

#if HAVE_BUZZER
    if (!device_is_ready(buzzer.dev)) {
        printk("AVISO: buzzer PWM device (%s) NO listo\n", buzzer.dev ? buzzer.dev->name : "unknown");
    } else {
        printk("Buzzer PWM device listo: %s\n", buzzer.dev->name);
    }
#else
    printk("AVISO: no se detectó alias pwm0 en devicetree; buzzer deshabilitado\n");
#endif

    /* Obtener dispositivo del acelerómetro (micro:bit V2 usa st, lis2dh) */
    const struct device *accel = DEVICE_DT_GET(DT_INST(0, st_lis2dh));
    if (!accel || !device_is_ready(accel)) {
        printk("Acelerómetro no listo o no encontrado\n");
    }

    struct sensor_value accel_xyz[3];

    /* Para normalizar loudness: magnitud máxima (cuando roll=y pitch = CALIB_ANGLE) */
    const float MAX_MAG = sqrtf(2.0f * CALIB_ANGLE * CALIB_ANGLE); /* ≈ CALIB_ANGLE·√2 */

    while (1) {
        err = sensor_sample_fetch(accel);
        if (err) {
            printk("sensor_sample_fetch err %d\n", err);
            k_sleep(K_MSEC(SAMPLE_INTERVAL_MS));
            continue;
        }

        err = sensor_channel_get(accel, SENSOR_CHAN_ACCEL_XYZ, accel_xyz);
        if (err) {
            printk("sensor_channel_get err %d\n", err);
            k_sleep(K_MSEC(SAMPLE_INTERVAL_MS));
            continue;
        }

        double ax = sv_to_double(&accel_xyz[0]);
        double ay = sv_to_double(&accel_xyz[1]);
        double az = sv_to_double(&accel_xyz[2]);

        /* Si vienen en m/s^2 conviene dividir por 9.80665: ax /= 9.80665; ... */

        double roll_deg = 0.0, pitch_deg = 0.0;
        accel_to_angles(ax, ay, az, &roll_deg, &pitch_deg);

        int x = angle_to_coord((float)roll_deg);
        int y = angle_to_coord((float)pitch_deg);

        /* Construir imagen 5x5: mb_image tiene 'row[5]' donde cada byte usa bits 0..4 */
        struct mb_image pixel;
        memset(&pixel, 0, sizeof(pixel));
        if (y >= 0 && y <= 4 && x >= 0 && x <= 4) {
            pixel.row[y] = (uint8_t)(1U << x);
        }

        if (disp) {
            mb_display_image(disp, MB_DISPLAY_MODE_SINGLE, 50, &pixel, 1);
        }

        /* Calculamos magnitud inclinación y lo guardamos en angle_value */
        angle_value = (float)hypot(roll_deg, pitch_deg);

        /* Preparamos cadena UTF-8 (dos decimales) */
        int written = snprintf(angle_str, sizeof(angle_str), "%.2f", (double)angle_value);
        if (written < 0) {
            angle_str[0] = '\0';
        }

        /* Notificamos la cadena (sin null terminator) si el cliente lo habilitó */
        if (notify_enabled) {
            bt_gatt_notify(NULL, &level_svc.attrs[2], angle_str, strlen(angle_str));
        }

        /* Calculamos loudness: 1.0 cuando angle_value=0, 0.0 cuando >= MAX_MAG */
        float norm = angle_value / MAX_MAG;
        if (norm < 0.0f) norm = 0.0f;
        if (norm > 1.0f) norm = 1.0f;
        float loudness = 1.0f - norm;

        /* Aplicar al buzzer (si existe): duty proporcional a loudness */
        set_buzzer_loudness(loudness);

        k_sleep(K_MSEC(SAMPLE_INTERVAL_MS));
    }
}

