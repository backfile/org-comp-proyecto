/*
 * ============================================================================
 *  Proyecto 21: Botón de emergencia con ubicación GPS
 *  ESP32-C3 + módulo GPS serie (NMEA) + ESP-IDF
 * ============================================================================
 *  Conexiones:
 *    GPS VCC -> 3V3        GPS GND -> GND
 *    GPS TX  -> GPIO4 (RX de la ESP32-C3)
 *    GPS RX  -> GPIO5 (TX de la ESP32-C3)
 *    Botón   -> una pata a GPIO3 y la pata opuesta en diagonal a GND
 *               (sin resistencia externa: se usa el pull-up interno)
 *
 *  Compilar y grabar:  idf.py build flash monitor
 *
 *  Funcionamiento:
 *   1. Al arrancar, el botón está DESHABILITADO. Cada segundo se informa el
 *      estado de adquisición de señal hasta obtener el primer fix válido.
 *   2. Con el primer fix, el sistema queda "ARMADO Y LISTO".
 *   3. Una tarea lee el GPS continuamente y mantiene en memoria la última
 *      posición, así el reporte sale sin demora al presionar el botón.
 *   4. Al presionar el botón se imprime el reporte de emergencia (simulado).
 *   5. Tras un reporte, las pulsaciones dentro de BLOQUEO_MS se ignoran
 *      (y se avisa). Los rebotes mecánicos se filtran con un antirrebote.
 *   6. Si al presionar no hay fix válido, el reporte se genera igual pero
 *      indicando que la posición NO pudo confirmarse.
 * ============================================================================
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdbool.h>
#include <inttypes.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "driver/uart.h"
#include "driver/gpio.h"
#include "esp_timer.h"

// ----------------------------------------------------------------------------
// Configuración
// ----------------------------------------------------------------------------
#define DEBUG_NMEA            0      // 1 = imprime las frases NMEA crudas que llegan del GPS

// GPS
#define GPS_UART_NUM          UART_NUM_1
#define GPS_BAUD              9600   // Velocidad del GPS (9600 es la típica de fábrica)
#define GPS_RX_PIN            4      // RX de la ESP32 <- TX del GPS
#define GPS_TX_PIN            5      // TX de la ESP32 -> RX del GPS

// Botón de emergencia
// Pulsador de 4 patas: una pata a GPIO3 y la opuesta en diagonal a GND
// (las patas en diagonal siempre quedan en lados distintos del contacto).
// Sin resistencia externa: se activa el pull-up interno, el equivalente en
// ESP-IDF de pinMode(3, INPUT_PULLUP). Suelto = 1, presionado = 0.
#define BOTON_GPIO            3
#define BOTON_NIVEL_ACTIVO    0      // 0 = el botón conecta el pin a GND
#define BOTON_MUESTREO_MS     10     // Cada cuánto se lee el botón
#define ANTIRREBOTE_MS        30     // Tiempo que el nivel debe ser estable para aceptarlo
#define BLOQUEO_MS            5000   // Período mínimo entre dos reportes de emergencia

// Tiempos
#define ZONA_HORARIA          (-3)   // Argentina: UTC-3 (sin horario de verano)
#define INTERVALO_ESTADO_MS   1000   // Cada cuánto se revisa/informa el estado del GPS
#define TIMEOUT_SIN_DATOS_MS  5000   // Tiempo sin caracteres antes de avisar
#define FIX_MAX_EDAD_MS       3000   // Posición más vieja que esto = sin fix
#define GSV_MAX_EDAD_MS       5000   // Datos de satélites en vista más viejos se descartan

// Buffers
#define UART_RX_BUF           1024   // Buffer interno del driver UART
#define MAX_LINEA             128    // Largo máximo de una frase NMEA (el estándar dice 82)
#define MAX_CAMPOS            24     // Campos máximos por frase
#define MAX_CONSTELACIONES    6      // GP, GL, GA, GB, BD, GQ...

// ----------------------------------------------------------------------------
// Estado del GPS (compartido entre tareas, protegido por gps_mutex)
// ----------------------------------------------------------------------------
typedef struct {
    double  lat, lng;     bool pos_valida;  int64_t pos_ms;   // Última posición válida y cuándo llegó
    bool    fix_actual;                                       // Lo que dijo el GPS en la última GGA/RMC
    double  alt;          bool alt_valida;                    // Altitud (m)
    double  kmh;          bool vel_valida;                    // Velocidad (km/h)
    int     sats_usados;  bool sats_validos;                  // Satélites usados en el fix
    double  hdop;         bool hdop_valido;                   // Precisión horizontal
    int     hora, min, seg;   bool hora_valida;               // Hora UTC
    int     dia, mes, anio;   bool fecha_valida;              // Fecha UTC
} gps_t;

// Satélites en vista, informados por las frases GSV (una por constelación)
typedef struct {
    char    talker[3];    // "GP" = GPS, "GL" = GLONASS, "GA" = Galileo, "GB"/"BD" = BeiDou
    int     en_vista;     // Satélites que el GPS cree que están en el cielo (según almanaque)
    int     con_senal;    // De esos, cuántos se reciben realmente (SNR > 0)
    int     snr_max;      // Mejor señal recibida (dB-Hz)
    int     acum_con_senal, acum_snr_max;   // Acumuladores mientras llegan los mensajes GSV
    int64_t ms;
} gsv_t;

// Copia del estado que usan las otras tareas (se toma de una vez, con el mutex)
typedef struct {
    gps_t    g;
    bool     hay_fix;       // Fix válido Y reciente
    int64_t  edad_pos_ms;   // Antigüedad de la última posición válida
    int      en_vista;      // Satélites en el cielo según el GPS
    int      con_senal;     // Satélites que realmente se reciben (SNR > 0)
    int      snr_max;       // Mejor SNR (dB-Hz)
    uint32_t chars_rx, frases_ok, frases_mal;
} estado_t;

static gps_t gps;
static gsv_t gsv[MAX_CONSTELACIONES];
static uint32_t chars_rx;     // Caracteres recibidos del GPS
static uint32_t frases_ok;    // Frases con checksum correcto
static uint32_t frases_mal;   // Frases con checksum incorrecto o basura

static SemaphoreHandle_t gps_mutex;      // Protege gps, gsv y contadores
static SemaphoreHandle_t consola_mutex;  // Evita que se mezclen mensajes de distintas tareas

static volatile bool armado = false;     // true desde el primer fix válido

static int64_t ahora_ms(void)
{
    return esp_timer_get_time() / 1000;
}

#define CONSOLA_TOMAR()  xSemaphoreTake(consola_mutex, portMAX_DELAY)
#define CONSOLA_SOLTAR() xSemaphoreGive(consola_mutex)
#define LOG(...)         do { CONSOLA_TOMAR(); printf(__VA_ARGS__); CONSOLA_SOLTAR(); } while (0)

// ============================================================================
//  PARSER NMEA
// ============================================================================
static int hex_a_int(char c)
{
    if (c >= '0' && c <= '9') return c - '0';
    c |= 0x20;  // a minúscula
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    return -1;
}

static int dos_digitos(const char *s)
{
    return (s[0] - '0') * 10 + (s[1] - '0');
}

// Verifica "$....*HH": el XOR de todo lo que está entre '$' y '*' debe dar HH.
// Si está bien, corta la frase en el '*' para que no moleste al separar campos.
static bool verificar_checksum(char *linea)
{
    if (linea[0] != '$') return false;
    char *ast = strchr(linea, '*');
    if (!ast || !ast[1] || !ast[2]) return false;

    uint8_t cs = 0;
    for (char *p = linea + 1; p < ast; p++) cs ^= (uint8_t)*p;

    int h = hex_a_int(ast[1]), l = hex_a_int(ast[2]);
    if (h < 0 || l < 0 || cs != ((h << 4) | l)) return false;

    *ast = '\0';
    return true;
}

// Separa por comas respetando campos vacíos (strtok se los saltearía).
static int separar_campos(char *s, char *campos[], int max)
{
    int n = 0;
    campos[n++] = s;
    for (; *s && n < max; s++) {
        if (*s == ',') {
            *s = '\0';
            campos[n++] = s + 1;
        }
    }
    return n;
}

// NMEA da "ddmm.mmmm" (lat) o "dddmm.mmmm" (lon) + hemisferio. Lo pasa a grados decimales.
static bool parsear_coordenada(const char *valor, const char *hemisferio, double *salida)
{
    if (!*valor || !*hemisferio) return false;
    double v = strtod(valor, NULL);
    int grados = (int)(v / 100);
    double decimal = grados + (v - grados * 100) / 60.0;
    if (*hemisferio == 'S' || *hemisferio == 'W') decimal = -decimal;
    *salida = decimal;
    return true;
}

// "hhmmss.ss"
static void parsear_hora(const char *s)
{
    if (strlen(s) < 6) return;
    int h = dos_digitos(s), m = dos_digitos(s + 2), sg = dos_digitos(s + 4);
    if (h > 23 || m > 59 || sg > 60) return;
    gps.hora = h; gps.min = m; gps.seg = sg;
    gps.hora_valida = true;
}

static void guardar_posicion(char *lat, char *ns, char *lon, char *ew)
{
    double la, lo;
    if (parsear_coordenada(lat, ns, &la) && parsear_coordenada(lon, ew, &lo)) {
        gps.lat = la;
        gps.lng = lo;
        gps.pos_valida = true;
        gps.pos_ms = ahora_ms();
        gps.fix_actual = true;
    }
}

// GGA: hora, posición, calidad de fix, satélites usados, HDOP, altitud
//   $xxGGA,hhmmss.ss,lat,N,lon,W,calidad,sats,hdop,alt,M,...
static void procesar_gga(char **c, int n)
{
    if (n < 10) return;
    parsear_hora(c[1]);
    if (*c[7]) { gps.sats_usados = atoi(c[7]);      gps.sats_validos = true; }
    if (*c[8]) { gps.hdop        = strtod(c[8], 0); gps.hdop_valido  = true; }

    int calidad = atoi(c[6]);   // 0 = sin fix
    if (calidad > 0) {
        guardar_posicion(c[2], c[3], c[4], c[5]);
        if (*c[9]) { gps.alt = strtod(c[9], NULL); gps.alt_valida = true; }
    } else {
        gps.fix_actual = false;
    }
}

// RMC: hora, estado (A=válido / V=inválido), posición, velocidad (nudos), fecha
//   $xxRMC,hhmmss.ss,A,lat,N,lon,W,nudos,rumbo,ddmmyy,...
static void procesar_rmc(char **c, int n)
{
    if (n < 10) return;
    parsear_hora(c[1]);

    if (strlen(c[9]) >= 6) {
        int d = dos_digitos(c[9]), m = dos_digitos(c[9] + 2), a = 2000 + dos_digitos(c[9] + 4);
        if (d >= 1 && d <= 31 && m >= 1 && m <= 12) {
            gps.dia = d; gps.mes = m; gps.anio = a;
            gps.fecha_valida = true;
        }
    }

    if (c[2][0] == 'A') {
        guardar_posicion(c[3], c[4], c[5], c[6]);
        if (*c[7]) { gps.kmh = strtod(c[7], NULL) * 1.852; gps.vel_valida = true; }
    } else {
        gps.fix_actual = false;
    }
}

// GSV: satélites en vista de una constelación. Viene partido en varios mensajes,
// cada uno con hasta 4 satélites de 4 campos (PRN, elevación, azimut, SNR):
//   $xxGSV,total_msgs,num_msg,sats_en_vista,prn,elev,az,snr,prn,elev,az,snr,...
// El SNR vacío o 0 significa que el satélite NO se está recibiendo.
static void procesar_gsv(const char *talker, char **c, int n)
{
    if (n < 4 || !*c[1] || !*c[2] || !*c[3]) return;
    int total_msgs = atoi(c[1]);
    int num_msg    = atoi(c[2]);

    // Busca la constelación; si no está, usa el lugar libre o el más viejo
    int idx = 0;
    for (int i = 0; i < MAX_CONSTELACIONES; i++) {
        if (strcmp(gsv[i].talker, talker) == 0) { idx = i; break; }
        if (gsv[i].ms < gsv[idx].ms) idx = i;
    }
    gsv_t *g = &gsv[idx];
    strncpy(g->talker, talker, sizeof(g->talker) - 1);
    g->en_vista = atoi(c[3]);
    g->ms = ahora_ms();

    if (num_msg == 1) { g->acum_con_senal = 0; g->acum_snr_max = 0; }

    // Bloques de 4 campos desde el campo 4; el SNR es el 4º de cada bloque
    for (int b = 4; b + 3 < n; b += 4) {
        int snr = *c[b + 3] ? atoi(c[b + 3]) : 0;
        if (snr > 0) {
            g->acum_con_senal++;
            if (snr > g->acum_snr_max) g->acum_snr_max = snr;
        }
    }

    if (num_msg >= total_msgs) {   // Último mensaje del grupo: se publican los totales
        g->con_senal = g->acum_con_senal;
        g->snr_max   = g->acum_snr_max;
    }
}

// Suma de todas las constelaciones con datos recientes
static void satelites_en_vista(int *en_vista, int *con_senal, int *snr_max)
{
    *en_vista = *con_senal = *snr_max = 0;
    int64_t t = ahora_ms();
    for (int i = 0; i < MAX_CONSTELACIONES; i++) {
        if (gsv[i].talker[0] && t - gsv[i].ms < GSV_MAX_EDAD_MS) {
            *en_vista  += gsv[i].en_vista;
            *con_senal += gsv[i].con_senal;
            if (gsv[i].snr_max > *snr_max) *snr_max = gsv[i].snr_max;
        }
    }
}

static void procesar_linea(char *linea)
{
#if DEBUG_NMEA
    LOG("%s\n", linea);   // Frase NMEA cruda
#endif
    if (!verificar_checksum(linea)) {
        frases_mal++;
        return;
    }
    frases_ok++;

    char *campos[MAX_CAMPOS];
    int n = separar_campos(linea + 1, campos, MAX_CAMPOS);

    // campos[0] es la dirección, ej. "GPGGA" / "GNRMC": 2 letras de talker + 3 de tipo
    const char *dir = campos[0];
    size_t largo = strlen(dir);
    if (largo < 5) return;
    const char *tipo = dir + largo - 3;
    char talker[3] = { dir[0], dir[1], '\0' };

    if      (strcmp(tipo, "GGA") == 0) procesar_gga(campos, n);
    else if (strcmp(tipo, "RMC") == 0) procesar_rmc(campos, n);
    else if (strcmp(tipo, "GSV") == 0) procesar_gsv(talker, campos, n);
}

// Copia atómica del estado del GPS para usarlo fuera de la tarea del GPS
static void tomar_estado(estado_t *e)
{
    xSemaphoreTake(gps_mutex, portMAX_DELAY);
    int64_t t = ahora_ms();
    e->g           = gps;
    e->edad_pos_ms = t - gps.pos_ms;
    e->hay_fix     = gps.pos_valida && gps.fix_actual && e->edad_pos_ms < FIX_MAX_EDAD_MS;
    satelites_en_vista(&e->en_vista, &e->con_senal, &e->snr_max);
    e->chars_rx    = chars_rx;
    e->frases_ok   = frases_ok;
    e->frases_mal  = frases_mal;
    xSemaphoreGive(gps_mutex);
}

// ============================================================================
//  FECHA / HORA LOCAL
// ============================================================================
static bool es_bisiesto(int a)
{
    return (a % 4 == 0 && a % 100 != 0) || (a % 400 == 0);
}

static int dias_del_mes(int mes, int anio)
{
    static const uint8_t dias[] = {31, 28, 31, 30, 31, 30, 31, 31, 30, 31, 30, 31};
    return (mes == 2 && es_bisiesto(anio)) ? 29 : dias[mes - 1];
}

// Suma el offset a la hora corrigiendo día/mes/año si se cruza la medianoche
static void aplicar_zona_horaria(int *anio, int *mes, int *dia, int *hora, int offset)
{
    *hora += offset;
    while (*hora < 0) {           // Retrocede un día
        *hora += 24;
        if (--(*dia) < 1) {
            if (--(*mes) < 1) { *mes = 12; (*anio)--; }
            *dia = dias_del_mes(*mes, *anio);
        }
    }
    while (*hora >= 24) {         // Avanza un día
        *hora -= 24;
        if (++(*dia) > dias_del_mes(*mes, *anio)) {
            *dia = 1;
            if (++(*mes) > 12) { *mes = 1; (*anio)++; }
        }
    }
}

static void formatear_hora_local(const gps_t *g, char *buf, size_t tam)
{
    if (!g->fecha_valida || !g->hora_valida) {
        snprintf(buf, tam, "(hora GPS no disponible)");
        return;
    }
    int anio = g->anio, mes = g->mes, dia = g->dia, hora = g->hora;
    aplicar_zona_horaria(&anio, &mes, &dia, &hora, ZONA_HORARIA);
    snprintf(buf, tam, "%02d/%02d/%04d %02d:%02d:%02d (UTC%+d)",
             dia, mes, anio, hora, g->min, g->seg, ZONA_HORARIA);
}

// ============================================================================
//  TAREA GPS: lee la UART continuamente y actualiza la última posición
// ============================================================================
static void tarea_gps(void *arg)
{
    uint8_t buf[256];
    char linea[MAX_LINEA];
    int largo = 0;

    while (1) {
        int n = uart_read_bytes(GPS_UART_NUM, buf, sizeof(buf), pdMS_TO_TICKS(50));
        if (n <= 0) continue;

        xSemaphoreTake(gps_mutex, portMAX_DELAY);
        for (int i = 0; i < n; i++) {
            char ch = (char)buf[i];
            chars_rx++;

            if (ch == '$') largo = 0;            // Empieza una frase nueva
            if (ch == '\r') continue;
            if (ch == '\n') {                    // Terminó la frase
                linea[largo] = '\0';
                if (largo > 0) procesar_linea(linea);
                largo = 0;
            } else if (largo < MAX_LINEA - 1) {
                linea[largo++] = ch;
            } else {                             // Demasiado larga: basura
                largo = 0;
                frases_mal++;
            }
        }
        xSemaphoreGive(gps_mutex);
    }
}

// ============================================================================
//  REPORTE DE EMERGENCIA
// ============================================================================
static void enviar_reporte_emergencia(int numero)
{
    estado_t e;
    tomar_estado(&e);   // Posición más reciente en memoria: no hay que esperar al GPS

    char hora[48];
    formatear_hora_local(&e.g, hora, sizeof(hora));

    CONSOLA_TOMAR();
    printf("\n");
    printf("!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!\n");
    printf("!!  ALERTA DE EMERGENCIA #%d\n", numero);
    printf("!!  Hora: %s\n", hora);

    if (e.hay_fix) {
        printf("!!  Posición CONFIRMADA (fix GPS válido, dato de hace %.1f s)\n",
               e.edad_pos_ms / 1000.0);
        printf("!!  Latitud  : %.6f\n", e.g.lat);
        printf("!!  Longitud : %.6f\n", e.g.lng);
        printf("!!  Satélites: %d", e.g.sats_validos ? e.g.sats_usados : 0);
        if (e.g.hdop_valido) printf(" | HDOP: %.2f", e.g.hdop);
        printf("\n");
        printf("!!  Mapa     : https://www.google.com/maps?q=%.6f,%.6f\n", e.g.lat, e.g.lng);
    } else {
        printf("!!  *** POSICIÓN NO CONFIRMADA: no hay fix GPS válido en este momento ***\n");
        if (e.g.pos_valida) {
            printf("!!  Última posición conocida (hace %lld s, puede estar DESACTUALIZADA):\n",
                   (long long)(e.edad_pos_ms / 1000));
            printf("!!    Latitud  : %.6f\n", e.g.lat);
            printf("!!    Longitud : %.6f\n", e.g.lng);
        } else {
            printf("!!  No se dispone de ninguna posición previa.\n");
        }
    }

    printf("!!  >> Reporte de emergencia enviado (simulado)\n");
    printf("!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!\n\n");
    CONSOLA_SOLTAR();
}

// Se llama una vez por cada pulsación real (ya filtrado el rebote)
static void manejar_pulsacion(void)
{
    static int     reportes = 0;
    static int64_t ultimo_reporte_ms = 0;
    int64_t t = ahora_ms();

    if (!armado) {
        LOG("[BOTÓN] Pulsación ignorada: el sistema todavía no está armado "
            "(esperando el primer fix GPS).\n");
        return;
    }

    if (reportes > 0 && t - ultimo_reporte_ms < BLOQUEO_MS) {
        LOG("[BOTÓN] Pulsación IGNORADA: dentro del período de bloqueo tras el reporte #%d "
            "(faltan %.1f s).\n", reportes, (BLOQUEO_MS - (t - ultimo_reporte_ms)) / 1000.0);
        return;
    }

    reportes++;
    ultimo_reporte_ms = t;
    enviar_reporte_emergencia(reportes);
}

// ============================================================================
//  TAREA BOTÓN: muestreo + antirrebote
// ============================================================================
// El nivel tiene que mantenerse estable ANTIRREBOTE_MS para aceptarse. Así un
// rebote mecánico (al presionar o al soltar) nunca cuenta como otra pulsación.
// Mantener el botón apretado tampoco repite: solo cuenta el flanco de presión.
static void tarea_boton(void *arg)
{
    const int muestras_necesarias = ANTIRREBOTE_MS / BOTON_MUESTREO_MS;
    bool presionado_estable = false;
    int  contador = 0;

    while (1) {
        bool presionado = (gpio_get_level(BOTON_GPIO) == BOTON_NIVEL_ACTIVO);

        if (presionado != presionado_estable) {
            if (++contador >= muestras_necesarias) {
                presionado_estable = presionado;
                contador = 0;
                if (presionado_estable) manejar_pulsacion();
            }
        } else {
            contador = 0;
        }
        vTaskDelay(pdMS_TO_TICKS(BOTON_MUESTREO_MS));
    }
}

// ============================================================================
//  ESTADO DEL SISTEMA (tarea principal)
// ============================================================================
static void informar_adquisicion(const estado_t *e, int64_t ms_desde_inicio)
{
    if (ms_desde_inicio > TIMEOUT_SIN_DATOS_MS && e->chars_rx == 0) {
        LOG("[GPS] ATENCION: no llega ningún dato del GPS. Revisá el cableado "
            "(GPS TX -> GPIO%d, GPS RX -> GPIO%d; lo más común es tenerlos invertidos), "
            "la alimentación y GPS_BAUD (%d).\n", GPS_RX_PIN, GPS_TX_PIN, GPS_BAUD);
    } else if (e->chars_rx > 500 && e->frases_ok == 0) {
        LOG("[GPS] ATENCION: llegan datos pero ninguna frase NMEA válida. "
            "Probablemente GPS_BAUD (%d) no coincide con la del módulo.\n", GPS_BAUD);
    } else {
        // "con señal" es lo que importa: hacen falta >= 4 con SNR de ~25-30 dB-Hz o más
        const char *calidad = e->snr_max >= 30 ? "buena"
                            : e->snr_max >= 20 ? "débil"
                            : e->snr_max >  0  ? "muy débil" : "sin señal";
        LOG("[GPS] Adquiriendo señal (%lld s)... en vista: %d | con señal: %d | "
            "mejor SNR: %d dB-Hz (%s) | usados: %d | botón DESHABILITADO\n",
            (long long)(ms_desde_inicio / 1000), e->en_vista, e->con_senal,
            e->snr_max, calidad, e->g.sats_validos ? e->g.sats_usados : 0);
    }
}

void app_main(void)
{
    gps_mutex     = xSemaphoreCreateMutex();
    consola_mutex = xSemaphoreCreateMutex();

    // UART1 para el GPS: 8 bits, sin paridad, 1 bit de stop
    const uart_config_t uart_cfg = {
        .baud_rate  = GPS_BAUD,
        .data_bits  = UART_DATA_8_BITS,
        .parity     = UART_PARITY_DISABLE,
        .stop_bits  = UART_STOP_BITS_1,
        .flow_ctrl  = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    ESP_ERROR_CHECK(uart_driver_install(GPS_UART_NUM, UART_RX_BUF * 2, 0, 0, NULL, 0));
    ESP_ERROR_CHECK(uart_param_config(GPS_UART_NUM, &uart_cfg));
    ESP_ERROR_CHECK(uart_set_pin(GPS_UART_NUM, GPS_TX_PIN, GPS_RX_PIN,
                                 UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));

    // Botón: entrada con pull-up interno (equivale a pinMode(3, INPUT_PULLUP))
    const gpio_config_t boton_cfg = {
        .pin_bit_mask = 1ULL << BOTON_GPIO,
        .mode         = GPIO_MODE_INPUT,
        .pull_up_en   = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type    = GPIO_INTR_DISABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&boton_cfg));

    printf("\n=== Proyecto 21: Botón de emergencia con ubicación GPS ===\n");
    printf("GPS: UART1 RX=GPIO%d TX=GPIO%d a %d baudios | Botón: GPIO%d | Bloqueo: %d s\n",
           GPS_RX_PIN, GPS_TX_PIN, GPS_BAUD, BOTON_GPIO, BLOQUEO_MS / 1000);
#if DEBUG_NMEA
    printf("Modo depuración ACTIVO: se muestran las frases NMEA crudas.\n");
#endif
    printf("Esperando fix GPS para habilitar el botón...\n\n");

    xTaskCreate(tarea_gps,   "gps",   4096, NULL, 5, NULL);
    xTaskCreate(tarea_boton, "boton", 4096, NULL, 6, NULL);  // Más prioridad: respuesta inmediata

    int64_t inicio = ahora_ms();
    bool fix_anterior = false;

    while (1) {
        vTaskDelay(pdMS_TO_TICKS(INTERVALO_ESTADO_MS));

        estado_t e;
        tomar_estado(&e);
        int64_t transcurrido = ahora_ms() - inicio;

        if (!armado) {
            if (e.hay_fix) {
                // Primer fix válido: se habilita el botón
                armado = true;
                fix_anterior = true;
                CONSOLA_TOMAR();
                printf("\n==============================================================\n");
                printf("  Fix GPS obtenido en %lld s (%d satélites",
                       (long long)(transcurrido / 1000), e.g.sats_validos ? e.g.sats_usados : 0);
                if (e.g.hdop_valido) printf(", HDOP %.2f", e.g.hdop);
                printf(")\n");
                printf("  Posición: %.6f, %.6f\n", e.g.lat, e.g.lng);
                printf("  >>> SISTEMA ARMADO Y LISTO <<<\n");
                printf("  Presioná el botón para enviar un reporte de emergencia.\n");
                printf("==============================================================\n\n");
                CONSOLA_SOLTAR();
            } else {
                informar_adquisicion(&e, transcurrido);
            }
        } else {
            // Ya armado: la posición se actualiza sola en segundo plano.
            // Solo se avisa si cambia el estado del fix.
            if (fix_anterior && !e.hay_fix) {
                LOG("[GPS] ATENCION: se perdió el fix. Los reportes indicarán "
                    "que la posición NO está confirmada.\n");
            } else if (!fix_anterior && e.hay_fix) {
                LOG("[GPS] Fix recuperado (%d satélites). Posición confirmada nuevamente.\n",
                    e.g.sats_validos ? e.g.sats_usados : 0);
            }
            fix_anterior = e.hay_fix;
        }
    }
}
